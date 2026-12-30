using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
using System.Drawing.Imaging;
using System.Globalization;
using System.IO;
using System.Net.Sockets;
using System.Text;
using System.Text.RegularExpressions;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;

namespace RobotDashboardApp
{
    internal static class Program
    {
        [System.Runtime.InteropServices.DllImport("user32.dll")]
        private static extern bool SetProcessDPIAware();

        [STAThread]
        private static void Main()
        {
            try { SetProcessDPIAware(); } catch { }
            Application.EnableVisualStyles();
            Application.SetCompatibleTextRenderingDefault(false);
            Application.Run(new DashboardForm());
        }
    }

    internal struct TelemetrySample
    {
        public double TimeSec;
        public double Err;
        public double DErr;
        public double U;
        public double VBase;
    }

    internal sealed class SharedTelemetryStore
    {
        public readonly object SyncRoot = new object();
        public readonly List<TelemetrySample> Samples = new List<TelemetrySample>(4096);
        public double WindowSeconds = 0.0;       // Fixed: show full lap cleanly from t=0.0s
        public double SmoothAlpha = 0.45;        // Fixed optimal display smoothing for 20 Hz telemetry
        public double SensorPitchCm = 1.5;       // Fixed 8-sensor bar pitch: 1.5 cm/sensor
        public bool ShowRawGhost = false;
        public double HoverTimeSec = double.NaN; // Synchronized crosshair timestamp across all 4 charts
        public int DataVersion = 0;

        public void AddSample(TelemetrySample s)
        {
            lock (SyncRoot)
            {
                if (Samples.Count >= 12000)
                {
                    Samples.RemoveRange(0, 2000);
                }
                Samples.Add(s);
                DataVersion++;
            }
        }

        public void Clear()
        {
            lock (SyncRoot)
            {
                Samples.Clear();
                HoverTimeSec = double.NaN;
                DataVersion++;
            }
        }

        public TelemetrySample[] Snapshot()
        {
            lock (SyncRoot)
            {
                return Samples.ToArray();
            }
        }

        public static double[] ComputeSmoothed(TelemetrySample[] snap, Func<TelemetrySample, double> selector, double alpha)
        {
            int n = snap.Length;
            double[] res = new double[n];
            if (n == 0) return res;
            res[0] = selector(snap[0]);
            if (alpha >= 0.999)
            {
                for (int i = 1; i < n; i++) res[i] = selector(snap[i]);
            }
            else
            {
                double oneMinus = 1.0 - alpha;
                for (int i = 1; i < n; i++)
                {
                    res[i] = alpha * selector(snap[i]) + oneMinus * res[i - 1];
                }
            }
            return res;
        }
    }

    internal sealed class RefLine
    {
        public double Value;
        public Color Color;
        public string Label;
        public DashStyle Dash;
        public float Width;

        public RefLine(double value, Color color, string label, DashStyle dash, float width)
        {
            Value = value;
            Color = color;
            Label = label;
            Dash = dash;
            Width = width;
        }
    }

    internal sealed class OscilloscopeChartPanel : Panel
    {
        public string Title { get; set; }
        public string Unit { get; set; }
        public string YAxisLabel { get; set; }
        public Color LineColor { get; set; }
        public double YMin { get; set; }
        public double YMax { get; set; }
        public double[] YTicks { get; set; }
        public double BandMin { get; set; }
        public double BandMax { get; set; }
        public Color BandColor { get; set; }
        public bool FillUnderCurve { get; set; }
        public bool HighlightLostRegions { get; set; }
        public Func<TelemetrySample, double> Selector { get; set; }
        public List<RefLine> RefLines { get; private set; }

        public event Action<double> CrosshairMoved;

        private readonly SharedTelemetryStore _store;
        private Rectangle _lastPlotRect;
        private double _lastTMin = 0.0;
        private double _lastTMax = 10.0;

        public OscilloscopeChartPanel(SharedTelemetryStore store, string title, string unit, string yAxisLabel, Color lineColor,
                                      double yMin, double yMax, double[] yTicks, Func<TelemetrySample, double> selector)
        {
            _store = store;
            Title = title;
            Unit = unit;
            YAxisLabel = yAxisLabel;
            LineColor = lineColor;
            YMin = yMin;
            YMax = yMax;
            YTicks = yTicks;
            Selector = selector;
            BandMin = double.NaN;
            BandMax = double.NaN;
            BandColor = Color.Transparent;
            RefLines = new List<RefLine>();

            DoubleBuffered = true;
            BackColor = Color.White;
            ResizeRedraw = true;
            Cursor = Cursors.Cross;

            MouseMove += OnChartMouseMove;
            MouseLeave += OnChartMouseLeave;
        }

        private void OnChartMouseMove(object sender, MouseEventArgs e)
        {
            if (_lastPlotRect.Width <= 4) return;
            if (e.X >= _lastPlotRect.Left && e.X <= _lastPlotRect.Right &&
                e.Y >= _lastPlotRect.Top && e.Y <= _lastPlotRect.Bottom)
            {
                double frac = (double)(e.X - _lastPlotRect.Left) / _lastPlotRect.Width;
                double t = _lastTMin + frac * (_lastTMax - _lastTMin);
                var h = CrosshairMoved;
                if (h != null) h(t);
            }
            else
            {
                var h = CrosshairMoved;
                if (h != null) h(double.NaN);
            }
        }

        private void OnChartMouseLeave(object sender, EventArgs e)
        {
            var h = CrosshairMoved;
            if (h != null) h(double.NaN);
        }

        private float MapY(double val, Rectangle plot)
        {
            double clamped = val;
            if (clamped < YMin) clamped = YMin;
            if (clamped > YMax) clamped = YMax;
            double frac = (clamped - YMin) / (YMax - YMin);
            return plot.Bottom - (float)(frac * plot.Height);
        }

        private float MapX(double t, double tMin, double tMax, Rectangle plot)
        {
            double span = Math.Max(1e-6, tMax - tMin);
            return plot.Left + (float)(((t - tMin) / span) * plot.Width);
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            base.OnPaint(e);
            Graphics g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            g.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;

            int w = ClientSize.Width;
            int h = ClientSize.Height;
            if (w < 100 || h < 70) return;

            float s = Math.Max(1.0f, g.DpiX / 96.0f);

            using (var borderPen = new Pen(Color.FromArgb(214, 220, 228), 1))
                g.DrawRectangle(borderPen, 0, 0, w - 1, h - 1);

            TelemetrySample[] snap = _store.Snapshot();
            double alpha = _store.SmoothAlpha;
            double winSec = _store.WindowSeconds;
            bool showGhost = _store.ShowRawGhost;
            double hoverT = _store.HoverTimeSec;

            double[] smooth = SharedTelemetryStore.ComputeSmoothed(snap, Selector, alpha);

            int padL = (int)(70 * s);
            int padR = (int)(16 * s);
            int padT = (int)(30 * s);
            int padB = (int)(44 * s);
            int plotW = Math.Max(10, w - padL - padR);
            int plotH = Math.Max(10, h - padT - padB);
            var plotRect = new Rectangle(padL, padT, plotW, plotH);
            _lastPlotRect = plotRect;

            // Compute X time range
            double tMax = (snap.Length > 0) ? snap[snap.Length - 1].TimeSec : 10.0;
            double tMin;
            if (winSec <= 0.0)
            {
                tMin = (snap.Length > 0) ? snap[0].TimeSec : 0.0;
                if (tMax - tMin < 2.0) tMax = tMin + 2.0;
            }
            else
            {
                if (tMax < winSec) { tMin = 0.0; tMax = winSec; }
                else { tMin = tMax - winSec; }
            }
            _lastTMin = tMin;
            _lastTMax = tMax;

            // Header with live latest value
            string header = Title;
            if (snap.Length > 0)
            {
                double curVal = smooth[smooth.Length - 1];
                header += string.Format(CultureInfo.InvariantCulture, "   [{0:F2} {1}]", curVal, Unit);
            }
            using (var titleFont = new Font("Segoe UI", 9.8f, FontStyle.Bold))
            using (var titleBrush = new SolidBrush(LineColor))
            {
                g.DrawString(header, titleFont, titleBrush, padL, (int)(5 * s));
            }

            // Plot background
            using (var bgBrush = new SolidBrush(Color.FromArgb(252, 253, 255)))
                g.FillRectangle(bgBrush, plotRect);

            // Highlight lost-line vertical bands (|e| >= 3.45)
            if (HighlightLostRegions && snap.Length >= 2)
            {
                using (var lostBrush = new SolidBrush(Color.FromArgb(24, 220, 38, 38)))
                {
                    int i = 0;
                    while (i < snap.Length)
                    {
                        if (snap[i].TimeSec >= tMin && Math.Abs(snap[i].Err) >= 3.45)
                        {
                            double startT = snap[i].TimeSec;
                            while (i < snap.Length && Math.Abs(snap[i].Err) >= 3.45) i++;
                            double endT = snap[Math.Min(i, snap.Length - 1)].TimeSec;
                            float x1 = Math.Max(plotRect.Left, MapX(startT, tMin, tMax, plotRect));
                            float x2 = Math.Min(plotRect.Right, MapX(endT, tMin, tMax, plotRect));
                            if (x2 < x1 + 2f) x2 = Math.Min(plotRect.Right, x1 + 2f);
                            g.FillRectangle(lostBrush, x1, plotRect.Top, x2 - x1, plotRect.Height);
                        }
                        else i++;
                    }
                }
            }

            // Highlight target band (e.g. ±0.5 error safe zone)
            if (!double.IsNaN(BandMin) && !double.IsNaN(BandMax))
            {
                float byTop = MapY(BandMax, plotRect);
                float byBot = MapY(BandMin, plotRect);
                using (var bandBrush = new SolidBrush(BandColor))
                    g.FillRectangle(bandBrush, plotRect.Left, byTop, plotRect.Width, Math.Max(1f, byBot - byTop));
            }

            // Grid & Axis ticks
            using (var gridPen = new Pen(Color.FromArgb(232, 236, 242), 1))
            using (var axisPen = new Pen(Color.FromArgb(165, 174, 186), 1))
            using (var tickFont = new Font("Segoe UI", 8.2f))
            using (var textBrush = new SolidBrush(Color.FromArgb(75, 85, 99)))
            {
                if (YTicks != null)
                {
                    foreach (double tv in YTicks)
                    {
                        float py = MapY(tv, plotRect);
                        g.DrawLine(gridPen, plotRect.Left, py, plotRect.Right, py);
                        string lbl = tv.ToString("0.#", CultureInfo.InvariantCulture);
                        SizeF sz = g.MeasureString(lbl, tickFont);
                        g.DrawString(lbl, tickFont, textBrush, Math.Max(2f, plotRect.Left - sz.Width - 5 * s), py - sz.Height / 2f);
                    }
                }

                int xTicks = 5;
                for (int i = 0; i <= xTicks; i++)
                {
                    float frac = (float)i / xTicks;
                    float px = plotRect.Left + frac * plotW;
                    g.DrawLine(gridPen, px, plotRect.Top, px, plotRect.Bottom);
                    double tv = tMin + frac * (tMax - tMin);
                    string lbl = tv.ToString("0.0", CultureInfo.InvariantCulture) + "s";
                    SizeF sz = g.MeasureString(lbl, tickFont);
                    g.DrawString(lbl, tickFont, textBrush, px - sz.Width / 2f, plotRect.Bottom + 3 * s);
                }

                // Reference lines (Setpoint 0, Saturation ±65, Vbase 47%/16%)
                using (var refFont = new Font("Segoe UI", 7.5f, FontStyle.Italic))
                {
                    foreach (var rl in RefLines)
                    {
                        float py = MapY(rl.Value, plotRect);
                        using (var rp = new Pen(rl.Color, rl.Width * s) { DashStyle = rl.Dash })
                            g.DrawLine(rp, plotRect.Left, py, plotRect.Right, py);
                        if (!string.IsNullOrEmpty(rl.Label))
                        {
                            using (var rb = new SolidBrush(rl.Color))
                            {
                                SizeF sz = g.MeasureString(rl.Label, refFont);
                                g.DrawString(rl.Label, refFont, rb, plotRect.Right - sz.Width - 4 * s, py - sz.Height - 1 * s);
                            }
                        }
                    }
                }

                g.DrawRectangle(axisPen, plotRect);

                // X-axis title with unit: "Thời gian t (s)"
                using (var axTitleFont = new Font("Segoe UI", 8.2f, FontStyle.Bold))
                {
                    string xTitle = "Thời gian t (s)";
                    SizeF xsz = g.MeasureString(xTitle, axTitleFont);
                    g.DrawString(xTitle, axTitleFont, textBrush,
                        plotRect.Left + (plotW - xsz.Width) / 2f,
                        h - xsz.Height - 2 * s);

                    // Rotated Y-axis title with unit (e.g. "e (mắt)", "U (% PWM)")
                    if (!string.IsNullOrEmpty(YAxisLabel))
                    {
                        GraphicsState ySt = g.Save();
                        SizeF ysz = g.MeasureString(YAxisLabel, axTitleFont);
                        g.TranslateTransform(4 * s, plotRect.Top + (plotH + ysz.Width) / 2f);
                        g.RotateTransform(-90f);
                        g.DrawString(YAxisLabel, axTitleFont, textBrush, 0f, 0f);
                        g.Restore(ySt);
                    }
                }
            }

            if (snap.Length == 0)
            {
                using (var waitFont = new Font("Segoe UI", 9.0f, FontStyle.Italic))
                using (var waitBrush = new SolidBrush(Color.FromArgb(148, 163, 184)))
                {
                    string msg = "Đang chờ dữ liệu từ ESP32-S3 (20 Hz)...";
                    SizeF sz = g.MeasureString(msg, waitFont);
                    g.DrawString(msg, waitFont, waitBrush,
                        plotRect.Left + (plotW - sz.Width) / 2f,
                        plotRect.Top + (plotH - sz.Height) / 2f);
                }
                return;
            }

            // Collect visible points inside [tMin, tMax]
            int firstIdx = 0;
            while (firstIdx < snap.Length && snap[firstIdx].TimeSec < tMin) firstIdx++;
            if (firstIdx > 0) firstIdx--;

            int visCount = snap.Length - firstIdx;
            if (visCount <= 0) return;

            int stride = Math.Max(1, visCount / 900);
            var smoothPts = new List<PointF>(visCount / stride + 2);
            var rawPts = showGhost ? new List<PointF>(visCount / stride + 2) : null;

            for (int i = firstIdx; i < snap.Length; i += stride)
            {
                float px = MapX(snap[i].TimeSec, tMin, tMax, plotRect);
                smoothPts.Add(new PointF(px, MapY(smooth[i], plotRect)));
                if (rawPts != null) rawPts.Add(new PointF(px, MapY(Selector(snap[i]), plotRect)));
            }
            if ((snap.Length - 1 - firstIdx) % stride != 0)
            {
                int last = snap.Length - 1;
                float px = MapX(snap[last].TimeSec, tMin, tMax, plotRect);
                smoothPts.Add(new PointF(px, MapY(smooth[last], plotRect)));
                if (rawPts != null) rawPts.Add(new PointF(px, MapY(Selector(snap[last]), plotRect)));
            }

            // Clip to plot area before drawing curves
            GraphicsState st = g.Save();
            g.SetClip(plotRect);

            // Optional translucent area fill toward zero (or bottom for Vbase)
            if (FillUnderCurve && smoothPts.Count >= 2)
            {
                float baseY = (YMin < 0 && YMax > 0) ? MapY(0.0, plotRect) : plotRect.Bottom;
                using (var path = new GraphicsPath())
                {
                    path.AddLines(smoothPts.ToArray());
                    path.AddLine(smoothPts[smoothPts.Count - 1].X, baseY, smoothPts[0].X, baseY);
                    path.CloseFigure();
                    using (var fillBrush = new SolidBrush(Color.FromArgb(26, LineColor)))
                        g.FillPath(fillBrush, path);
                }
            }

            // Optional raw ghost curve behind smoothed curve
            if (rawPts != null && rawPts.Count >= 2 && alpha < 0.99)
            {
                using (var ghostPen = new Pen(Color.FromArgb(75, LineColor), 1.1f * s))
                    g.DrawLines(ghostPen, rawPts.ToArray());
            }

            // Primary crisp curve
            if (smoothPts.Count >= 2)
            {
                using (var linePen = new Pen(LineColor, 2.2f * s) { LineJoin = LineJoin.Round, StartCap = LineCap.Round, EndCap = LineCap.Round })
                    g.DrawLines(linePen, smoothPts.ToArray());
            }
            else if (smoothPts.Count == 1)
            {
                float r = 3.5f * s;
                using (var b = new SolidBrush(LineColor))
                    g.FillEllipse(b, smoothPts[0].X - r, smoothPts[0].Y - r, r * 2, r * 2);
            }

            // Synchronized hover crosshair + readout badge
            if (!double.IsNaN(hoverT) && hoverT >= tMin && hoverT <= tMax)
            {
                int nearest = FindNearestIndex(snap, hoverT);
                if (nearest >= 0)
                {
                    float cx = MapX(snap[nearest].TimeSec, tMin, tMax, plotRect);
                    float cy = MapY(smooth[nearest], plotRect);

                    using (var chPen = new Pen(Color.FromArgb(140, 30, 41, 59), 1.2f * s) { DashStyle = DashStyle.Dash })
                        g.DrawLine(chPen, cx, plotRect.Top, cx, plotRect.Bottom);

                    float r = 4.2f * s;
                    using (var outerB = new SolidBrush(Color.White))
                    using (var innerB = new SolidBrush(LineColor))
                    {
                        g.FillEllipse(outerB, cx - r - 1, cy - r - 1, (r + 1) * 2, (r + 1) * 2);
                        g.FillEllipse(innerB, cx - r, cy - r, r * 2, r * 2);
                    }

                    string tip = string.Format(CultureInfo.InvariantCulture, "t={0:F2}s | {1:F2} {2}",
                        snap[nearest].TimeSec, smooth[nearest], Unit);
                    using (var tipFont = new Font("Segoe UI", 8.0f, FontStyle.Bold))
                    {
                        SizeF tsz = g.MeasureString(tip, tipFont);
                        float bx = cx + 8 * s;
                        if (bx + tsz.Width + 8 * s > plotRect.Right) bx = cx - tsz.Width - 14 * s;
                        float by = Math.Max(plotRect.Top + 4 * s, Math.Min(plotRect.Bottom - tsz.Height - 8 * s, cy - tsz.Height / 2f));
                        var boxRect = new RectangleF(bx, by, tsz.Width + 8 * s, tsz.Height + 4 * s);
                        using (var bgB = new SolidBrush(Color.FromArgb(230, 15, 23, 42)))
                        using (var fgB = new SolidBrush(Color.White))
                        {
                            g.FillRectangle(bgB, boxRect);
                            g.DrawString(tip, tipFont, fgB, bx + 4 * s, by + 2 * s);
                        }
                    }
                }
            }

            g.Restore(st);
        }

        private static int FindNearestIndex(TelemetrySample[] snap, double targetT)
        {
            int lo = 0, hi = snap.Length - 1;
            while (lo < hi)
            {
                int mid = (lo + hi) >> 1;
                if (snap[mid].TimeSec < targetT) lo = mid + 1;
                else hi = mid;
            }
            if (lo > 0 && Math.Abs(snap[lo - 1].TimeSec - targetT) < Math.Abs(snap[lo].TimeSec - targetT))
                return lo - 1;
            return lo;
        }
    }

    internal sealed class SimpleMqttClient : IDisposable
    {
        private TcpClient _tcp;
        private NetworkStream _stream;
        private readonly object _writeLock = new object();
        private volatile bool _running;
        private int _packetId = 1;

        public event Action<string, string> MessageReceived;
        public event Action<string, bool> StatusChanged;
        public bool IsConnected { get { return _tcp != null && _tcp.Connected && _running; } }

        private void RaiseStatus(string msg, bool connected)
        {
            var h = StatusChanged;
            if (h != null) h(msg, connected);
        }

        private void RaiseMessage(string topic, string payload)
        {
            var h = MessageReceived;
            if (h != null) h(topic, payload);
        }

        public async Task ConnectAndRunAsync(string host, int port, string clientId, string[] topics, CancellationToken ct)
        {
            _running = true;
            while (_running && !ct.IsCancellationRequested)
            {
                try
                {
                    _tcp = new TcpClient();
                    await _tcp.ConnectAsync(host, port).ConfigureAwait(false);
                    _tcp.NoDelay = true;
                    _stream = _tcp.GetStream();

                    SendPacket(0x10, BuildConnectPayload(clientId, 30));
                    byte[] connAck = ReadPacket();
                    if (connAck == null || connAck.Length < 2 || connAck[1] != 0)
                        throw new IOException("MQTT CONNACK rejected");

                    foreach (string t in topics) SendSubscribe(t);
                    RaiseStatus("MQTT đã kết nối (" + host + ":" + port + ")", true);

                    var pingCts = CancellationTokenSource.CreateLinkedTokenSource(ct);
                    var pingTask = Task.Run(async () =>
                    {
                        while (!pingCts.Token.IsCancellationRequested && IsConnected)
                        {
                            await Task.Delay(15000, pingCts.Token).ConfigureAwait(false);
                            SendRaw(new byte[] { 0xC0, 0x00 });
                        }
                    }, pingCts.Token);

                    while (_running && !ct.IsCancellationRequested)
                    {
                        int b0 = _stream.ReadByte();
                        if (b0 < 0) break;
                        int remLen = ReadRemainingLength(_stream);
                        if (remLen < 0) break;
                        byte[] body = ReadExact(_stream, remLen);
                        if (body == null) break;

                        int ptype = (b0 >> 4) & 0x0F;
                        if (ptype == 3 && body.Length >= 2)
                        {
                            int tlen = (body[0] << 8) | body[1];
                            if (2 + tlen <= body.Length)
                            {
                                string topic = Encoding.UTF8.GetString(body, 2, tlen);
                                int qos = (b0 >> 1) & 0x03;
                                int plStart = 2 + tlen + (qos > 0 ? 2 : 0);
                                if (plStart <= body.Length)
                                {
                                    string payload = Encoding.UTF8.GetString(body, plStart, body.Length - plStart);
                                    RaiseMessage(topic, payload);
                                }
                            }
                        }
                    }

                    pingCts.Cancel();
                    try { await pingTask.ConfigureAwait(false); } catch { }
                }
                catch (Exception ex)
                {
                    if (_running && !ct.IsCancellationRequested)
                        RaiseStatus("Mất kết nối (" + ex.Message + "), thử lại sau 2s...", false);
                }
                finally
                {
                    CloseSocket();
                }

                if (_running && !ct.IsCancellationRequested)
                {
                    try { await Task.Delay(2000, ct).ConfigureAwait(false); } catch { break; }
                }
            }
        }

        public void Publish(string topic, string payload)
        {
            if (!IsConnected) return;
            byte[] tb = Encoding.UTF8.GetBytes(topic);
            byte[] pb = Encoding.UTF8.GetBytes(payload);
            using (var ms = new MemoryStream())
            {
                ms.WriteByte((byte)(tb.Length >> 8));
                ms.WriteByte((byte)(tb.Length & 0xFF));
                ms.Write(tb, 0, tb.Length);
                ms.Write(pb, 0, pb.Length);
                SendPacket(0x30, ms.ToArray());
            }
        }

        private void SendSubscribe(string topic)
        {
            byte[] tb = Encoding.UTF8.GetBytes(topic);
            int pid = Interlocked.Increment(ref _packetId) & 0xFFFF;
            if (pid == 0) pid = 1;
            using (var ms = new MemoryStream())
            {
                ms.WriteByte((byte)(pid >> 8));
                ms.WriteByte((byte)(pid & 0xFF));
                ms.WriteByte((byte)(tb.Length >> 8));
                ms.WriteByte((byte)(tb.Length & 0xFF));
                ms.Write(tb, 0, tb.Length);
                ms.WriteByte(0x00);
                SendPacket(0x82, ms.ToArray());
            }
        }

        private static byte[] BuildConnectPayload(string clientId, int keepAliveSec)
        {
            byte[] cid = Encoding.UTF8.GetBytes(clientId);
            using (var ms = new MemoryStream())
            {
                ms.Write(new byte[] { 0x00, 0x04, (byte)'M', (byte)'Q', (byte)'T', (byte)'T', 0x04, 0x02 }, 0, 8);
                ms.WriteByte((byte)(keepAliveSec >> 8));
                ms.WriteByte((byte)(keepAliveSec & 0xFF));
                ms.WriteByte((byte)(cid.Length >> 8));
                ms.WriteByte((byte)(cid.Length & 0xFF));
                ms.Write(cid, 0, cid.Length);
                return ms.ToArray();
            }
        }

        private void SendPacket(byte header, byte[] body)
        {
            using (var ms = new MemoryStream())
            {
                ms.WriteByte(header);
                int len = body.Length;
                do
                {
                    byte enc = (byte)(len % 128);
                    len /= 128;
                    if (len > 0) enc |= 0x80;
                    ms.WriteByte(enc);
                } while (len > 0);
                ms.Write(body, 0, body.Length);
                SendRaw(ms.ToArray());
            }
        }

        private void SendRaw(byte[] data)
        {
            lock (_writeLock)
            {
                if (_stream != null && _tcp != null && _tcp.Connected)
                {
                    _stream.Write(data, 0, data.Length);
                    _stream.Flush();
                }
            }
        }

        private byte[] ReadPacket()
        {
            int b0 = _stream.ReadByte();
            if (b0 < 0) return null;
            int rem = ReadRemainingLength(_stream);
            if (rem < 0) return null;
            return ReadExact(_stream, rem);
        }

        private static int ReadRemainingLength(Stream s)
        {
            int mult = 1, val = 0;
            for (int i = 0; i < 4; i++)
            {
                int b = s.ReadByte();
                if (b < 0) return -1;
                val += (b & 0x7F) * mult;
                if ((b & 0x80) == 0) return val;
                mult *= 128;
            }
            return -1;
        }

        private static byte[] ReadExact(Stream s, int count)
        {
            byte[] buf = new byte[count];
            int off = 0;
            while (off < count)
            {
                int r = s.Read(buf, off, count - off);
                if (r <= 0) return null;
                off += r;
            }
            return buf;
        }

        private void CloseSocket()
        {
            try { if (_stream != null) _stream.Close(); } catch { }
            try { if (_tcp != null) _tcp.Close(); } catch { }
            _stream = null;
            _tcp = null;
        }

        public void Dispose()
        {
            _running = false;
            CloseSocket();
        }
    }

    internal sealed class DashboardForm : Form
    {
        private const string BrokerHost = "broker.hivemq.com";
        private const int BrokerPort = 1883;
        private const int MaxLogLines = 120;
        private static readonly Regex NumRegex = new Regex(@"[-+]?[0-9]*\.?[0-9]+", RegexOptions.Compiled);

        private readonly SimpleMqttClient _mqtt = new SimpleMqttClient();
        private readonly CancellationTokenSource _cts = new CancellationTokenSource();
        private readonly SharedTelemetryStore _store = new SharedTelemetryStore();
        private readonly System.Diagnostics.Stopwatch _runWatch = new System.Diagnostics.Stopwatch();
        private readonly System.Windows.Forms.Timer _renderTimer;
        private readonly Queue<double> _rxTimestamps = new Queue<double>();
        private readonly float _dpi;

        private volatile bool _paused = false;
        private bool _mqttConnected = false;
        private bool _autoArmed = true;
        private int _lastRenderedVersion = -1;

        // Left sidebar controls
        private Panel _sidebar;
        private Button _btnNewRun, _btnPause, _btnSavePng, _btnExportCsv;
        private Button _btnLedOn, _btnLedOff, _btnLedAuto, _btnClearLog;
        private TextBox _txtLog;

        // Right KPI + 4 Oscilloscope charts container (used for clean PNG export!)
        private Panel _analysisPanel;
        private Panel _kpiBar;
        private Label _lblMqtt, _lblState, _lblKpiRmse, _lblKpiMax, _lblKpiInBand, _lblKpiVbase, _lblKpiTime;
        private OscilloscopeChartPanel _chartErr, _chartDErr, _chartU, _chartVBase;

        private int S(int px) { return (int)Math.Round(px * _dpi); }

        public DashboardForm()
        {
            using (Graphics g = CreateGraphics())
                _dpi = Math.Max(1.0f, g.DpiX / 96.0f);

            Text = "STM32 Fuzzy-PID Telemetry Analyzer — Oscilloscope & KPIs (HiveMQ)";
            Width = S(1320);
            Height = S(800);
            MinimumSize = new Size(S(980), S(640));
            BackColor = Color.FromArgb(241, 245, 249);
            Font = new Font("Segoe UI", 9.0f);

            BuildSidebar();
            BuildAnalysisPanel();

            Resize += (s, e) => LayoutAll();
            FormClosing += (s, e) =>
            {
                if (_renderTimer != null) _renderTimer.Stop();
                _cts.Cancel();
                _mqtt.Dispose();
            };

            LayoutAll();

            // 30 FPS smooth UI refresh timer (decouples MQTT receive from GDI repaint)
            _renderTimer = new System.Windows.Forms.Timer { Interval = 33 };
            _renderTimer.Tick += (s, e) => RefreshChartsAndKpis();
            _renderTimer.Start();

            _mqtt.StatusChanged += (msg, ok) => SafeUi(() =>
            {
                _mqttConnected = ok;
                AppendLog(msg + "\r\n");
                UpdateMqttBadge();
            });
            _mqtt.MessageReceived += OnMqttMessage;

            string clientId = "WinFormAnalyzer_" + Guid.NewGuid().ToString("N").Substring(0, 6);
            string hostOverride = Environment.GetEnvironmentVariable("ROBOT_MQTT_HOST");
            string host = string.IsNullOrEmpty(hostOverride) ? BrokerHost : hostOverride;

            Task.Run(() => _mqtt.ConnectAndRunAsync(
                host, BrokerPort, clientId,
                new[] { "viamlab/esp32/sensor", "viamlab/esp32/status" },
                _cts.Token));
        }

        private void BuildSidebar()
        {
            int sideW = S(268);
            int pad = S(12);
            int innerW = sideW - pad * 2;
            int halfW = (innerW - S(6)) / 2;
            int thirdW = (innerW - S(12)) / 3;
            int y = pad;

            _sidebar = new Panel
            {
                Location = new Point(0, 0),
                Size = new Size(sideW, ClientSize.Height),
                BackColor = Color.FromArgb(248, 250, 252),
                Anchor = AnchorStyles.Top | AnchorStyles.Bottom | AnchorStyles.Left
            };

            // Primary Run Controls
            _btnNewRun = MakeButton("BẮT ĐẦU VÒNG MỚI", pad, y, innerW, S(36),
                Color.FromArgb(37, 99, 235), Color.White, FontStyle.Bold);
            _btnNewRun.Click += (s, e) => StartNewRun(false);
            y += S(42);

            _btnPause = MakeButton("TẠM DỪNG", pad, y, halfW, S(32),
                Color.FromArgb(245, 158, 11), Color.White, FontStyle.Bold);
            _btnPause.Click += (s, e) => TogglePause();

            _btnSavePng = MakeButton("LƯU ẢNH PNG", pad + halfW + S(6), y, halfW, S(32),
                Color.FromArgb(15, 118, 110), Color.White, FontStyle.Bold);
            _btnSavePng.Click += (s, e) => SaveChartImage();
            y += S(38);

            _btnExportCsv = MakeButton("XUẤT FILE CSV (Excel / MATLAB)", pad, y, innerW, S(30),
                Color.White, Color.FromArgb(30, 41, 59), FontStyle.Regular);
            _btnExportCsv.Click += (s, e) => ExportCsv();
            y += S(44);

            // LED Control Section
            _sidebar.Controls.Add(MakeSectionLabel("ĐIỀU KHIỂN ĐÈN ESP32 / STM32", pad, y, innerW));
            y += S(22);

            _btnLedOn = MakeButton("BẬT", pad, y, thirdW, S(30), Color.FromArgb(22, 163, 74), Color.White, FontStyle.Bold);
            _btnLedOff = MakeButton("TẮT", pad + thirdW + S(6), y, thirdW, S(30), Color.FromArgb(220, 38, 38), Color.White, FontStyle.Bold);
            _btnLedAuto = MakeButton("AUTO", pad + (thirdW + S(6)) * 2, y, thirdW, S(30), Color.FromArgb(71, 85, 105), Color.White, FontStyle.Bold);
            _btnLedOn.Click += (s, e) => SendCmd("LED_ON");
            _btnLedOff.Click += (s, e) => SendCmd("LED_OFF");
            _btnLedAuto.Click += (s, e) => SendCmd("LED_AUTO");
            y += S(44);

            // Log Section
            _sidebar.Controls.Add(MakeSectionLabel("NHẬT KÝ KẾT NỐI", pad, y + S(3), innerW - S(88)));
            _btnClearLog = MakeButton("XÓA LOG", pad + innerW - S(82), y, S(82), S(24), Color.White, Color.FromArgb(71, 85, 105), FontStyle.Regular);
            _btnClearLog.Click += (s, e) => _txtLog.Clear();
            y += S(30);

            _txtLog = new TextBox
            {
                Multiline = true,
                ReadOnly = true,
                ScrollBars = ScrollBars.Vertical,
                Location = new Point(pad, y),
                Size = new Size(innerW, Math.Max(S(160), ClientSize.Height - y - pad)),
                Anchor = AnchorStyles.Top | AnchorStyles.Bottom | AnchorStyles.Left,
                Font = new Font("Consolas", 8.0f),
                BackColor = Color.White,
                ForeColor = Color.FromArgb(30, 41, 59)
            };

            _sidebar.Controls.AddRange(new Control[]
            {
                _btnNewRun, _btnPause, _btnSavePng, _btnExportCsv,
                _btnLedOn, _btnLedOff, _btnLedAuto,
                _btnClearLog, _txtLog
            });
            Controls.Add(_sidebar);
        }

        private void BuildAnalysisPanel()
        {
            _analysisPanel = new Panel
            {
                BackColor = Color.FromArgb(241, 245, 249)
            };

            // Top KPI Bar
            _kpiBar = new Panel
            {
                BackColor = Color.White,
                BorderStyle = BorderStyle.FixedSingle
            };

            _lblMqtt = new Label
            {
                Text = "● ĐANG KẾT NỐI MQTT...",
                AutoSize = true,
                Font = new Font("Segoe UI", 9.0f, FontStyle.Bold),
                ForeColor = Color.FromArgb(217, 119, 6)
            };
            _lblState = new Label
            {
                Text = "● CHỜ TÍN HIỆU",
                AutoSize = true,
                Font = new Font("Segoe UI", 9.2f, FontStyle.Bold),
                ForeColor = Color.FromArgb(100, 116, 139)
            };
            _lblKpiRmse = MakeKpiLabel("RMSE(e): --");
            _lblKpiMax = MakeKpiLabel("Max |e|: --");
            _lblKpiInBand = MakeKpiLabel("Trong vạch (±1.0 cm): --");
            _lblKpiVbase = MakeKpiLabel("Vbase TB: --");
            _lblKpiTime = MakeKpiLabel("t = 0.0 s (0 mẫu)");

            _kpiBar.Controls.AddRange(new Control[]
            {
                _lblMqtt, _lblState, _lblKpiRmse, _lblKpiMax, _lblKpiInBand, _lblKpiVbase, _lblKpiTime
            });

            // 4 Synchronized Oscilloscope Charts (SI units: cm, cm/s, % PWM)
            _chartErr = new OscilloscopeChartPanel(
                _store, "1. Sai số bám line  e  (cm)", "cm", "e (cm)", Color.FromArgb(220, 38, 38),
                -6.0, 6.0, new double[] { -6, -3, 0, 3, 6 }, s => s.Err * _store.SensorPitchCm)
            {
                BandMin = -1.0,
                BandMax = 1.0,
                BandColor = Color.FromArgb(30, 34, 197, 94),
                HighlightLostRegions = true
            };

            _chartDErr = new OscilloscopeChartPanel(
                _store, "2. Tốc độ lệch ngang  de/dt  (cm/s)", "cm/s", "de/dt (cm/s)", Color.FromArgb(37, 99, 235),
                -36.0, 36.0, new double[] { -36, -18, 0, 18, 36 }, s => s.DErr * _store.SensorPitchCm)
            {
                FillUnderCurve = true,
                HighlightLostRegions = true
            };
            _chartDErr.RefLines.Add(new RefLine(0.0, Color.FromArgb(120, 100, 116, 139), "0 cm/s", DashStyle.Dash, 1.1f));

            UpdateErrChartScale();

            _chartU = new OscilloscopeChartPanel(
                _store, "3. Tín hiệu điều khiển lái  U  (% PWM)", "% PWM", "U (% PWM)", Color.FromArgb(22, 163, 74),
                -70.0, 70.0, new double[] { -70, -35, 0, 35, 70 }, s => s.U)
            {
                FillUnderCurve = true,
                HighlightLostRegions = true
            };
            _chartU.RefLines.Add(new RefLine(0.0, Color.FromArgb(120, 100, 116, 139), "Thẳng (0%)", DashStyle.Dash, 1.1f));
            _chartU.RefLines.Add(new RefLine(65.0, Color.FromArgb(180, 234, 88, 12), "+65% bão hòa", DashStyle.Dot, 1.0f));
            _chartU.RefLines.Add(new RefLine(-65.0, Color.FromArgb(180, 234, 88, 12), "-65% bão hòa", DashStyle.Dot, 1.0f));

            _chartVBase = new OscilloscopeChartPanel(
                _store, "4. Tốc độ nền Fuzzy  Vbase  (% PWM)", "% PWM", "Vbase (% PWM)", Color.FromArgb(147, 51, 234),
                0.0, 55.0, new double[] { 0, 15, 30, 45, 55 }, s => s.VBase)
            {
                FillUnderCurve = true,
                HighlightLostRegions = true
            };
            _chartVBase.RefLines.Add(new RefLine(49.0, Color.FromArgb(150, 37, 99, 235), "49% thẳng", DashStyle.Dash, 1.0f));
            _chartVBase.RefLines.Add(new RefLine(16.0, Color.FromArgb(180, 234, 88, 12), "16% cua gắt", DashStyle.Dash, 1.0f));

            Action<double> onCross = t =>
            {
                _store.HoverTimeSec = t;
                InvalidateAllCharts();
            };
            _chartErr.CrosshairMoved += onCross;
            _chartDErr.CrosshairMoved += onCross;
            _chartU.CrosshairMoved += onCross;
            _chartVBase.CrosshairMoved += onCross;

            _analysisPanel.Controls.AddRange(new Control[]
            {
                _kpiBar, _chartErr, _chartDErr, _chartU, _chartVBase
            });
            Controls.Add(_analysisPanel);
        }

        private void UpdateErrChartScale()
        {
            if (_chartErr == null || _chartDErr == null) return;
            double pitch = _store.SensorPitchCm;
            double edgeCm = 3.5 * pitch;
            double yLim = Math.Ceiling((edgeCm + 0.5) / 2.0) * 2.0; // e.g. 6.0 cm for pitch=1.5
            _chartErr.YMin = -yLim;
            _chartErr.YMax = yLim;
            _chartErr.YTicks = new double[] { -yLim, -yLim * 0.5, 0.0, yLim * 0.5, yLim };
            _chartErr.RefLines.Clear();
            _chartErr.RefLines.Add(new RefLine(0.0, Color.FromArgb(22, 163, 74), "Tâm line (0 cm)", DashStyle.Dash, 1.3f));
            _chartErr.RefLines.Add(new RefLine(edgeCm, Color.FromArgb(160, 220, 38, 38),
                string.Format(CultureInfo.InvariantCulture, "+{0:F2} cm mép", edgeCm), DashStyle.Dot, 1.0f));
            _chartErr.RefLines.Add(new RefLine(-edgeCm, Color.FromArgb(160, 220, 38, 38),
                string.Format(CultureInfo.InvariantCulture, "-{0:F2} cm mép", edgeCm), DashStyle.Dot, 1.0f));

            double dLim = Math.Ceiling((24.0 * pitch) / 10.0) * 10.0; // e.g. 40 cm/s for pitch=1.5
            _chartDErr.YMin = -dLim;
            _chartDErr.YMax = dLim;
            _chartDErr.YTicks = new double[] { -dLim, -dLim * 0.5, 0.0, dLim * 0.5, dLim };
        }

        private Button MakeButton(string text, int x, int y, int w, int h, Color bg, Color fg, FontStyle style)
        {
            var b = new Button
            {
                Text = text,
                Location = new Point(x, y),
                Size = new Size(w, h),
                BackColor = bg,
                ForeColor = fg,
                FlatStyle = FlatStyle.Flat,
                Font = new Font("Segoe UI", 8.8f, style),
                Cursor = Cursors.Hand
            };
            b.FlatAppearance.BorderColor = (bg == Color.White) ? Color.FromArgb(203, 213, 225) : bg;
            return b;
        }

        private Label MakeSectionLabel(string text, int x, int y, int w)
        {
            return new Label
            {
                Text = text,
                Location = new Point(x, y),
                Size = new Size(w, S(18)),
                Font = new Font("Segoe UI", 7.8f, FontStyle.Bold),
                ForeColor = Color.FromArgb(100, 116, 139)
            };
        }

        private Label MakeKpiLabel(string text)
        {
            return new Label
            {
                Text = text,
                AutoSize = true,
                Font = new Font("Segoe UI", 8.8f, FontStyle.Bold),
                ForeColor = Color.FromArgb(30, 41, 59)
            };
        }

        private void LayoutAll()
        {
            if (_analysisPanel == null || _chartErr == null) return;
            int margin = S(10);
            int left = _sidebar.Right;
            _sidebar.Height = ClientSize.Height;

            _analysisPanel.Bounds = new Rectangle(left, 0, Math.Max(S(500), ClientSize.Width - left), ClientSize.Height);

            int kpiH = S(58);
            _kpiBar.Bounds = new Rectangle(margin, margin, _analysisPanel.Width - margin * 2, kpiH);

            // Row 1 inside KPI bar: MQTT status | Robot state | Duration
            int r1Y = S(7);
            int r2Y = S(31);
            _lblMqtt.Location = new Point(S(12), r1Y);
            _lblState.Location = new Point(S(260), r1Y);
            _lblKpiTime.Location = new Point(Math.Max(S(480), _kpiBar.Width - S(220)), r1Y);

            // Row 2 inside KPI bar: 4 Control Quality KPIs evenly spaced
            int kw = Math.Max(S(120), (_kpiBar.Width - S(24)) / 4);
            _lblKpiRmse.Location = new Point(S(12), r2Y);
            _lblKpiMax.Location = new Point(S(12) + kw, r2Y);
            _lblKpiInBand.Location = new Point(S(12) + kw * 2, r2Y);
            _lblKpiVbase.Location = new Point(S(12) + kw * 3, r2Y);

            int top = _kpiBar.Bottom + margin;
            int availW = Math.Max(S(400), _analysisPanel.Width - margin * 3);
            int availH = Math.Max(S(300), _analysisPanel.Height - top - margin * 2);
            int hw = availW / 2;
            int hh = availH / 2;

            _chartErr.Bounds = new Rectangle(margin, top, hw, hh);
            _chartDErr.Bounds = new Rectangle(margin * 2 + hw, top, hw, hh);
            _chartU.Bounds = new Rectangle(margin, top + hh + margin, hw, hh);
            _chartVBase.Bounds = new Rectangle(margin * 2 + hw, top + hh + margin, hw, hh);
        }

        private void StartNewRun(bool fromAuto)
        {
            _store.Clear();
            _runWatch.Reset();
            _paused = false;
            _btnPause.Text = "TẠM DỪNG";
            _btnPause.BackColor = Color.FromArgb(245, 158, 11);
            _autoArmed = !fromAuto;
            _lastRenderedVersion = -1;
            InvalidateAllCharts();
            UpdateKpis(new TelemetrySample[0]);
            AppendLog(_autoArmed
                ? "Sẵn sàng đo vòng mới (tự bắt đầu t=0.0s ngay khi xe chạy)...\r\n"
                : "Đã xóa dữ liệu — bắt đầu vòng đo mới.\r\n");
        }

        private void TogglePause()
        {
            _paused = !_paused;
            _btnPause.Text = _paused ? "TIẾP TỤC" : "TẠM DỪNG";
            _btnPause.BackColor = _paused ? Color.FromArgb(22, 163, 74) : Color.FromArgb(245, 158, 11);
            AppendLog(_paused ? "Đã tạm dừng đồ thị (rê chuột để soi từng điểm).\r\n" : "Đã tiếp tục vẽ trực tiếp.\r\n");
        }

        private void SaveChartImage()
        {
            try
            {
                string fname = "FuzzyPID_Response_" + DateTime.Now.ToString("yyyyMMdd_HHmmss") + ".png";
                using (var dlg = new SaveFileDialog
                {
                    Title = "Lưu ảnh đồ thị đáp ứng Fuzzy-PID",
                    Filter = "PNG Image (*.png)|*.png",
                    FileName = fname
                })
                {
                    if (dlg.ShowDialog(this) == DialogResult.OK)
                    {
                        using (var bmp = new Bitmap(_analysisPanel.Width, _analysisPanel.Height))
                        {
                            _analysisPanel.DrawToBitmap(bmp, new Rectangle(0, 0, bmp.Width, bmp.Height));
                            bmp.Save(dlg.FileName, ImageFormat.Png);
                        }
                        AppendLog("Đã lưu ảnh PNG: " + dlg.FileName + "\r\n");
                    }
                }
            }
            catch (Exception ex)
            {
                AppendLog("Lỗi lưu ảnh: " + ex.Message + "\r\n");
            }
        }

        private void ExportCsv()
        {
            TelemetrySample[] snap = _store.Snapshot();
            if (snap.Length == 0)
            {
                AppendLog("Chưa có dữ liệu để xuất CSV.\r\n");
                return;
            }
            try
            {
                double alpha = _store.SmoothAlpha;
                double pitch = _store.SensorPitchCm;
                double[] se = SharedTelemetryStore.ComputeSmoothed(snap, x => x.Err * pitch, alpha);
                double[] sd = SharedTelemetryStore.ComputeSmoothed(snap, x => x.DErr * pitch, alpha);
                double[] su = SharedTelemetryStore.ComputeSmoothed(snap, x => x.U, alpha);
                double[] sv = SharedTelemetryStore.ComputeSmoothed(snap, x => x.VBase, alpha);

                string fname = "FuzzyPID_Data_" + DateTime.Now.ToString("yyyyMMdd_HHmmss") + ".csv";
                using (var dlg = new SaveFileDialog
                {
                    Title = "Xuất dữ liệu đáp ứng ra CSV (Excel / MATLAB)",
                    Filter = "CSV file (*.csv)|*.csv",
                    FileName = fname
                })
                {
                    if (dlg.ShowDialog(this) == DialogResult.OK)
                    {
                        var sb = new StringBuilder();
                        sb.AppendLine("time_s,e_cm_raw,edot_cms_raw,u_pct_raw,vbase_pct_raw,e_cm_smooth,edot_cms_smooth,u_pct_smooth,vbase_pct_smooth,state");
                        for (int i = 0; i < snap.Length; i++)
                        {
                            sb.AppendFormat(CultureInfo.InvariantCulture,
                                "{0:F3},{1:F3},{2:F3},{3:F3},{4:F3},{5:F3},{6:F3},{7:F3},{8:F3},{9}\r\n",
                                snap[i].TimeSec, snap[i].Err * pitch, snap[i].DErr * pitch, snap[i].U, snap[i].VBase,
                                se[i], sd[i], su[i], sv[i], ClassifyState(snap[i]));
                        }
                        File.WriteAllText(dlg.FileName, sb.ToString(), Encoding.UTF8);
                        AppendLog("Đã xuất " + snap.Length + " mẫu ra CSV: " + dlg.FileName + "\r\n");
                    }
                }
            }
            catch (Exception ex)
            {
                AppendLog("Lỗi xuất CSV: " + ex.Message + "\r\n");
            }
        }

        private static string ClassifyState(TelemetrySample s)
        {
            if (s.VBase <= 0.5) return "STOP";
            double ae = Math.Abs(s.Err);
            if (ae >= 3.45) return "LOST_SEARCH";
            if (ae >= 2.00) return "SHARP_90";
            if (ae > 0.50) return "CURVE";
            return "STRAIGHT";
        }

        private void SendCmd(string cmd)
        {
            if (_mqtt.IsConnected)
            {
                _mqtt.Publish("viamlab/esp32/control", cmd);
                AppendLog("Đã gửi lệnh: " + cmd + "\r\n");
            }
            else
            {
                AppendLog("Chưa kết nối MQTT!\r\n");
            }
        }

        private void OnMqttMessage(string topic, string payload)
        {
            if (topic == "viamlab/esp32/sensor")
            {
                var m = NumRegex.Matches(payload);
                double err, derr, u, vbase;
                if (m.Count >= 4 &&
                    double.TryParse(m[0].Value, NumberStyles.Any, CultureInfo.InvariantCulture, out err) &&
                    double.TryParse(m[1].Value, NumberStyles.Any, CultureInfo.InvariantCulture, out derr) &&
                    double.TryParse(m[2].Value, NumberStyles.Any, CultureInfo.InvariantCulture, out u) &&
                    double.TryParse(m[3].Value, NumberStyles.Any, CultureInfo.InvariantCulture, out vbase))
                {
                    if (_paused) return;

                    // Track live receive rate (Hz)
                    double nowWall = DateTime.UtcNow.Ticks / (double)TimeSpan.TicksPerSecond;
                    lock (_rxTimestamps)
                    {
                        _rxTimestamps.Enqueue(nowWall);
                        while (_rxTimestamps.Count > 0 && (nowWall - _rxTimestamps.Peek()) > 2.0)
                            _rxTimestamps.Dequeue();
                    }

                    // Auto-trigger: wait for car to move (vbase > 1.0) before starting t=0.0s
                    if (_autoArmed)
                    {
                        if (vbase <= 1.0) return;
                        _autoArmed = false;
                        _runWatch.Restart();
                    }
                    else if (!_runWatch.IsRunning)
                    {
                        _runWatch.Start();
                    }

                    var sample = new TelemetrySample
                    {
                        TimeSec = _runWatch.Elapsed.TotalSeconds,
                        Err = err,
                        DErr = derr,
                        U = u,
                        VBase = vbase
                    };
                    _store.AddSample(sample);
                }
            }
            else
            {
                SafeUi(() => AppendLog("[" + topic + "] " + payload + "\r\n"));
            }
        }

        private void RefreshChartsAndKpis()
        {
            UpdateMqttBadge();
            int ver = _store.DataVersion;
            if (ver == _lastRenderedVersion) return;
            _lastRenderedVersion = ver;

            TelemetrySample[] snap = _store.Snapshot();
            UpdateKpis(snap);
            InvalidateAllCharts();
        }

        private void UpdateMqttBadge()
        {
            double hz = 0.0;
            double nowWall = DateTime.UtcNow.Ticks / (double)TimeSpan.TicksPerSecond;
            lock (_rxTimestamps)
            {
                while (_rxTimestamps.Count > 0 && (nowWall - _rxTimestamps.Peek()) > 2.0)
                    _rxTimestamps.Dequeue();
                hz = _rxTimestamps.Count / 2.0;
            }
            if (_mqttConnected)
            {
                _lblMqtt.Text = string.Format(CultureInfo.InvariantCulture, "● MQTT OK  ({0:F1} Hz)", hz);
                _lblMqtt.ForeColor = Color.FromArgb(22, 163, 74);
            }
            else
            {
                _lblMqtt.Text = "● ĐANG KẾT NỐI MQTT...";
                _lblMqtt.ForeColor = Color.FromArgb(217, 119, 6);
            }
        }

        private void UpdateKpis(TelemetrySample[] snap)
        {
            if (snap.Length == 0)
            {
                _lblState.Text = _autoArmed ? "● CHỜ XE XUẤT PHÁT..." : "● CHỜ TÍN HIỆU";
                _lblState.ForeColor = Color.FromArgb(100, 116, 139);
                _lblKpiRmse.Text = "RMSE(e): --";
                _lblKpiMax.Text = "Max |e|: --";
                _lblKpiInBand.Text = "Trong vạch (±1.0 cm): --";
                _lblKpiVbase.Text = "Vbase TB: --";
                _lblKpiTime.Text = "t = 0.0 s (0 mẫu)";
                return;
            }

            TelemetrySample last = snap[snap.Length - 1];
            string st = ClassifyState(last);
            if (st == "STRAIGHT") { _lblState.Text = "● BÁM THẲNG ỔN ĐỊNH"; _lblState.ForeColor = Color.FromArgb(22, 163, 74); }
            else if (st == "CURVE") { _lblState.Text = "● ĐANG VÀO CUA"; _lblState.ForeColor = Color.FromArgb(37, 99, 235); }
            else if (st == "SHARP_90") { _lblState.Text = "● CUA GẮT / GÓC 90°"; _lblState.ForeColor = Color.FromArgb(234, 88, 12); }
            else if (st == "LOST_SEARCH") { _lblState.Text = "● MẤT LINE / TÌM VẠCH"; _lblState.ForeColor = Color.FromArgb(220, 38, 38); }
            else { _lblState.Text = "● XE ĐANG DỪNG"; _lblState.ForeColor = Color.FromArgb(100, 116, 139); }

            // Compute control metrics in cm over active motion samples (vbase > 1.0)
            double pitch = _store.SensorPitchCm;
            int active = 0, inBand = 0;
            double sumSq = 0.0, maxE = 0.0, sumV = 0.0;
            for (int i = 0; i < snap.Length; i++)
            {
                if (snap[i].VBase <= 1.0) continue;
                active++;
                double aeCm = Math.Abs(snap[i].Err) * pitch;
                sumSq += aeCm * aeCm;
                if (aeCm > maxE) maxE = aeCm;
                if (aeCm <= 1.0) inBand++;
                sumV += snap[i].VBase;
            }

            if (active > 0)
            {
                double rmse = Math.Sqrt(sumSq / active);
                double pctIn = 100.0 * inBand / active;
                double avgV = sumV / active;
                _lblKpiRmse.Text = string.Format(CultureInfo.InvariantCulture, "RMSE(e): {0:F2} cm", rmse);
                _lblKpiMax.Text = string.Format(CultureInfo.InvariantCulture, "Max |e|: {0:F2} cm", maxE);
                _lblKpiInBand.Text = string.Format(CultureInfo.InvariantCulture, "Trong vạch (±1.0 cm): {0:F0}%", pctIn);
                _lblKpiVbase.Text = string.Format(CultureInfo.InvariantCulture, "Vbase TB: {0:F1}%", avgV);
            }

            _lblKpiTime.Text = string.Format(CultureInfo.InvariantCulture, "t = {0:F1} s ({1} mẫu)", last.TimeSec, snap.Length);
        }

        private void InvalidateAllCharts()
        {
            if (_chartErr != null) _chartErr.Invalidate();
            if (_chartDErr != null) _chartDErr.Invalidate();
            if (_chartU != null) _chartU.Invalidate();
            if (_chartVBase != null) _chartVBase.Invalidate();
        }

        private void SafeUi(Action act)
        {
            if (IsDisposed || !IsHandleCreated) return;
            try { BeginInvoke(act); } catch { }
        }

        private void AppendLog(string msg)
        {
            if (_txtLog == null || _txtLog.IsDisposed) return;
            _txtLog.AppendText(msg);
            if (_txtLog.Lines.Length > MaxLogLines)
            {
                int removeChars = 0;
                int extra = _txtLog.Lines.Length - MaxLogLines;
                for (int i = 0; i < extra; i++)
                    removeChars += _txtLog.Lines[i].Length + Environment.NewLine.Length;
                if (removeChars > 0 && removeChars <= _txtLog.TextLength)
                {
                    _txtLog.Select(0, removeChars);
                    _txtLog.SelectedText = string.Empty;
                    _txtLog.SelectionStart = _txtLog.TextLength;
                    _txtLog.ScrollToCaret();
                }
            }
        }
    }
}
