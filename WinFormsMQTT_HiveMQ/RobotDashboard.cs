using System;
using System.Collections.Generic;
using System.Drawing;
using System.Drawing.Drawing2D;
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

    internal sealed class FastChartPanel : Panel
    {
        public string Title { get; set; }
        public Color LineColor { get; set; }
        private readonly List<double> _values = new List<double>();
        private readonly object _lock = new object();

        public FastChartPanel(string title, Color lineColor)
        {
            Title = title;
            LineColor = lineColor;
            DoubleBuffered = true;
            BackColor = Color.White;
            ResizeRedraw = true;
        }

        public void AddValue(double v)
        {
            lock (_lock)
            {
                _values.Add(v);
            }
            Invalidate();
        }

        public void ClearValues()
        {
            lock (_lock)
            {
                _values.Clear();
            }
            Invalidate();
        }

        protected override void OnPaint(PaintEventArgs e)
        {
            base.OnPaint(e);
            Graphics g = e.Graphics;
            g.SmoothingMode = SmoothingMode.AntiAlias;
            g.TextRenderingHint = System.Drawing.Text.TextRenderingHint.ClearTypeGridFit;

            int w = ClientSize.Width;
            int h = ClientSize.Height;
            if (w < 80 || h < 60) return;

            float s = Math.Max(1.0f, g.DpiX / 96.0f);

            using (var borderPen = new Pen(Color.FromArgb(215, 220, 226), 1))
                g.DrawRectangle(borderPen, 0, 0, w - 1, h - 1);

            double[] snap;
            lock (_lock)
            {
                snap = _values.ToArray();
            }

            int padL = (int)(66 * s);
            int padR = (int)(18 * s);
            int padT = (int)(32 * s);
            int padB = (int)(40 * s);
            int plotW = Math.Max(10, w - padL - padR);
            int plotH = Math.Max(10, h - padT - padB);
            var plotRect = new Rectangle(padL, padT, plotW, plotH);

            string header = Title;
            if (snap.Length > 0)
            {
                header += string.Format(CultureInfo.InvariantCulture, "   [Hiện tại: {0:F2} | Mẫu: {1}]",
                    snap[snap.Length - 1], snap.Length);
            }
            using (var titleFont = new Font("Segoe UI", 10.5f, FontStyle.Bold))
            using (var titleBrush = new SolidBrush(LineColor))
            {
                g.DrawString(header, titleFont, titleBrush, padL, (int)(6 * s));
            }

            double yMin = 0.0, yMax = 10.0;
            if (snap.Length > 0)
            {
                yMin = snap[0];
                yMax = snap[0];
                for (int i = 1; i < snap.Length; i++)
                {
                    if (snap[i] < yMin) yMin = snap[i];
                    if (snap[i] > yMax) yMax = snap[i];
                }
                double span = yMax - yMin;
                if (span < 1e-6)
                {
                    double pad = Math.Max(1.0, Math.Abs(yMin) * 0.15);
                    yMin -= pad;
                    yMax += pad;
                }
                else
                {
                    yMin -= span * 0.08;
                    yMax += span * 0.08;
                }
            }

            using (var gridPen = new Pen(Color.FromArgb(228, 231, 236), 1))
            using (var axisPen = new Pen(Color.FromArgb(155, 160, 170), 1))
            using (var tickFont = new Font("Segoe UI", 8.5f))
            using (var textBrush = new SolidBrush(Color.FromArgb(70, 75, 85)))
            {
                int yTicks = 5;
                for (int i = 0; i <= yTicks; i++)
                {
                    float frac = (float)i / yTicks;
                    float py = plotRect.Bottom - frac * plotH;
                    g.DrawLine(gridPen, plotRect.Left, py, plotRect.Right, py);
                    double val = yMin + frac * (yMax - yMin);
                    string lbl = val.ToString("0.##", CultureInfo.InvariantCulture);
                    SizeF sz = g.MeasureString(lbl, tickFont);
                    g.DrawString(lbl, tickFont, textBrush, Math.Max(2f, plotRect.Left - sz.Width - 6 * s), py - sz.Height / 2f);
                }

                int xCount = Math.Max(1, snap.Length - 1);
                int xTicks = 5;
                for (int i = 0; i <= xTicks; i++)
                {
                    float frac = (float)i / xTicks;
                    float px = plotRect.Left + frac * plotW;
                    g.DrawLine(gridPen, px, plotRect.Top, px, plotRect.Bottom);
                    int sampleIdx = (snap.Length <= 1) ? i : (int)Math.Round(frac * xCount);
                    string lbl = sampleIdx.ToString(CultureInfo.InvariantCulture);
                    SizeF sz = g.MeasureString(lbl, tickFont);
                    g.DrawString(lbl, tickFont, textBrush, px - sz.Width / 2f, plotRect.Bottom + 3 * s);
                }

                g.DrawRectangle(axisPen, plotRect);
                string xName = "Thời gian (Mẫu)";
                SizeF xsz = g.MeasureString(xName, tickFont);
                g.DrawString(xName, tickFont, textBrush, plotRect.Left + (plotW - xsz.Width) / 2f, h - xsz.Height - 2 * s);
            }

            if (snap.Length == 0) return;

            int n = snap.Length;
            int step = Math.Max(1, n / 1500);
            var pts = new List<PointF>(n / step + 2);
            for (int i = 0; i < n; i += step)
            {
                float px = (n == 1)
                    ? plotRect.Left + plotW * 0.5f
                    : plotRect.Left + (float)i / (n - 1) * plotW;
                float py = plotRect.Bottom - (float)((snap[i] - yMin) / (yMax - yMin)) * plotH;
                pts.Add(new PointF(px, py));
            }
            if ((n - 1) % step != 0 && n > 1)
            {
                float py = plotRect.Bottom - (float)((snap[n - 1] - yMin) / (yMax - yMin)) * plotH;
                pts.Add(new PointF(plotRect.Right, py));
            }

            float dotR = 3.0f * s;
            using (var linePen = new Pen(LineColor, 2.0f * s))
            using (var dotBrush = new SolidBrush(LineColor))
            {
                if (pts.Count >= 2)
                {
                    g.DrawLines(linePen, pts.ToArray());
                }
                if (pts.Count <= 80)
                {
                    foreach (var pt in pts)
                        g.FillEllipse(dotBrush, pt.X - dotR, pt.Y - dotR, dotR * 2f, dotR * 2f);
                }
            }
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
        public event Action<string> StatusChanged;
        public bool IsConnected { get { return _tcp != null && _tcp.Connected && _running; } }

        private void RaiseStatus(string msg)
        {
            var h = StatusChanged;
            if (h != null) h(msg);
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
                    _stream = _tcp.GetStream();

                    SendPacket(0x10, BuildConnectPayload(clientId, 30));
                    byte[] connAck = ReadPacket();
                    if (connAck == null || connAck.Length < 2 || connAck[1] != 0)
                        throw new IOException("MQTT CONNACK rejected");

                    foreach (string t in topics)
                    {
                        SendSubscribe(t);
                    }

                    RaiseStatus("MQTT Connected! (" + host + ":" + port + ")");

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
                        RaiseStatus("Mat ket noi (" + ex.Message + "), thu ket noi lai sau 2s...");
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
        private const int MaxLogLines = 300;
        private static readonly Regex NumRegex = new Regex(@"[-+]?[0-9]*\.?[0-9]+", RegexOptions.Compiled);

        private readonly SimpleMqttClient _mqtt = new SimpleMqttClient();
        private readonly CancellationTokenSource _cts = new CancellationTokenSource();
        private readonly float _dpi;

        private Button _btnOn, _btnOff, _btnClearChart, _btnClearLog;
        private TextBox _txtLog;
        private FastChartPanel _chartErr, _chartDErr, _chartU, _chartVBase;

        private int S(int px) { return (int)Math.Round(px * _dpi); }

        public DashboardForm()
        {
            using (Graphics g = CreateGraphics())
                _dpi = Math.Max(1.0f, g.DpiX / 96.0f);

            Text = "STM32 Fuzzy-PID Robot Dashboard - 4 Màu Độc Lập (HiveMQ)";
            Width = S(1240);
            Height = S(760);
            MinimumSize = new Size(S(900), S(600));
            BackColor = Color.FromArgb(245, 247, 250);

            int pad = S(12);
            int btnW = S(120);
            int btnH = S(34);
            int gap = S(8);

            _btnOn = new Button { Text = "BẬT LED", Location = new Point(pad, pad), Size = new Size(btnW, btnH), Font = new Font("Segoe UI", 9.5f, FontStyle.Bold) };
            _btnOff = new Button { Text = "TẮT LED", Location = new Point(pad + btnW + gap, pad), Size = new Size(btnW, btnH), Font = new Font("Segoe UI", 9.5f, FontStyle.Bold) };
            _btnClearChart = new Button { Text = "XÓA ĐỒ THỊ", Location = new Point(pad, pad + btnH + gap), Size = new Size(btnW, btnH), Font = new Font("Segoe UI", 9f) };
            _btnClearLog = new Button { Text = "XÓA LOG", Location = new Point(pad + btnW + gap, pad + btnH + gap), Size = new Size(btnW, btnH), Font = new Font("Segoe UI", 9f) };

            _btnOn.Click += (s, e) => SendCmd("LED_ON");
            _btnOff.Click += (s, e) => SendCmd("LED_OFF");
            _btnClearChart.Click += (s, e) =>
            {
                _chartErr.ClearValues();
                _chartDErr.ClearValues();
                _chartU.ClearValues();
                _chartVBase.ClearValues();
                AppendLog("Đã xóa toàn bộ dữ liệu trên 4 đồ thị.\r\n");
            };
            _btnClearLog.Click += (s, e) => _txtLog.Clear();

            int logTop = pad + (btnH + gap) * 2;
            int leftW = btnW * 2 + gap;
            _txtLog = new TextBox
            {
                Multiline = true,
                ReadOnly = true,
                ScrollBars = ScrollBars.Vertical,
                Location = new Point(pad, logTop),
                Size = new Size(leftW, Math.Max(S(200), ClientSize.Height - logTop - pad)),
                Anchor = AnchorStyles.Top | AnchorStyles.Bottom | AnchorStyles.Left,
                Font = new Font("Consolas", 8.5f),
                BackColor = Color.White
            };

            _chartErr = new FastChartPanel("Sai số Err (e)", Color.FromArgb(220, 38, 38));
            _chartDErr = new FastChartPanel("Biến thiên dErr (Δe)", Color.FromArgb(37, 99, 235));
            _chartU = new FastChartPanel("Ngõ ra lái U", Color.FromArgb(22, 163, 74));
            _chartVBase = new FastChartPanel("Tốc độ Vbase", Color.FromArgb(147, 51, 234));

            Controls.AddRange(new Control[]
            {
                _btnOn, _btnOff, _btnClearChart, _btnClearLog, _txtLog,
                _chartErr, _chartDErr, _chartU, _chartVBase
            });

            Resize += (s, e) => LayoutCharts();
            FormClosing += (s, e) => { _cts.Cancel(); _mqtt.Dispose(); };
            LayoutCharts();

            _mqtt.StatusChanged += msg => SafeUi(() => AppendLog(msg + "\r\n"));
            _mqtt.MessageReceived += OnMqttMessage;

            string clientId = "WinFormClient_" + Guid.NewGuid().ToString("N").Substring(0, 6);
            string hostOverride = Environment.GetEnvironmentVariable("ROBOT_MQTT_HOST");
            string host = string.IsNullOrEmpty(hostOverride) ? BrokerHost : hostOverride;

            Task.Run(() => _mqtt.ConnectAndRunAsync(
                host, BrokerPort, clientId,
                new[] { "viamlab/esp32/sensor", "viamlab/esp32/status" },
                _cts.Token));
        }

        private void LayoutCharts()
        {
            if (_chartErr == null) return;
            int margin = S(12);
            int left = _txtLog.Right + margin;
            int availW = Math.Max(S(400), ClientSize.Width - left - margin * 2);
            int availH = Math.Max(S(300), ClientSize.Height - margin * 3);
            int hw = availW / 2;
            int hh = availH / 2;

            _chartErr.Bounds = new Rectangle(left, margin, hw, hh);
            _chartDErr.Bounds = new Rectangle(left + hw + margin, margin, hw, hh);
            _chartU.Bounds = new Rectangle(left, margin * 2 + hh, hw, hh);
            _chartVBase.Bounds = new Rectangle(left + hw + margin, margin * 2 + hh, hw, hh);
        }

        private void SendCmd(string cmd)
        {
            if (_mqtt.IsConnected)
            {
                _mqtt.Publish("viamlab/esp32/control", cmd);
                AppendLog("Đã gửi: " + cmd + "\r\n");
            }
            else
            {
                AppendLog("Chưa kết nối MQTT!\r\n");
            }
        }

        private void OnMqttMessage(string topic, string payload)
        {
            SafeUi(() =>
            {
                AppendLog("[" + topic + "] " + payload + "\r\n");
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
                        _chartErr.AddValue(err);
                        _chartDErr.AddValue(derr);
                        _chartU.AddValue(u);
                        _chartVBase.AddValue(vbase);
                    }
                }
            });
        }

        private void SafeUi(Action act)
        {
            if (IsDisposed || !IsHandleCreated) return;
            try { BeginInvoke(act); } catch { }
        }

        private void AppendLog(string msg)
        {
            if (_txtLog.IsDisposed) return;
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
