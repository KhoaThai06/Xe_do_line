using System;
using System.Text;
using System.Threading;
using System.Threading.Tasks;
using System.Windows.Forms;
using MQTTnet;
using LiveChartsCore;
using LiveChartsCore.SkiaSharpView;
using LiveChartsCore.SkiaSharpView.WinForms;
using LiveChartsCore.Defaults;
using System.Collections.ObjectModel;
using LiveChartsCore.SkiaSharpView.Painting;
using SkiaSharp;

namespace WinFormsMQTT
{
    public partial class Form1 : Form
    {
        private IMqttClient? mqttClient;
        private TextBox txtLog = null!;
        private Button btnTurnOn = null!;
        private Button btnTurnOff = null!;

        // Khai báo 4 biểu đồ riêng biệt cho 4 góc
        private CartesianChart chartErr = null!;
        private CartesianChart chartDErr = null!;
        private CartesianChart chartU = null!;
        private CartesianChart chartVBase = null!;

        // Collection chứa dữ liệu
        private readonly ObservableCollection<ObservableValue> errValues = new();
        private readonly ObservableCollection<ObservableValue> dErrValues = new();
        private readonly ObservableCollection<ObservableValue> uValues = new();
        private readonly ObservableCollection<ObservableValue> vBaseValues = new();

        public Form1()
        {
            InitializeComponent();
            SetupUI();
            this.Resize += Form1_Resize; // Bắt sự kiện co giãn cửa sổ
            _ = ConnectMqttAsync();
        }

        private void SetupUI()
        {
            this.Text = "STM32 Fuzzy-PID Robot Dashboard - 4 Màu Độc Lập";
            this.Width = 1200;
            this.Height = 750;
            this.MinimumSize = new System.Drawing.Size(950, 650);

            // ==========================================
            // 1. KHU VỰC ĐIỀU KHIỂN BÊN TRÁI TEST THỬ
            // ==========================================

            // Nút Bật LED
            btnTurnOn = new Button
            {
                Text = "BẬT LED",
                Location = new System.Drawing.Point(15, 15),
                Size = new System.Drawing.Size(110, 35),
                Anchor = AnchorStyles.Top | AnchorStyles.Left
            };
            btnTurnOn.Click += BtnTurnOn_Click;
            this.Controls.Add(btnTurnOn);

            // Nút Tắt LED
            btnTurnOff = new Button
            {
                Text = "TẮT LED",
                Location = new System.Drawing.Point(135, 15),
                Size = new System.Drawing.Size(110, 35),
                Anchor = AnchorStyles.Top | AnchorStyles.Left
            };
            btnTurnOff.Click += BtnTurnOff_Click;
            this.Controls.Add(btnTurnOff);

            // Khung Log thông báo
            txtLog = new TextBox
            {
                Multiline = true,
                ScrollBars = ScrollBars.Vertical,
                Location = new System.Drawing.Point(15, 60),
                Size = new System.Drawing.Size(230, 635),
                Anchor = AnchorStyles.Top | AnchorStyles.Bottom | AnchorStyles.Left
            };
            this.Controls.Add(txtLog);

            // Định nghĩa màu lưới ô ly (Grid lines)
            var gridPaint = new SolidColorPaint(SKColors.LightGray) { StrokeThickness = 1 };

            // Khởi tạo 4 biểu đồ với các màu sắc khác nhau
            chartErr = CreateChart("Sai số Err (e)", SKColors.Red, gridPaint);       // Màu Đỏ
            chartDErr = CreateChart("Biến thiên dErr (Δe)", SKColors.Blue, gridPaint); // Màu Xanh dương
            chartU = CreateChart("Ngõ ra lái U", SKColors.Green, gridPaint);         // Màu Xanh lá
            chartVBase = CreateChart("Tốc độ Vbase", SKColors.Purple, gridPaint);    // Màu Tím

            this.Controls.Add(chartErr);
            this.Controls.Add(chartDErr);
            this.Controls.Add(chartU);
            this.Controls.Add(chartVBase);

            // Sắp xếp vị trí ban đầu cho 4 góc
            UpdateChartsLayout();
        }

        // Hàm tạo biểu đồ với màu sắc tùy chỉnh cho đường line
        private CartesianChart CreateChart(string yAxisName, SKColor lineColor, SolidColorPaint gridPaint)
        {
            var chart = new CartesianChart
            {
                Anchor = AnchorStyles.None
            };
            chart.XAxes = new Axis[] { new Axis { Name = "Thời gian (Mẫu)", TextSize = 10, SeparatorsPaint = gridPaint } };
            chart.YAxes = new Axis[] { new Axis { Name = yAxisName, TextSize = 10, SeparatorsPaint = gridPaint } };

            var valuesColl = yAxisName.Contains("Err (e)") ? errValues :
                             yAxisName.Contains("dErr") ? dErrValues :
                             yAxisName.Contains("U") ? uValues : vBaseValues;

            chart.Series = new ISeries[]
            {
                new LineSeries<ObservableValue>
                {
                    Name = yAxisName,
                    Values = valuesColl,
                    Fill = null,
                    LineSmoothness = 0.3,
                    GeometrySize = 3,
                    Stroke = new SolidColorPaint(lineColor) { StrokeThickness = 2 },
                    GeometryStroke = new SolidColorPaint(lineColor) { StrokeThickness = 2 }
                }
            };
            return chart;
        }

        // Tự động phân chia không gian 4 góc khi phóng to/thu nhỏ cửa sổ
        private void Form1_Resize(object? sender, EventArgs e)
        {
            UpdateChartsLayout();
        }

        private void UpdateChartsLayout()
        {
            if (chartErr == null || chartDErr == null || chartU == null || chartVBase == null) return;

            int leftOffset = 260;
            int margin = 12;

            int availableWidth = this.ClientSize.Width - leftOffset - (margin * 3);
            int availableHeight = this.ClientSize.Height - (margin * 3);

            if (availableWidth < 400) availableWidth = 400;
            if (availableHeight < 300) availableHeight = 300;

            int halfWidth = availableWidth / 2;
            int halfHeight = availableHeight / 2;

            int xCol1 = leftOffset + margin;
            int xCol2 = xCol1 + halfWidth + margin;

            int yRow1 = margin;
            int yRow2 = yRow1 + halfHeight + margin;

            // 1. Góc trên bên trái: Err (Đỏ)
            chartErr.Location = new System.Drawing.Point(xCol1, yRow1);
            chartErr.Size = new System.Drawing.Size(halfWidth, halfHeight);

            // 2. Góc trên bên phải: dErr (Xanh dương)
            chartDErr.Location = new System.Drawing.Point(xCol2, yRow1);
            chartDErr.Size = new System.Drawing.Size(halfWidth, halfHeight);

            // 3. Góc dưới bên trái: U (Xanh lá)
            chartU.Location = new System.Drawing.Point(xCol1, yRow2);
            chartU.Size = new System.Drawing.Size(halfWidth, halfHeight);

            // 4. Góc dưới bên phải: Vbase (Tím)
            chartVBase.Location = new System.Drawing.Point(xCol2, yRow2);
            chartVBase.Size = new System.Drawing.Size(halfWidth, halfHeight);
        }

        private async void BtnTurnOn_Click(object? sender, EventArgs e)
        {
            if (mqttClient != null && mqttClient.IsConnected)
            {
                var message = new MqttApplicationMessageBuilder()
                    .WithTopic("viamlab/esp32/control")
                    .WithPayload("LED_ON")
                    .Build();
                await mqttClient.PublishAsync(message, CancellationToken.None);
                txtLog.AppendText("Đã gửi: LED_ON\r\n");
            }
        }

        private async void BtnTurnOff_Click(object? sender, EventArgs e)
        {
            if (mqttClient != null && mqttClient.IsConnected)
            {
                var message = new MqttApplicationMessageBuilder()
                    .WithTopic("viamlab/esp32/control")
                    .WithPayload("LED_OFF")
                    .Build();
                await mqttClient.PublishAsync(message, CancellationToken.None);
                txtLog.AppendText("Đã gửi: LED_OFF\r\n");
            }
        }

        private async Task ConnectMqttAsync()
        {
            var mqttFactory = new MqttClientFactory();
            mqttClient = mqttFactory.CreateMqttClient();

            var options = new MqttClientOptionsBuilder()
                .WithTcpServer("test.mosquitto.org", 1883)
                .WithClientId("WinFormClient_" + Guid.NewGuid().ToString("N")[..5])
                .Build();

            mqttClient.ApplicationMessageReceivedAsync += async e =>
            {
                string topic = e.ApplicationMessage.Topic;
                string payload = Encoding.UTF8.GetString(e.ApplicationMessage.Payload);

                this.Invoke((MethodInvoker)delegate {
                    txtLog.AppendText($"[{topic}] {payload}\r\n");
                    if (topic == "viamlab/esp32/sensor")
                    {
                        ParseAndAddSensorData(payload);
                    }
                });

                await Task.CompletedTask;
            };

            try
            {
                await mqttClient.ConnectAsync(options, CancellationToken.None);
                var subscribeOptions = new MqttClientSubscribeOptionsBuilder()
                    .WithTopicFilter("viamlab/esp32/sensor")
                    .WithTopicFilter("viamlab/esp32/status")
                    .Build();
                await mqttClient.SubscribeAsync(subscribeOptions, CancellationToken.None);

                this.Invoke((MethodInvoker)delegate {
                    txtLog.AppendText("MQTT Connected!\r\n");
                });
            }
            catch (Exception ex)
            {
                this.Invoke((MethodInvoker)delegate {
                    txtLog.AppendText($"Lỗi kết nối: {ex.Message}\r\n");
                });
            }
        }

        private void ParseAndAddSensorData(string payload)
        {
            try
            {
                if (!string.IsNullOrEmpty(payload))
                {
                    var matches = System.Text.RegularExpressions.Regex.Matches(payload, @"[-+]?[0-9]*\.?[0-9]+");
                    if (matches.Count >= 4)
                    {
                        string errStr = matches[0].Value;
                        string dErrStr = matches[1].Value;
                        string uStr = matches[2].Value;
                        string vBaseStr = matches[3].Value;

                        if (double.TryParse(errStr, System.Globalization.NumberStyles.Any, System.Globalization.CultureInfo.InvariantCulture, out double err) &&
                            double.TryParse(dErrStr, System.Globalization.NumberStyles.Any, System.Globalization.CultureInfo.InvariantCulture, out double dErr) &&
                            double.TryParse(uStr, System.Globalization.NumberStyles.Any, System.Globalization.CultureInfo.InvariantCulture, out double u) &&
                            double.TryParse(vBaseStr, System.Globalization.NumberStyles.Any, System.Globalization.CultureInfo.InvariantCulture, out double vBase))
                        {
                            errValues.Add(new ObservableValue(err));
                            dErrValues.Add(new ObservableValue(dErr));
                            uValues.Add(new ObservableValue(u));
                            vBaseValues.Add(new ObservableValue(vBase));

                            if (errValues.Count > 25) errValues.RemoveAt(0);
                            if (dErrValues.Count > 25) dErrValues.RemoveAt(0);
                            if (uValues.Count > 25) uValues.RemoveAt(0);
                            if (vBaseValues.Count > 25) vBaseValues.RemoveAt(0);
                        }
                    }
                }
            }
            catch (Exception ex)
            {
                this.Invoke((MethodInvoker)delegate {
                    txtLog.AppendText($"Lỗi parse: {ex.Message}\r\n");
                });
            }
        }
    }
}