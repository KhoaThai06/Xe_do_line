#include <WiFi.h>
#include <MQTT.h>

// --- 1. THÔNG TIN WI-FI ---
const char ssid[] = "TOAN TIEN PHAT";  // tên wifi
const char pass[] = "Lamne@123";  // mk wifi

// --- 2. THÔNG TIN MQTT BROKER (ĐỔI SANG HIVEMQ) ---
const char mqtt_server[] = "broker.hivemq.com";
const int  mqtt_port     = 1883;

// --- 3. CẤU HÌNH LED XANH CÓ SẴN & UART NHẬN TỪ STM32 ---
#define LED_BUILTIN_PIN 2

// GPIO 16 = RX2 (nối với TX1 / PA9 của STM32)
// GPIO 17 = TX2 (nối với RX1 / PA10 của STM32)
#define STM32_RX_PIN 16
#define STM32_TX_PIN 17
#define STM32_BAUD   115200

WiFiClient net;
MQTTClient client;

String uartBuffer = "";
unsigned long lastHeartbeatMillis = 0;

// Hàm nhận tin nhắn từ MQTT / WinForms gửi xuống ESP32
void messageReceived(String &topic, String &payload) {
  Serial.println("Nhận tin nhắn từ [" + topic + "]: " + payload);

  if (topic == "viamlab/esp32/control") {
    String cmd = payload;
    cmd.trim();

    if (cmd == "LED_ON") {
      digitalWrite(LED_BUILTIN_PIN, HIGH);
      Serial.println("-> Đèn xanh GPIO 2: BẬT");
    } else if (cmd == "LED_OFF") {
      digitalWrite(LED_BUILTIN_PIN, LOW);
      Serial.println("-> Đèn xanh GPIO 2: TẮT");
    }

    // Chuyển tiếp xuống STM32 qua UART2 nếu cần
    Serial2.println(cmd);
  }
}

void connect() {
  Serial.print("Đang kết nối Wi-Fi");
  WiFi.begin(ssid, pass);
  while (WiFi.status() != WL_CONNECTED) {
    Serial.print(".");
    delay(500);
  }
  Serial.println("\nĐã kết nối Wi-Fi! IP: " + WiFi.localIP().toString());

  Serial.print("Đang kết nối tới " + String(mqtt_server) + ":" + String(mqtt_port));
  String clientId = "ESP32_ViamLab-" + String(random(0xffff), HEX);

  while (!client.connect(clientId.c_str())) {
    Serial.print(".");
    delay(1000);
  }

  Serial.println(" THÀNH CÔNG!");

  // Đăng ký nhận lệnh điều khiển
  client.subscribe("viamlab/esp32/control");
  Serial.println("Đã lắng nghe topic: viamlab/esp32/control");
}

// Hàm đọc dữ liệu từng dòng từ UART2 (STM32) và đẩy lên MQTT
void handleUartFromSTM32() {
  while (Serial2.available() > 0) {
    char c = (char)Serial2.read();

    if (c == '\n') {
      uartBuffer.trim(); // Xóa \r và khoảng trắng dư thừa

      if (uartBuffer.length() > 0) {
        if (client.connected()) {
          client.publish("viamlab/esp32/sensor", uartBuffer);
        }
        Serial.println("[UART -> MQTT viamlab/esp32/sensor]: " + uartBuffer);
      }

      uartBuffer = ""; // Reset bộ đệm cho dòng tiếp theo
    } else {
      uartBuffer += c;

      // Chống tràn bộ đệm nếu lỡ nhận chuỗi rác quá dài mà không có '\n'
      if (uartBuffer.length() > 256) {
        uartBuffer = "";
      }
    }
  }
}

void setup() {
  Serial.begin(115200); // Serial Monitor trên máy tính
  Serial2.begin(STM32_BAUD, SERIAL_8N1, STM32_RX_PIN, STM32_TX_PIN);

  pinMode(LED_BUILTIN_PIN, OUTPUT);
  digitalWrite(LED_BUILTIN_PIN, LOW);

  client.begin(mqtt_server, mqtt_port, net);
  client.onMessage(messageReceived);

  connect();
}

void loop() {
  client.loop();

  if (!client.connected()) {
    connect();
  }

  // Đọc dữ liệu liên tục từ STM32 và gửi lên MQTT
  handleUartFromSTM32();

  // Gửi tin nhắn kiểm tra trạng thái định kỳ mỗi 5 giây
  if (millis() - lastHeartbeatMillis > 5000) {
    lastHeartbeatMillis = millis();
    String statusMsg = "ESP32 online - WiFi RSSI: " + String(WiFi.RSSI());
    client.publish("viamlab/esp32/status", statusMsg);
  }

  delay(2);
}