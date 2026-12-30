/**
 * @file    app_main.c
 * @brief   ESP-IDF v5.5.x (ESP32-S3 SuperMini): Cau noi UART1 (STM32) <-> MQTT (HiveMQ)
 *          + LED RGB WS2812 (GPIO 48) bao trang thai Wi-Fi / MQTT / Lenh dieu khien.
 *
 * So do noi day ESP32-S3 SuperMini <-> STM32F103C8T6 (Viettrungcute):
 *   - ESP32-S3 pad RX (GPIO 44) <--- STM32 PA9  (USART1_TX)
 *   - ESP32-S3 pad TX (GPIO 43) ---> STM32 PA10 (USART1_RX)
 *   - ESP32-S3 pad GND          <--> STM32 GND  (bat buoc noi chung mass)
 *   - ESP32-S3 pad 5V           <--- Nguon 5V ngoai (L298N 5V / mach ha ap 5V, KHONG lay 3V3 STM32)
 *   - Baudrate: 115200 bps, 8N1
 *
 * LED RGB WS2812 tren board (GPIO 48 - che do AUTO):
 *   - DO nhay nhanh (100 ms)   : chua co Wi-Fi
 *   - VANG nhay dup (2 lan/s)  : co Wi-Fi, dang ket noi MQTT
 *   - XANH LA nhay 1 lan/s     : Wi-Fi + MQTT OK (dang chay binh thuong)
 *   - XANH DUONG sang dam      : nhan lenh LED_ON tu WinForms
 *   - TAT HAN                  : nhan lenh LED_OFF tu WinForms
 */

#include <stdio.h>
#include <string.h>
#include <ctype.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "nvs_flash.h"
#include "driver/uart.h"
#include "driver/gpio.h"
#include "driver/rmt_tx.h"
#include "mqtt_client.h"

/* ================= 1. WI-FI (2.4 GHz) ================= */
/* Dien SSID va mat khau Wi-Fi cua ban truoc khi nap code */
#define WIFI_SSID           "YOUR_WIFI_SSID"
#define WIFI_PASS           "YOUR_WIFI_PASSWORD"

/* ================= 2. MQTT (HIVEMQ) ================= */
#define MQTT_BROKER_URI     "mqtt://broker.hivemq.com:1883"
#define MQTT_TOPIC_CONTROL  "viamlab/esp32/control"
#define MQTT_TOPIC_SENSOR   "viamlab/esp32/sensor"
#define MQTT_TOPIC_STATUS   "viamlab/esp32/status"

/* ================= 3. CHAN ESP32-S3 SUPERMINI ================= */
#define RGB_LED_PIN         GPIO_NUM_48   /* LED RGB WS2812 in chu "48" tren board */
#define STM32_UART_PORT     UART_NUM_1    /* UART1 (USB-C dung USB Serial/JTAG rieng) */
#define STM32_TX_PIN        GPIO_NUM_43   /* Pad in chu "TX" tren board -> STM32 PA10 (RX1) */
#define STM32_RX_PIN        GPIO_NUM_44   /* Pad in chu "RX" tren board <- STM32 PA9  (TX1) */
#define STM32_BAUD          115200
#define UART_BUF_SIZE       1024
#define LINE_BUF_MAX        256

#define RECONNECT_MIN_MS    1000
#define RECONNECT_MAX_MS    30000

static const char *TAG = "ESP32S3_MQTT";

static EventGroupHandle_t s_evt;
#define WIFI_BIT  BIT0
#define MQTT_BIT  BIT1

typedef enum { LED_AUTO = 0, LED_FORCE_ON, LED_FORCE_OFF } led_mode_t;
static volatile led_mode_t s_led_mode = LED_AUTO;

static esp_mqtt_client_handle_t s_mqtt = NULL;
static esp_timer_handle_t       s_reconnect_timer;
static uint32_t                 s_backoff_ms = RECONNECT_MIN_MS;
static volatile uint32_t        s_uart_rx_count = 0;

/* RMT handle cho LED RGB WS2812 GPIO 48 */
static rmt_channel_handle_t s_led_chan = NULL;
static rmt_encoder_handle_t s_led_enc  = NULL;

/* ==================== TIEN ICH ==================== */
static char *trim(char *s)
{
    while (isspace((unsigned char)*s)) s++;
    char *e = s + strlen(s);
    while (e > s && isspace((unsigned char)e[-1])) *--e = '\0';
    return s;
}

static inline bool is_set(EventBits_t b) { return (xEventGroupGetBits(s_evt) & b) == b; }

/* ==================== LED RGB WS2812 (GPIO 48) ==================== */
static void rgb_led_init(void)
{
    const rmt_tx_channel_config_t tx_cfg = {
        .gpio_num          = RGB_LED_PIN,
        .clk_src           = RMT_CLK_SRC_DEFAULT,
        .resolution_hz     = 10000000, /* 10 MHz -> 1 tick = 0.1 us */
        .mem_block_symbols = 64,
        .trans_queue_depth = 4,
    };
    ESP_ERROR_CHECK(rmt_new_tx_channel(&tx_cfg, &s_led_chan));

    /* Chuan timing WS2812B: T0H=0.35us(4), T0L=0.80us(8), T1H=0.80us(8), T1L=0.40us(4) */
    const rmt_bytes_encoder_config_t enc_cfg = {
        .bit0 = { .level0 = 1, .duration0 = 4, .level1 = 0, .duration1 = 8 },
        .bit1 = { .level0 = 1, .duration0 = 8, .level1 = 0, .duration1 = 4 },
        .flags.msb_first = 1,
    };
    ESP_ERROR_CHECK(rmt_new_bytes_encoder(&enc_cfg, &s_led_enc));
    ESP_ERROR_CHECK(rmt_enable(s_led_chan));
}

static void rgb_led_set(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_led_chan || !s_led_enc) return;
    uint8_t grb[3] = { g, r, b }; /* Thu tu byte WS2812B: G-R-B */
    const rmt_transmit_config_t cfg = { .loop_count = 0 };
    if (rmt_transmit(s_led_chan, s_led_enc, grb, sizeof(grb), &cfg) == ESP_OK) {
        rmt_tx_wait_all_done(s_led_chan, pdMS_TO_TICKS(50));
    }
}

static void led_task(void *arg)
{
    (void)arg;
    while (1) {
        switch (s_led_mode) {
        case LED_FORCE_ON:
            rgb_led_set(0, 0, 40);   /* Xanh duong: LED_ON */
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        case LED_FORCE_OFF:
            rgb_led_set(0, 0, 0);    /* Tat: LED_OFF */
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        default:
            break;
        }

        if (!is_set(WIFI_BIT)) {
            /* DO nhay nhanh: chua ket noi Wi-Fi */
            rgb_led_set(32, 0, 0); vTaskDelay(pdMS_TO_TICKS(100));
            rgb_led_set(0, 0, 0);  vTaskDelay(pdMS_TO_TICKS(100));
        } else if (!is_set(MQTT_BIT)) {
            /* VANG nhay dup: co Wi-Fi, dang ket noi MQTT */
            for (int i = 0; i < 2; i++) {
                rgb_led_set(28, 22, 0); vTaskDelay(pdMS_TO_TICKS(60));
                rgb_led_set(0, 0, 0);   vTaskDelay(pdMS_TO_TICKS(140));
            }
            vTaskDelay(pdMS_TO_TICKS(600));
        } else {
            /* XANH LA nhay nhip song 1 lan/s: Wi-Fi + MQTT OK */
            rgb_led_set(0, 28, 0); vTaskDelay(pdMS_TO_TICKS(60));
            rgb_led_set(0, 0, 0);  vTaskDelay(pdMS_TO_TICKS(940));
        }
    }
}

/* ==================== MQTT ==================== */
static void mqtt_event_handler(void *args, esp_event_base_t base, int32_t id, void *data)
{
    (void)args; (void)base;
    esp_mqtt_event_handle_t ev = data;

    switch ((esp_mqtt_event_id_t)id) {
    case MQTT_EVENT_CONNECTED:
        xEventGroupSetBits(s_evt, MQTT_BIT);
        esp_mqtt_client_subscribe(ev->client, MQTT_TOPIC_CONTROL, 0);
        esp_mqtt_client_publish(ev->client, MQTT_TOPIC_STATUS, "online", 0, 1, 1);
        ESP_LOGI(TAG, "MQTT OK, sub: %s", MQTT_TOPIC_CONTROL);
        break;

    case MQTT_EVENT_DISCONNECTED:
        xEventGroupClearBits(s_evt, MQTT_BIT);
        ESP_LOGW(TAG, "Mat MQTT, tu ket noi lai...");
        break;

    case MQTT_EVENT_DATA: {
        if (ev->topic_len != (int)strlen(MQTT_TOPIC_CONTROL) ||
            memcmp(ev->topic, MQTT_TOPIC_CONTROL, ev->topic_len) != 0) break;

        char buf[64];
        int  n = ev->data_len < (int)sizeof(buf) - 3 ? ev->data_len : (int)sizeof(buf) - 3;
        memcpy(buf, ev->data, n);
        buf[n] = '\0';
        char *cmd = trim(buf);

        ESP_LOGI(TAG, "RX [%s]: %s", MQTT_TOPIC_CONTROL, cmd);

        if      (!strcmp(cmd, "LED_ON"))   s_led_mode = LED_FORCE_ON;
        else if (!strcmp(cmd, "LED_OFF"))  s_led_mode = LED_FORCE_OFF;
        else if (!strcmp(cmd, "LED_AUTO")) s_led_mode = LED_AUTO;

        /* Chuyen tiep lenh xuong STM32 qua UART1 (pad TX=GPIO43 -> STM32 PA10) */
        size_t len = strlen(cmd);
        cmd[len] = '\r'; cmd[len + 1] = '\n';
        uart_write_bytes(STM32_UART_PORT, cmd, len + 2);
        break;
    }

    case MQTT_EVENT_ERROR:
        ESP_LOGE(TAG, "MQTT_EVENT_ERROR");
        break;

    default:
        break;
    }
}

static void mqtt_app_start(void)
{
    static char client_id[32];
    uint8_t mac[6];
    esp_read_mac(mac, ESP_MAC_WIFI_STA);
    snprintf(client_id, sizeof(client_id), "ESP32S3_ViamLab_%02X%02X%02X", mac[3], mac[4], mac[5]);

    const esp_mqtt_client_config_t cfg = {
        .broker.address.uri     = MQTT_BROKER_URI,
        .credentials.client_id  = client_id,
        .session.keepalive      = 30,
        .session.last_will = {
            .topic  = MQTT_TOPIC_STATUS,
            .msg    = "offline",
            .qos    = 1,
            .retain = 1,
        },
    };

    s_mqtt = esp_mqtt_client_init(&cfg);
    ESP_ERROR_CHECK(esp_mqtt_client_register_event(s_mqtt, ESP_EVENT_ANY_ID, mqtt_event_handler, NULL));
    ESP_ERROR_CHECK(esp_mqtt_client_start(s_mqtt));
}

/* ==================== WI-FI ==================== */
static void reconnect_cb(void *arg) { (void)arg; esp_wifi_connect(); }

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;

    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        ESP_LOGI(TAG, "Ket noi Wi-Fi \"%s\"...", WIFI_SSID);
        esp_wifi_connect();

    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(s_evt, WIFI_BIT | MQTT_BIT);
        ESP_LOGW(TAG, "Mat Wi-Fi, thu lai sau %lu ms", (unsigned long)s_backoff_ms);
        esp_timer_stop(s_reconnect_timer);
        esp_timer_start_once(s_reconnect_timer, (uint64_t)s_backoff_ms * 1000);
        s_backoff_ms = s_backoff_ms * 2 > RECONNECT_MAX_MS ? RECONNECT_MAX_MS : s_backoff_ms * 2;

    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *e = data;
        s_backoff_ms = RECONNECT_MIN_MS;
        xEventGroupSetBits(s_evt, WIFI_BIT);
        ESP_LOGI(TAG, "Wi-Fi OK, IP: " IPSTR, IP2STR(&e->ip_info.ip));
        if (s_mqtt == NULL) mqtt_app_start();
    }
}

static void wifi_init_sta(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

    const esp_timer_create_args_t targs = { .callback = reconnect_cb, .name = "wifi_rc" };
    ESP_ERROR_CHECK(esp_timer_create(&targs, &s_reconnect_timer));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL, NULL));

    wifi_config_t wc = { 0 };
    strncpy((char *)wc.sta.ssid,     WIFI_SSID, sizeof(wc.sta.ssid) - 1);
    strncpy((char *)wc.sta.password, WIFI_PASS, sizeof(wc.sta.password) - 1);
    wc.sta.threshold.authmode = sizeof(WIFI_PASS) > 1 ? WIFI_AUTH_WPA_WPA2_PSK : WIFI_AUTH_OPEN;

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wc));
    ESP_ERROR_CHECK(esp_wifi_start());
}

/* ==================== HARDWARE ==================== */
static void hardware_init(void)
{
    rgb_led_init();
    rgb_led_set(0, 0, 0);

    const uart_config_t uc = {
        .baud_rate  = STM32_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(STM32_UART_PORT, UART_BUF_SIZE, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(STM32_UART_PORT, &uc));
    ESP_ERROR_CHECK(uart_set_pin(STM32_UART_PORT, STM32_TX_PIN, STM32_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
}

/* ==================== UART1 -> MQTT ==================== */
static void uart_to_mqtt_task(void *arg)
{
    (void)arg;
    uint8_t chunk[128];
    char    line[LINE_BUF_MAX];
    size_t  len = 0;
    bool    overflow = false;

    while (1) {
        int n = uart_read_bytes(STM32_UART_PORT, chunk, sizeof(chunk), pdMS_TO_TICKS(50));
        for (int i = 0; i < n; i++) {
            char c = (char)chunk[i];

            if (c == '\n') {
                if (!overflow) {
                    line[len] = '\0';
                    char *msg = trim(line);
                    if (*msg) {
                        s_uart_rx_count++;
                        if (is_set(MQTT_BIT)) {
                            esp_mqtt_client_publish(s_mqtt, MQTT_TOPIC_SENSOR, msg, 0, 0, 0);
                        }
                        ESP_LOGI(TAG, "[UART->MQTT]: %s", msg);
                    }
                }
                len = 0;
                overflow = false;
            } else if (c != '\r') {
                if (len < LINE_BUF_MAX - 1) line[len++] = c;
                else overflow = true;
            }
        }
    }
}

/* ==================== HEARTBEAT MQTT 5 S ==================== */
static void status_task(void *arg)
{
    (void)arg;
    char msg[64];
    TickType_t last = xTaskGetTickCount();

    while (1) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(5000));
        if (!is_set(WIFI_BIT | MQTT_BIT)) continue;

        int rssi = 0;
        esp_wifi_sta_get_rssi(&rssi);
        snprintf(msg, sizeof(msg), "ESP32-S3 online - RSSI: %d dBm | UART_RX: %lu",
                 rssi, (unsigned long)s_uart_rx_count);
        esp_mqtt_client_publish(s_mqtt, MQTT_TOPIC_STATUS, msg, 0, 0, 0);
    }
}

/* ==================== app_main ==================== */
void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    s_evt = xEventGroupCreate();
    hardware_init();

    xTaskCreate(led_task,          "led",          2048, NULL, 2, NULL);
    xTaskCreate(uart_to_mqtt_task, "uart_to_mqtt", 4096, NULL, 5, NULL);
    xTaskCreate(status_task,       "mqtt_status",  3072, NULL, 3, NULL);

    wifi_init_sta();
}
