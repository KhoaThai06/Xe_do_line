/**
  * @file    esp32_uart.c
  * @brief   Giao tiep HAL USART1 (PA9/PA10, 115200 8N1) dung ngat non-blocking:
  *            - Gui telemetry Fuzzy-PID 20 Hz (50 ms) co loc trung binh chong rang cua 10 mau.
  *            - Nhan lenh dieu khien LED tu ESP32 (LED_ON / LED_OFF / LED_AUTO).
  *          Khong dung <stdio.h>/snprintf de tranh treo semihosting khi chay pin doc lap.
  */

#include "esp32_uart.h"
#include <string.h>

UART_HandleTypeDef         g_esp32_huart1;
volatile ESP32_Telemetry_t g_esp32_telemetry;

#if (ESP32_UART_ENABLE != 0U)

#define SO_MAU_TICH_LUY_TOI_DA  64U

/* Bo dem truyen/nhan va bien tich luy trung binh 50 ms */
static char     s_bo_dem_gui[ESP32_UART_TX_BUF_SIZE];
static uint8_t  s_byte_nhan        = 0U;
static char     s_dong_lenh_nhan[ESP32_UART_RX_BUF_SIZE];
static uint16_t s_vi_tri_nhan      = 0U;
static uint32_t s_moc_gui_cuoi_ms  = 0U;
static uint8_t  s_uart_san_sang    = 0U;

static float    s_tong_e           = 0.0f;
static float    s_tong_edot        = 0.0f;
static float    s_tong_u           = 0.0f;
static float    s_tong_vbase       = 0.0f;
static uint16_t s_so_mau_tich_luy  = 0U;

/* ============================================================================
 * 1. CAU HINH PHAN CUNG HAL USART1 (PA9 = TX, PA10 = RX)
 * ============================================================================ */

void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef gpio = {0};

    if (huart->Instance == ESP32_UART_INSTANCE)
    {
        __HAL_RCC_USART1_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();

        gpio.Pin   = ESP32_UART_TX_PIN;
        gpio.Mode  = GPIO_MODE_AF_PP;
        gpio.Speed = GPIO_SPEED_FREQ_HIGH;
        HAL_GPIO_Init(ESP32_UART_GPIO_PORT, &gpio);

        gpio.Pin  = ESP32_UART_RX_PIN;
        gpio.Mode = GPIO_MODE_INPUT;
        gpio.Pull = GPIO_PULLUP;
        HAL_GPIO_Init(ESP32_UART_GPIO_PORT, &gpio);

        /* Uu tien ngat thap hon ADC DMA (0) de khong lam tre vong lap 200 Hz */
        HAL_NVIC_SetPriority(USART1_IRQn, 2U, 0U);
        HAL_NVIC_EnableIRQ(USART1_IRQn);
    }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef *huart)
{
    if (huart->Instance == ESP32_UART_INSTANCE)
    {
        __HAL_RCC_USART1_CLK_DISABLE();
        HAL_GPIO_DeInit(ESP32_UART_GPIO_PORT, ESP32_UART_TX_PIN | ESP32_UART_RX_PIN);
        HAL_NVIC_DisableIRQ(USART1_IRQn);
    }
}

/* ============================================================================
 * 2. NGAT NHAN LENH TU ESP32 (LED_ON / LED_OFF / LED_AUTO)
 * ============================================================================ */

/* Giai ma 1 dong lenh hoan chinh nhan tu ESP32 */
static void UART_XuLyLenhNhan(const char *lenh)
{
    if (strcmp(lenh, "LED_ON") == 0)
    {
        g_esp32_telemetry.led_override = 1;
        g_esp32_telemetry.rx_cmd_count++;
    }
    else if (strcmp(lenh, "LED_OFF") == 0)
    {
        g_esp32_telemetry.led_override = 0;
        g_esp32_telemetry.rx_cmd_count++;
    }
    else if (strcmp(lenh, "LED_AUTO") == 0)
    {
        g_esp32_telemetry.led_override = -1;
        g_esp32_telemetry.rx_cmd_count++;
    }
}

void USART1_IRQHandler(void)
{
    HAL_UART_IRQHandler(&g_esp32_huart1);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != ESP32_UART_INSTANCE) return;

    if (s_byte_nhan == '\r' || s_byte_nhan == '\n')
    {
        if (s_vi_tri_nhan > 0U)
        {
            s_dong_lenh_nhan[s_vi_tri_nhan] = '\0';
            UART_XuLyLenhNhan(s_dong_lenh_nhan);
            s_vi_tri_nhan = 0U;
        }
    }
    else if (s_vi_tri_nhan < (ESP32_UART_RX_BUF_SIZE - 1U))
    {
        s_dong_lenh_nhan[s_vi_tri_nhan++] = (char)s_byte_nhan;
    }
    else
    {
        s_vi_tri_nhan = 0U;
    }

    (void)HAL_UART_Receive_IT(&g_esp32_huart1, &s_byte_nhan, 1U);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != ESP32_UART_INSTANCE) return;

    __HAL_UART_CLEAR_PEFLAG(huart);
    __HAL_UART_CLEAR_FEFLAG(huart);
    __HAL_UART_CLEAR_NEFLAG(huart);
    __HAL_UART_CLEAR_OREFLAG(huart);
    s_vi_tri_nhan = 0U;
    (void)HAL_UART_Receive_IT(&g_esp32_huart1, &s_byte_nhan, 1U);
}

/* ============================================================================
 * 3. DONG GOI CHUOI TELEMETRY (KHONG DUNG STDIO / SEMIHOSTING)
 * ============================================================================ */

/* Noi chuoi van ban vao bo dem gui */
static uint16_t Chuoi_GhepVanBan(char *dich, uint16_t vi_tri, uint16_t suc_chua, const char *chuoi)
{
    while (*chuoi != '\0' && vi_tri < suc_chua)
    {
        dich[vi_tri++] = *chuoi++;
    }
    return vi_tri;
}

/* Dinh dang so thuc 2 chu so thap phan (vi du: -12.34) ma khong goi printf/snprintf */
static uint16_t Chuoi_GhepSoThuc2SoLe(char *dich, uint16_t vi_tri, uint16_t suc_chua, float gia_tri)
{
    int32_t  so_nguyen_x100;
    uint32_t tri_tuyet_doi, phan_nguyen, phan_thap_phan;
    char     chu_so_dao[10];
    uint16_t so_chu_so = 0U;

    /* Chong NaN va gioi han bien do trong [-999.99, +999.99] */
    if (!(gia_tri == gia_tri))   gia_tri = 0.0f;
    else if (gia_tri >  999.99f) gia_tri =  999.99f;
    else if (gia_tri < -999.99f) gia_tri = -999.99f;

    so_nguyen_x100 = (gia_tri >= 0.0f)
                   ? (int32_t)(gia_tri * 100.0f + 0.5f)
                   : (int32_t)(gia_tri * 100.0f - 0.5f);

    if (so_nguyen_x100 < 0)
    {
        if (vi_tri < suc_chua) dich[vi_tri++] = '-';
        tri_tuyet_doi = (uint32_t)(-so_nguyen_x100);
    }
    else
    {
        tri_tuyet_doi = (uint32_t)so_nguyen_x100;
    }

    phan_nguyen    = tri_tuyet_doi / 100U;
    phan_thap_phan = tri_tuyet_doi % 100U;

    do
    {
        chu_so_dao[so_chu_so++] = (char)('0' + (phan_nguyen % 10U));
        phan_nguyen /= 10U;
    } while (phan_nguyen > 0U && so_chu_so < 10U);

    while (so_chu_so > 0U && vi_tri < suc_chua)
    {
        dich[vi_tri++] = chu_so_dao[--so_chu_so];
    }

    if ((vi_tri + 3U) <= suc_chua)
    {
        dich[vi_tri++] = '.';
        dich[vi_tri++] = (char)('0' + (phan_thap_phan / 10U));
        dich[vi_tri++] = (char)('0' + (phan_thap_phan % 10U));
    }

    return vi_tri;
}

/* Dong goi ban tin "e=...,edot=...,u=...,vbase=...\r\n" vao s_bo_dem_gui */
static uint16_t UART_DongGoiKhungTelemetry(float e, float edot, float u, float vbase)
{
    uint16_t do_dai   = 0U;
    uint16_t suc_chua = ESP32_UART_TX_BUF_SIZE - 2U;

    do_dai = Chuoi_GhepVanBan     (s_bo_dem_gui, do_dai, suc_chua, "e=");
    do_dai = Chuoi_GhepSoThuc2SoLe(s_bo_dem_gui, do_dai, suc_chua, e);
    do_dai = Chuoi_GhepVanBan     (s_bo_dem_gui, do_dai, suc_chua, ",edot=");
    do_dai = Chuoi_GhepSoThuc2SoLe(s_bo_dem_gui, do_dai, suc_chua, edot);
    do_dai = Chuoi_GhepVanBan     (s_bo_dem_gui, do_dai, suc_chua, ",u=");
    do_dai = Chuoi_GhepSoThuc2SoLe(s_bo_dem_gui, do_dai, suc_chua, u);
    do_dai = Chuoi_GhepVanBan     (s_bo_dem_gui, do_dai, suc_chua, ",vbase=");
    do_dai = Chuoi_GhepSoThuc2SoLe(s_bo_dem_gui, do_dai, suc_chua, vbase);

    s_bo_dem_gui[do_dai++] = '\r';
    s_bo_dem_gui[do_dai++] = '\n';
    return do_dai;
}

/* ============================================================================
 * 4. KHOI TAO & GUI TELEMETRY FUZZY-PID 20 HZ (NON-BLOCKING)
 * ============================================================================ */

void ESP32_UART_Init(void)
{
    memset((void *)&g_esp32_telemetry, 0, sizeof(g_esp32_telemetry));
    g_esp32_telemetry.led_override = -1;

    g_esp32_huart1.Instance          = ESP32_UART_INSTANCE;
    g_esp32_huart1.Init.BaudRate     = ESP32_UART_BAUDRATE;
    g_esp32_huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    g_esp32_huart1.Init.StopBits     = UART_STOPBITS_1;
    g_esp32_huart1.Init.Parity       = UART_PARITY_NONE;
    g_esp32_huart1.Init.Mode         = UART_MODE_TX_RX;
    g_esp32_huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    g_esp32_huart1.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&g_esp32_huart1) != HAL_OK)
    {
        s_uart_san_sang = 0U;
        return;
    }

    s_vi_tri_nhan     = 0U;
    s_moc_gui_cuoi_ms = HAL_GetTick();
    s_tong_e          = 0.0f;
    s_tong_edot       = 0.0f;
    s_tong_u          = 0.0f;
    s_tong_vbase      = 0.0f;
    s_so_mau_tich_luy = 0U;
    s_uart_san_sang   = 1U;

    (void)HAL_UART_Receive_IT(&g_esp32_huart1, &s_byte_nhan, 1U);
}

void ESP32_UART_SendTelemetry(float e, float edot, float u, float vbase, uint32_t now_ms)
{
    float    tb_e, tb_edot, tb_u, tb_vbase;
    uint16_t do_dai_goi;

    if (s_uart_san_sang == 0U) return;

    /* 1. Tich luy trung binh chong rang cua (anti-aliasing) trong khung 50 ms */
    if (s_so_mau_tich_luy < SO_MAU_TICH_LUY_TOI_DA)
    {
        s_tong_e     += e;
        s_tong_edot  += edot;
        s_tong_u     += u;
        s_tong_vbase += vbase;
        s_so_mau_tich_luy++;
    }

    /* 2. Tu dong khoi phuc kenh nhan neu mat dong bo do rut/cam day ESP32 */
    if (g_esp32_huart1.RxState == HAL_UART_STATE_READY)
    {
        (void)HAL_UART_Receive_IT(&g_esp32_huart1, &s_byte_nhan, 1U);
    }

    /* 3. Chi gui khi du chu ky 50 ms (20 Hz) va UART TX dang ranh */
    if ((now_ms - s_moc_gui_cuoi_ms) < ESP32_UART_TX_PERIOD_MS) return;
    if (g_esp32_huart1.gState != HAL_UART_STATE_READY) return;

    s_moc_gui_cuoi_ms = now_ms;

    /* 4. Lay trung binh cac mau tich luy roi xoa bo dem tich luy */
    if (s_so_mau_tich_luy > 0U)
    {
        float nghich_dao_mau = 1.0f / (float)s_so_mau_tich_luy;
        tb_e     = s_tong_e     * nghich_dao_mau;
        tb_edot  = s_tong_edot  * nghich_dao_mau;
        tb_u     = s_tong_u     * nghich_dao_mau;
        tb_vbase = s_tong_vbase * nghich_dao_mau;
    }
    else
    {
        tb_e     = e;
        tb_edot  = edot;
        tb_u     = u;
        tb_vbase = vbase;
    }

    s_tong_e          = 0.0f;
    s_tong_edot       = 0.0f;
    s_tong_u          = 0.0f;
    s_tong_vbase      = 0.0f;
    s_so_mau_tich_luy = 0U;

    g_esp32_telemetry.e     = tb_e;
    g_esp32_telemetry.edot  = tb_edot;
    g_esp32_telemetry.u     = tb_u;
    g_esp32_telemetry.vbase = tb_vbase;

    /* 5. Dong goi va gui non-blocking bang ngat TX */
    do_dai_goi = UART_DongGoiKhungTelemetry(tb_e, tb_edot, tb_u, tb_vbase);
    if (HAL_UART_Transmit_IT(&g_esp32_huart1, (uint8_t *)s_bo_dem_gui, do_dai_goi) == HAL_OK)
    {
        g_esp32_telemetry.tx_count++;
    }
}

int8_t ESP32_UART_GetLedOverride(void)
{
    return g_esp32_telemetry.led_override;
}

#else

void ESP32_UART_Init(void) { g_esp32_telemetry.led_override = -1; }
void ESP32_UART_SendTelemetry(float e, float edot, float u, float vbase, uint32_t now_ms)
{
    (void)e; (void)edot; (void)u; (void)vbase; (void)now_ms;
}
int8_t ESP32_UART_GetLedOverride(void) { return -1; }

#endif /* ESP32_UART_ENABLE */
