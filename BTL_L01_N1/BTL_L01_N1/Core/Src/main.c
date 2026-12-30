/**
  * @file    main.c
  * @brief   Chuong trinh chinh xe do line 8 mat Analog dung Fuzzy-PID 5x5 tren STM32F103C8T6.
  *
  * Luong hoat dong tong the (200 Hz = moi 5 ms):
  *   [1] Doc cam bien 8 mat (do_line)
  *         -> Lay ADC DMA -> Chuan hoa [0..1] -> Tim cum vach den -> Tinh vi tri & phan loai goc cua.
  *   [2] Xac dinh trang thai xe (TrangThai_XacDinhTiepTheo -> g_trang_thai_xe)
  *         -> TRANG_THAI_LOI_CAM_BIEN        : Cam bien loi / rut day -> dung an toan.
  *         -> TRANG_THAI_BAM_LINE            : Thay vach thuong       -> chay Fuzzy-PID + vi sai muot.
  *         -> TRANG_THAI_CUA_GOC_90          : Bat goc vuong chu L    -> cua luc cao (+410 / 0).
  *         -> TRANG_THAI_MAT_LINE_GIU_HUONG  : Mat line < 10 ms       -> giu huong lai cu.
  *         -> TRANG_THAI_MAT_LINE_TIM_VACH_1 : Mat line 10..50 ms     -> quay tim vach (+415 / 0).
  *         -> TRANG_THAI_MAT_LINE_TIM_VACH_2 : Mat line 50 ms..1.6 s  -> xoay tam manh (+445 / -290).
  *         -> TRANG_THAI_DUNG_XE             : Mat line >= 1.6 s      -> dung han (het sa hinh).
  *   [3] Thuc thi hanh dong theo trang thai (switch g_trang_thai_xe) + gui telemetry ESP32 + LED PC13.
  */

#include "main.h"
#include "fuzzy_pid.h"
#include "esp32_uart.h"
#include <math.h>
#include <string.h>

/* ============================================================================
 * 1. HANG SO CAU HINH XE & BO DIEU KHIEN
 * ============================================================================ */

/* PWM & chieu quay 2 dong co tren cau H L298N */
#define PWM_TOI_DA                  999
#define DAO_CHIEU_BANH_TRAI         1U      /* Banh Trai (Kenh B): PB7, PB12/PB13 */
#define DAO_CHIEU_BANH_PHAI         1U      /* Banh Phai (Kenh A): PB6, PB14/PB15 */

/* Toc do hanh trinh, do nhay lai & bu vung chet (nguon 3x18650 ~12V) */
#define TY_LE_TOC_DO_TONG               0.48f   /* Chinh 0.40..0.55 de thay doi toc do xe */
#define TY_LE_TOC_DO_TOI_THIEU          0.36f
#define DO_NHAY_LAI_CO_SO               0.62f
#define SAN_BANH_TRONG_QUY_CHUAN        1.0f    /* San banh trong khi cua (~129/999 PWM) */
#define SAN_BANH_TRONG_THANG_QUY_CHUAN  7.0f    /* San banh trong khi di thang (~182/999 PWM) */
#define TRAN_BANH_NGOAI_QUY_CHUAN       31.5f   /* Tran banh ngoai (~397/999 PWM) */
#define BU_VUNG_CHET_PWM_PHAN_TRAM      12.0f   /* Bu vung chet 12% cho L298N */

/* Gioi han buoc tang/giam PWM moi 5 ms (giup xe luot muot, khong giat) */
#define BUOC_TANG_PWM_THUONG            14      /* Duong thang / cua U: tang em */
#define BUOC_GIAM_PWM_THUONG            22      /* Duong thang / cua U: giam min */
#define BUOC_TANG_PWM_CUA_GAT           55      /* Goc 90 do / mat line: tang du luc */
#define BUOC_GIAM_PWM_CUA_GAT           85      /* Goc 90 do / nha lai: giam nhanh */
#define NGUONG_CHENH_PWM_CUA_GAT        220     /* Chenh lech 2 banh > 220 PWM moi tinh la cua rat gat */
#define NGUONG_GIAM_CHENH_PWM           55      /* Muc giam chenh lech de nhan biet dang tra lai */

/* Chu ky dieu khien & loc cam bien 8 mat */
#define CHU_KY_DIEU_KHIEN_MS            5U      /* 5 ms = 200 Hz */
#define CHU_KY_DIEU_KHIEN_GIAY          0.005f
#define THOI_GIAN_ON_DINH_ADC_MS        400U
#define VACH_DEN_LA_ADC_CAO             1U      /* 1: Vach den cho gia tri ADC cao hon nen trang */
#define NGUONG_ADC_LOI_CAM_BIEN         80U     /* ADC max < 80 -> nghi ngo dut day / mat nguon cam bien */
#define NGUONG_ADC_NEN_TRANG            3380U   /* ADC max < 3380 va it tuong phan -> nen trang hoan toan */
#define NGUONG_TUONG_PHAN_NEN_TRANG     580U
#define DO_TUONG_PHAN_TOI_THIEU         450U
#define NGUONG_CAT_NHIEU_SAN            0.20f
#define HE_SO_LOC_ADC_THO               0.85f
#define HE_SO_LOC_VI_TRI                0.60f
#define DAU_CHIEU_LAI                   (-1.0f)

/* Thoi gian khoa huong tranh nhay cum vach phu (moi chu ky = 5 ms) */
#define SO_CHU_KY_KHOA_GOC_90           32U     /* 160 ms sau khi bat goc vuong 90 do */
#define SO_CHU_KY_KHOA_MEP              22U     /* 110 ms khi cham mep ngoai */
#define SO_CHU_KY_KHOA_GAN_MEP          20U     /* 100 ms khi bam sat mep */

/* Thong so giam toc cua, cua goc 90 do & khoi phuc mat line */
#define TOC_DO_GIU_HUONG_PHAN_TRAM      20.0f
#define HE_SO_GIAM_TOC_THEO_CUA         2.6f
#define TOC_DO_NEN_TOI_THIEU            15.0f
#define PWM_NGOAI_CUA_90                410     /* Goc 90 do: banh ngoai +410 */
#define PWM_TRONG_CUA_90                0       /* Goc 90 do: banh trong tha troi 0 */
#define SO_CHU_KY_GIU_HUONG             2U      /* < 10 ms */
#define SO_CHU_KY_RESET_PID             6U      /* >= 30 ms mat line: reset toan bo PID khi thay lai */
#define SO_CHU_KY_TIM_VACH_1            10U     /* 10 .. 50 ms */
#define PWM_NGOAI_TIM_VACH_1            415
#define PWM_TRONG_TIM_VACH_1            0
#define PWM_NGOAI_TIM_VACH_2            445     /* 50 ms .. 1.6 s */
#define PWM_TRONG_TIM_VACH_2           (-290)
#define SO_CHU_KY_DUNG_AN_TOAN          320U    /* >= 1.6 s: dung han */
#define HE_SO_KP_GIU_HUONG              17.0f

/* ============================================================================
 * 2. TRANG THAI XE, KIEU DU LIEU & BIEN TOAN CUC
 * ============================================================================ */

/* 7 trang thai hoat dong chinh cua xe (xem truc tiep trong Keil Debug Watch) */
typedef enum {
    TRANG_THAI_LOI_CAM_BIEN = 0,        /* Cam bien loi / rut day -> dung an toan */
    TRANG_THAI_BAM_LINE,                /* Bam line binh thuong   -> Fuzzy-PID + vi sai muot */
    TRANG_THAI_CUA_GOC_90,              /* Bat goc vuong chu L    -> cua luc cao (+410 / 0) */
    TRANG_THAI_MAT_LINE_GIU_HUONG,      /* Mat line < 10 ms       -> giu goc lai cu */
    TRANG_THAI_MAT_LINE_TIM_VACH_1,     /* Mat line 10..50 ms     -> quay tim vach (+415 / 0) */
    TRANG_THAI_MAT_LINE_TIM_VACH_2,     /* Mat line 50 ms..1.6 s  -> xoay tam manh (+445 / -290) */
    TRANG_THAI_DUNG_XE                  /* Mat line >= 1.6 s      -> dung han (het sa hinh) */
} TrangThaiXe_t;

/* Loai goc cua phat hien duoc tren thanh 8 mat */
typedef enum {
    GOC_VUONG_90_TRAI = -2,             /* Goc vuong 90 do re Trai */
    CHAM_MEP_TRAI     = -1,             /* Cham mep ngoai Trai (cua cong / chu U) */
    DUONG_THUONG      =  0,             /* Duong thang / cua em */
    CHAM_MEP_PHAI     =  1,             /* Cham mep ngoai Phai (cua cong / chu U) */
    GOC_VUONG_90_PHAI =  2              /* Goc vuong 90 do re Phai */
} LoaiGocCua_t;

typedef struct {
    uint16_t raw[LINE_SENSOR_COUNT];        /* Gia tri ADC da loc (0..4095) */
    uint16_t min_cal[LINE_SENSOR_COUNT];    /* Nguong nen trang tung mat */
    uint16_t max_cal[LINE_SENSOR_COUNT];    /* Nguong vach den tung mat */
    float    norm[LINE_SENSOR_COUNT];       /* Do den chuan hoa [0.0 .. 1.0] */
    float    position;                      /* Vi tri vach [-3.5 .. +3.5] mat */
    float    last_position;                 /* Huong vach cuoi cung truoc khi mat */
    uint8_t  line_detected;                 /* 1: thay vach, 0: mat vach */
    int8_t   corner_dir;                    /* Gia tri theo LoaiGocCua_t */
    uint16_t frame_min;
    uint16_t frame_max;
    uint16_t frame_span;
    uint32_t update_count;
} LineSensor_t;

typedef struct {
    uint32_t mat_trai;                      /* Chi so mat trai nhat cua cum den */
    uint32_t mat_phai;                      /* Chi so mat phai nhat cua cum den */
    float    tong_tu_so;                    /* Tu so cong thuc trong tam */
    float    tong_trong_so;                 /* Mau so cong thuc trong tam */
} CumVachDen_t;

typedef struct {
    float ty_le_toc_do;                     /* Ty le toc do hanh trinh da gioi han */
    float san_banh_trong_cua;               /* San toc do banh trong khi cua */
    float san_banh_trong_thang;             /* San toc do banh trong khi di thang */
    float tran_banh_ngoai;                  /* Tran toc do banh ngoai */
    float he_so_lai;                        /* Do loi lai da quy chuan theo toc do */
} CauHinhLai_t;

/* Handle ngoai vi STM32 HAL (giu ten chuan HAL cho stm32f1xx_hal_msp.c / stm32f1xx_it.c) */
TIM_HandleTypeDef     htim4;
ADC_HandleTypeDef     hadc1;
DMA_HandleTypeDef     hdma_adc1;

/* Bien toan cuc de theo doi truc tiep trong Keil Debug Watch */
LineSensor_t          g_line_sensor;
FuzzyPID_Controller_t g_fuzzy_pid;
TrangThaiXe_t         g_trang_thai_xe = TRANG_THAI_DUNG_XE;
int16_t               g_pwm_trai      = 0;
int16_t               g_pwm_phai      = 0;

/* Bien trang thai noi bo */
static volatile uint16_t s_bo_dem_adc_dma[LINE_ADC_OVERSAMPLE][LINE_SENSOR_COUNT];
static float             s_adc_da_loc[LINE_SENSOR_COUNT];
static CauHinhLai_t      s_cau_hinh_lai;
static uint8_t           s_da_khoi_tao_loc    = 0U;
static uint8_t           s_dem_khoa_huong     = 0U;
static uint16_t          s_tuong_phan_cuc_dai = 0U;
static uint32_t          s_moc_dieu_khien_ms  = 0U;
static uint32_t          s_moc_nhay_led_ms    = 0U;
static uint32_t          s_so_chu_ky_mat_line = 0U;
static float             s_muc_do_vao_cua     = 0.0f;
static int16_t           s_pwm_muot_trai      = 0;
static int16_t           s_pwm_muot_phai      = 0;
static uint8_t           s_da_bat_lam_muot    = 0U;

/* Nguong nen trang / vach den do thuc nghiem cho 8 mat PA0..PA7 */
static const uint16_t s_nguong_trang_mac_dinh[LINE_SENSOR_COUNT] = {
    3380U, 3100U, 3050U, 3100U, 2800U, 2900U, 3100U, 3300U
};
static const uint16_t s_nguong_den_mac_dinh[LINE_SENSOR_COUNT] = {
    3850U, 3970U, 3950U, 3960U, 3950U, 3950U, 3990U, 3990U
};

/* Toa do hinh hoc cua 8 mat cam bien (goc 0 nam giua mat 3 va mat 4) */
static const float s_toa_do_8_mat[LINE_SENSOR_COUNT] = {
    -3.5f, -2.5f, -1.5f, -0.5f, 0.5f, 1.5f, 2.5f, 3.5f
};

/* Gioi han mot so thuc nam trong doan [min_val, max_val] */
static float GioiHanSoThuc(float gia_tri, float min_val, float max_val)
{
    if (gia_tri < min_val) return min_val;
    if (gia_tri > max_val) return max_val;
    return gia_tri;
}

/* Tinh truoc 1 lan bo tham so lai da quy chuan (tranh chia float lap lai moi 5 ms) */
static void DieuKhien_KhoiTaoCauHinhLai(void)
{
    float ty_le = GioiHanSoThuc(TY_LE_TOC_DO_TONG, TY_LE_TOC_DO_TOI_THIEU, 1.00f);

    s_cau_hinh_lai.ty_le_toc_do         = ty_le;
    s_cau_hinh_lai.san_banh_trong_cua   = SAN_BANH_TRONG_QUY_CHUAN       / ty_le;
    s_cau_hinh_lai.san_banh_trong_thang = SAN_BANH_TRONG_THANG_QUY_CHUAN / ty_le;
    s_cau_hinh_lai.tran_banh_ngoai      = TRAN_BANH_NGOAI_QUY_CHUAN      / ty_le;
    s_cau_hinh_lai.he_so_lai            = DO_NHAY_LAI_CO_SO              / ty_le;
}

/* ============================================================================
 * 3. XU LY CAM BIEN 8 MAT ANALOG (DOC ADC -> CHUAN HOA -> TRONG TAM -> GOC)
 * ============================================================================ */

/* Khoi tao lai toan bo du lieu cam bien va nap nguong calib mac dinh */
static void CamBien_KhoiTao(void)
{
    uint32_t i;

    memset(&g_line_sensor, 0, sizeof(g_line_sensor));
    memset(s_adc_da_loc, 0, sizeof(s_adc_da_loc));
    s_da_khoi_tao_loc    = 0U;
    s_dem_khoa_huong     = 0U;
    s_tuong_phan_cuc_dai = 0U;
    s_so_chu_ky_mat_line = 0U;
    s_muc_do_vao_cua     = 0.0f;
    s_pwm_muot_trai      = 0;
    s_pwm_muot_phai      = 0;
    s_da_bat_lam_muot    = 0U;

    for (i = 0U; i < LINE_SENSOR_COUNT; i++)
    {
        g_line_sensor.min_cal[i] = s_nguong_trang_mac_dinh[i];
        g_line_sensor.max_cal[i] = s_nguong_den_mac_dinh[i];
    }
}

/* Bao trang thai mat line: xoa loai goc cua va giu bien +-3.5 theo huong cu */
static void CamBien_BaoMatLine(uint8_t xoa_mang_chuan_hoa)
{
    if (xoa_mang_chuan_hoa != 0U)
    {
        memset(g_line_sensor.norm, 0, sizeof(g_line_sensor.norm));
    }

    g_line_sensor.corner_dir    = DUONG_THUONG;
    g_line_sensor.line_detected = 0U;

    if (g_line_sensor.last_position >= 0.0f)
    {
        g_line_sensor.position = 3.5f;
    }
    else
    {
        g_line_sensor.position = -3.5f;
    }
}

/* Doc 8 mat cam bien tu bo dem DMA (trung binh 6 mau/mat + loc EMA 0.85) */
static void CamBien_DocGiaTriTho(uint8_t co_loc_ema)
{
    uint32_t mat, mau;
    uint16_t min_khung = 4095U;
    uint16_t max_khung = 0U;

    for (mat = 0U; mat < LINE_SENSOR_COUNT; mat++)
    {
        uint32_t tong = 0U;
        uint16_t trung_binh;

        for (mau = 0U; mau < LINE_ADC_OVERSAMPLE; mau++)
        {
            tong += s_bo_dem_adc_dma[mau][mat];
        }
        trung_binh = (uint16_t)(tong / LINE_ADC_OVERSAMPLE);

        if (co_loc_ema != 0U)
        {
            if (s_da_khoi_tao_loc == 0U)
            {
                s_adc_da_loc[mat] = (float)trung_binh;
            }
            else
            {
                s_adc_da_loc[mat] = (HE_SO_LOC_ADC_THO * (float)trung_binh)
                                  + ((1.0f - HE_SO_LOC_ADC_THO) * s_adc_da_loc[mat]);
            }
            g_line_sensor.raw[mat] = (uint16_t)(s_adc_da_loc[mat] + 0.5f);
        }
        else
        {
            g_line_sensor.raw[mat] = trung_binh;
        }

        if (g_line_sensor.raw[mat] < min_khung) min_khung = g_line_sensor.raw[mat];
        if (g_line_sensor.raw[mat] > max_khung) max_khung = g_line_sensor.raw[mat];
    }

    if (co_loc_ema != 0U) s_da_khoi_tao_loc = 1U;

    g_line_sensor.frame_min  = min_khung;
    g_line_sensor.frame_max  = max_khung;
    g_line_sensor.frame_span = 0U;
    if (max_khung >= min_khung)
    {
        g_line_sensor.frame_span = (uint16_t)(max_khung - min_khung);
    }

    if (g_line_sensor.frame_span > s_tuong_phan_cuc_dai)
    {
        s_tuong_phan_cuc_dai = g_line_sensor.frame_span;
    }
    g_line_sensor.update_count++;
}

/* Quy doi 1 mat ADC tu [nguong_trang .. nguong_den] ve do den [0.0 .. 1.0] */
static float CamBien_ChuanHoa1Mat(uint16_t gia_tri_adc, uint16_t nguong_trang, uint16_t nguong_den)
{
    float do_den;

    if (gia_tri_adc <= nguong_trang)    do_den = 0.0f;
    else if (gia_tri_adc >= nguong_den) do_den = 1.0f;
    else                                do_den = (float)(gia_tri_adc - nguong_trang) / (float)(nguong_den - nguong_trang);

#if (VACH_DEN_LA_ADC_CAO == 0U)
    do_den = 1.0f - do_den;
#endif
    return do_den;
}

/* Chuan hoa khung 8 mat, khu troi anh sang nen trang va cat nhieu san (< 20%) */
static uint32_t CamBien_ChuanHoa8Mat(float *dinh_den_lon_nhat)
{
    uint32_t mat;
    uint32_t so_mat_thay_den = 0U;
    float    muc_thap_nhat   = 1.0f;
    float    muc_cao_nhat    = 0.0f;
    float    dinh_lon_nhat   = 0.0f;
    uint16_t tuong_phan_yeu_cau = DO_TUONG_PHAN_TOI_THIEU;

    if (s_tuong_phan_cuc_dai >= 400U)
    {
        tuong_phan_yeu_cau = (uint16_t)(((uint32_t)s_tuong_phan_cuc_dai * 25U) / 100U);
    }
    if (tuong_phan_yeu_cau < DO_TUONG_PHAN_TOI_THIEU) tuong_phan_yeu_cau = DO_TUONG_PHAN_TOI_THIEU;
    if (tuong_phan_yeu_cau > 650U)                    tuong_phan_yeu_cau = 650U;

    /* Buoc 1: Chuan hoa tung mat & tu dong nang dinh den neu gap vach dam hon */
    for (mat = 0U; mat < LINE_SENSOR_COUNT; mat++)
    {
        uint16_t gia_tri_adc = g_line_sensor.raw[mat];
        float    do_den      = 0.0f;

        if (g_line_sensor.frame_span >= tuong_phan_yeu_cau && gia_tri_adc > g_line_sensor.max_cal[mat])
        {
            g_line_sensor.max_cal[mat] = gia_tri_adc;
        }

        if (g_line_sensor.max_cal[mat] >= (uint16_t)(g_line_sensor.min_cal[mat] + DO_TUONG_PHAN_TOI_THIEU))
        {
            do_den = CamBien_ChuanHoa1Mat(gia_tri_adc, g_line_sensor.min_cal[mat], g_line_sensor.max_cal[mat]);
        }
        else if (g_line_sensor.frame_span >= tuong_phan_yeu_cau)
        {
            do_den = CamBien_ChuanHoa1Mat(gia_tri_adc, g_line_sensor.frame_min, g_line_sensor.frame_max);
        }

        g_line_sensor.norm[mat] = do_den;
        if (do_den < muc_thap_nhat) muc_thap_nhat = do_den;
        if (do_den > muc_cao_nhat)  muc_cao_nhat  = do_den;
    }

    /* Buoc 2: Tru troi nen trang va cat nhieu duoi nguong san 20% */
    for (mat = 0U; mat < LINE_SENSOR_COUNT; mat++)
    {
        float do_den = g_line_sensor.norm[mat];

        if (muc_thap_nhat > 0.0f && muc_thap_nhat < 0.45f && (muc_cao_nhat - muc_thap_nhat) >= 0.35f)
        {
            do_den = (do_den - muc_thap_nhat) / (muc_cao_nhat - muc_thap_nhat);
        }

        if (do_den <= NGUONG_CAT_NHIEU_SAN)
        {
            do_den = 0.0f;
        }
        else
        {
            do_den = (do_den - NGUONG_CAT_NHIEU_SAN) / (1.0f - NGUONG_CAT_NHIEU_SAN);
        }

        g_line_sensor.norm[mat] = do_den;
        if (do_den > 0.0f)          so_mat_thay_den++;
        if (do_den > dinh_lon_nhat) dinh_lon_nhat = do_den;
    }

    *dinh_den_lon_nhat = dinh_lon_nhat;
    return so_mat_thay_den;
}

/* Tim cum mat den tot nhat (bac cau qua khe trang 1 mat, chon cum gan vi_tri_tham_chieu nhat) */
static uint8_t CamBien_TimCumVachDen(float vi_tri_tham_chieu, CumVachDen_t *cum_tot_nhat)
{
    uint32_t vi_tri_quet = 0U;
    float    diem_nho_nhat = 1.0e9f;
    uint8_t  tim_thay      = 0U;

    cum_tot_nhat->mat_trai      = 0U;
    cum_tot_nhat->mat_phai      = 0U;
    cum_tot_nhat->tong_tu_so    = 0.0f;
    cum_tot_nhat->tong_trong_so = 0.0f;

    while (vi_tri_quet < LINE_SENSOR_COUNT)
    {
        uint32_t trai, phai, k;
        float    tong_tu_so    = 0.0f;
        float    tong_trong_so = 0.0f;

        if (g_line_sensor.norm[vi_tri_quet] <= 0.0f)
        {
            vi_tri_quet++;
            continue;
        }

        /* Mo rong cum lien tiep (cho phep bac cau qua 1 khe ho) */
        trai = vi_tri_quet;
        phai = vi_tri_quet;
        while ((phai + 1U) < LINE_SENSOR_COUNT)
        {
            if (g_line_sensor.norm[phai + 1U] > 0.0f)
            {
                phai++;
            }
            else if ((phai + 2U) < LINE_SENSOR_COUNT && g_line_sensor.norm[phai + 2U] > 0.18f)
            {
                phai += 2U;
            }
            else
            {
                break;
            }
        }

        /* Tinh trong tam phi tuyen uu tien loi den dam */
        for (k = trai; k <= phai; k++)
        {
            float do_den = g_line_sensor.norm[k];
            if (do_den > 0.0f)
            {
                float trong_so = do_den * (0.50f + (0.50f * do_den));
                tong_tu_so    += trong_so * s_toa_do_8_mat[k];
                tong_trong_so += trong_so;
            }
        }

        if (tong_trong_so > 0.12f)
        {
            float tam_cum     = tong_tu_so / tong_trong_so;
            float diem_uu_tien = tong_trong_so;
            float diem_so;

            if (diem_uu_tien > 3.0f) diem_uu_tien = 3.0f;
            diem_so = fabsf(tam_cum - vi_tri_tham_chieu) - (0.25f * diem_uu_tien);

            if (diem_so < diem_nho_nhat)
            {
                diem_nho_nhat               = diem_so;
                cum_tot_nhat->mat_trai      = trai;
                cum_tot_nhat->mat_phai      = phai;
                cum_tot_nhat->tong_tu_so    = tong_tu_so;
                cum_tot_nhat->tong_trong_so = tong_trong_so;
                tim_thay                    = 1U;
            }
        }

        vi_tri_quet = phai + 1U;
    }

    return tim_thay;
}

/* Chon vi tri tham chieu de khong bi nhay sang cum vach phu khi vao cua */
static float CamBien_LayViTriThamChieu(uint8_t dang_khoa_trai, uint8_t dang_khoa_phai)
{
    if (dang_khoa_trai != 0U) return  3.5f;
    if (dang_khoa_phai != 0U) return -3.5f;
    if (g_line_sensor.line_detected != 0U) return g_line_sensor.position;
    return g_line_sensor.last_position;
}

/*
 * Phan loai loai goc cua theo thu tu uu tien:
 *   1. Goc vuong 90 do re Phai -> GOC_VUONG_90_PHAI (+2)
 *   2. Goc vuong 90 do re Trai -> GOC_VUONG_90_TRAI (-2)
 *   3. Cham mep ngoai Phai     -> CHAM_MEP_PHAI     (+1)
 *   4. Cham mep ngoai Trai     -> CHAM_MEP_TRAI     (-1)
 *   5. Bam line binh thuong    -> DUONG_THUONG      ( 0)
 */
static float CamBien_PhanLoaiGocCua(const CumVachDen_t *cum,
                                    float vi_tri_tho, float vi_tri_loc,
                                    uint8_t dang_khoa_trai, uint8_t dang_khoa_phai)
{
    /* Nhan dien nhanh 4 mau hinh goc cua chinh tren thanh cam bien 8 mat */
    uint8_t la_goc_90_phai    = (cum->mat_phai == 7U && cum->mat_trai <= 3U &&
                                 g_line_sensor.norm[7] > 0.50f && g_line_sensor.norm[0] < 0.12f &&
                                 dang_khoa_phai == 0U);
    uint8_t la_goc_90_trai    = (cum->mat_trai == 0U && cum->mat_phai >= 4U &&
                                 g_line_sensor.norm[0] > 0.50f && g_line_sensor.norm[7] < 0.12f &&
                                 dang_khoa_trai == 0U);
    uint8_t chi_cham_mep_phai = (cum->mat_phai == 7U && cum->mat_trai >= 6U && dang_khoa_phai == 0U);
    uint8_t chi_cham_mep_trai = (cum->mat_trai == 0U && cum->mat_phai <= 1U && dang_khoa_trai == 0U);

    /* Truong hop 1: Goc vuong chu L re Phai (cum den keo tu giua tran ra mep phai) */
    if (la_goc_90_phai)
    {
        g_line_sensor.corner_dir    = GOC_VUONG_90_PHAI;
        g_line_sensor.last_position = 3.5f;
        s_dem_khoa_huong            = SO_CHU_KY_KHOA_GOC_90;
        return (vi_tri_loc < 2.95f) ? 2.95f : vi_tri_loc;
    }

    /* Truong hop 2: Goc vuong chu L re Trai (cum den keo tu giua tran ra mep trai) */
    if (la_goc_90_trai)
    {
        g_line_sensor.corner_dir    = GOC_VUONG_90_TRAI;
        g_line_sensor.last_position = -3.5f;
        s_dem_khoa_huong            = SO_CHU_KY_KHOA_GOC_90;
        return (vi_tri_loc > -2.95f) ? -2.95f : vi_tri_loc;
    }

    /* Truong hop 3: Chi cham mep phai (cua cong / cua chu U -> van chay Fuzzy-PID) */
    if (chi_cham_mep_phai)
    {
        g_line_sensor.corner_dir    = CHAM_MEP_PHAI;
        g_line_sensor.last_position = 3.5f;
        if (s_dem_khoa_huong < SO_CHU_KY_KHOA_MEP) s_dem_khoa_huong = SO_CHU_KY_KHOA_MEP;
        return vi_tri_loc;
    }

    /* Truong hop 4: Chi cham mep trai (cua cong / cua chu U -> van chay Fuzzy-PID) */
    if (chi_cham_mep_trai)
    {
        g_line_sensor.corner_dir    = CHAM_MEP_TRAI;
        g_line_sensor.last_position = -3.5f;
        if (s_dem_khoa_huong < SO_CHU_KY_KHOA_MEP) s_dem_khoa_huong = SO_CHU_KY_KHOA_MEP;
        return vi_tri_loc;
    }

    /* Truong hop 5: Bam line binh thuong */
    g_line_sensor.corner_dir = DUONG_THUONG;

    if (s_dem_khoa_huong > 0U)
    {
        s_dem_khoa_huong--;
        if (dang_khoa_phai != 0U && cum->mat_phai == 7U && g_line_sensor.norm[7] > 0.35f)
        {
            g_line_sensor.corner_dir = CHAM_MEP_TRAI;
            return -2.60f;
        }
        if (dang_khoa_trai != 0U && cum->mat_trai == 0U && g_line_sensor.norm[0] > 0.35f)
        {
            g_line_sensor.corner_dir = CHAM_MEP_PHAI;
            return 2.60f;
        }
        return vi_tri_loc;
    }

    /* Ghi nho huong gan mep de phong truong hop mat line ngay chu ky sau */
    if ((cum->mat_trai == 0U && cum->mat_phai <= 2U) ||
        ((g_line_sensor.norm[0] > 0.45f || g_line_sensor.norm[1] > 0.55f) && g_line_sensor.norm[7] < 0.15f))
    {
        g_line_sensor.last_position = -3.5f;
        s_dem_khoa_huong            = SO_CHU_KY_KHOA_GAN_MEP;
    }
    else if ((cum->mat_phai == 7U && cum->mat_trai >= 5U) ||
             ((g_line_sensor.norm[7] > 0.45f || g_line_sensor.norm[6] > 0.55f) && g_line_sensor.norm[0] < 0.15f))
    {
        g_line_sensor.last_position = 3.5f;
        s_dem_khoa_huong            = SO_CHU_KY_KHOA_GAN_MEP;
    }
    else if (fabsf(vi_tri_tho) > 0.20f)
    {
        g_line_sensor.last_position = vi_tri_tho;
    }

    return vi_tri_loc;
}

/* Ham chinh doc va xu ly cam bien 8 mat -> cap nhat position, line_detected, corner_dir */
void do_line(void)
{
    float        dinh_den = 0.0f;
    uint32_t     so_mat_thay_den;
    uint8_t      dang_khoa_trai = 0U;
    uint8_t      dang_khoa_phai = 0U;
    float        vi_tri_tham_chieu;
    CumVachDen_t cum_tot_nhat;

    /* 1. Doc 8 kenh ADC DMA + loc EMA */
    CamBien_DocGiaTriTho(1U);

    /* 2. Chan nhanh nen trang hoan toan */
    if (VACH_DEN_LA_ADC_CAO != 0U &&
        g_line_sensor.frame_max  < NGUONG_ADC_NEN_TRANG &&
        g_line_sensor.frame_span < NGUONG_TUONG_PHAN_NEN_TRANG)
    {
        CamBien_BaoMatLine(1U);
        return;
    }

    /* 3. Chuan hoa [0..1] va loai bo trang het hoac den tran ca 2 mep */
    so_mat_thay_den = CamBien_ChuanHoa8Mat(&dinh_den);
    if (so_mat_thay_den == 0U ||
        (so_mat_thay_den >= 7U && g_line_sensor.norm[0] > 0.60f && g_line_sensor.norm[7] > 0.60f))
    {
        CamBien_BaoMatLine(0U);
        return;
    }

    /* 4. Tim cum vach den tot nhat */
    if (s_dem_khoa_huong > 0U && g_line_sensor.last_position >=  2.5f) dang_khoa_trai = 1U;
    if (s_dem_khoa_huong > 0U && g_line_sensor.last_position <= -2.5f) dang_khoa_phai = 1U;
    vi_tri_tham_chieu = CamBien_LayViTriThamChieu(dang_khoa_trai, dang_khoa_phai);

    if (dinh_den > 0.0f && CamBien_TimCumVachDen(vi_tri_tham_chieu, &cum_tot_nhat) != 0U)
    {
        float vi_tri_tho = cum_tot_nhat.tong_tu_so / cum_tot_nhat.tong_trong_so;
        float vi_tri_loc = vi_tri_tho;

        if (g_line_sensor.line_detected != 0U)
        {
            vi_tri_loc = (HE_SO_LOC_VI_TRI * vi_tri_tho)
                       + ((1.0f - HE_SO_LOC_VI_TRI) * g_line_sensor.position);
        }

        /* 5. Phan loai goc cua 90 do & luu ket qua */
        g_line_sensor.position      = CamBien_PhanLoaiGocCua(&cum_tot_nhat, vi_tri_tho, vi_tri_loc,
                                                             dang_khoa_trai, dang_khoa_phai);
        g_line_sensor.line_detected = 1U;
        return;
    }

    CamBien_BaoMatLine(0U);
}

/* ============================================================================
 * 4. DIEU KHIEN DONG CO L298N & LAM MUOT GIA TOC PWM 2 CHIEU
 * ============================================================================ */

/* Xuat chieu quay (IN1..IN4) va xung PWM (TIM4) cho 1 kenh dong co */
static void DongCo_DieuKhienKenh(uint16_t chan_tien, uint16_t chan_lui, uint32_t kenh_timer,
                                 int16_t toc_do_pwm, uint8_t co_dao_chieu)
{
    int16_t pwm_thuc = toc_do_pwm;
    if (co_dao_chieu != 0U) pwm_thuc = (int16_t)(-toc_do_pwm);

    if (toc_do_pwm == 0)
    {
        /* Tha troi tu do (coast) */
        HAL_GPIO_WritePin(MOTOR_IN_GPIO_Port, chan_tien | chan_lui, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim4, kenh_timer, 0U);
    }
    else if (pwm_thuc > 0)
    {
        HAL_GPIO_WritePin(MOTOR_IN_GPIO_Port, chan_tien, GPIO_PIN_SET);
        HAL_GPIO_WritePin(MOTOR_IN_GPIO_Port, chan_lui, GPIO_PIN_RESET);
        __HAL_TIM_SET_COMPARE(&htim4, kenh_timer, (uint32_t)pwm_thuc);
    }
    else
    {
        HAL_GPIO_WritePin(MOTOR_IN_GPIO_Port, chan_tien, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(MOTOR_IN_GPIO_Port, chan_lui, GPIO_PIN_SET);
        __HAL_TIM_SET_COMPARE(&htim4, kenh_timer, (uint32_t)(-pwm_thuc));
    }
}

void dongco_trai(int16_t toc_do_pwm)
{
    if (toc_do_pwm >  PWM_TOI_DA) toc_do_pwm =  PWM_TOI_DA;
    if (toc_do_pwm < -PWM_TOI_DA) toc_do_pwm = -PWM_TOI_DA;
    g_pwm_trai = toc_do_pwm;
    DongCo_DieuKhienKenh(MOTOR_IN1_Pin, MOTOR_IN2_Pin, TIM_CHANNEL_2, toc_do_pwm, DAO_CHIEU_BANH_TRAI);
}

void dongco_phai(int16_t toc_do_pwm)
{
    if (toc_do_pwm >  PWM_TOI_DA) toc_do_pwm =  PWM_TOI_DA;
    if (toc_do_pwm < -PWM_TOI_DA) toc_do_pwm = -PWM_TOI_DA;
    g_pwm_phai = toc_do_pwm;
    DongCo_DieuKhienKenh(MOTOR_IN3_Pin, MOTOR_IN4_Pin, TIM_CHANNEL_1, toc_do_pwm, DAO_CHIEU_BANH_PHAI);
}

void dongco_stop(void)
{
    s_da_bat_lam_muot = 0U;
    s_pwm_muot_trai   = 0;
    s_pwm_muot_phai   = 0;
    dongco_trai(0);
    dongco_phai(0);
}

/* Quy doi % toc do sang xung PWM [0..999] co nhan he so toc do va bu vung chet 12% */
static int16_t DongCo_PhanTramSangPwm(float phan_tram_toc_do)
{
    float   toc_do_sau_ty_le, toc_do_bu_vung_chet;
    int32_t xung_pwm;

    if (fabsf(phan_tram_toc_do) <= 0.5f) return 0;

    toc_do_sau_ty_le    = GioiHanSoThuc(phan_tram_toc_do * s_cau_hinh_lai.ty_le_toc_do, -100.0f, 100.0f);
    toc_do_bu_vung_chet = BU_VUNG_CHET_PWM_PHAN_TRAM
                        + ((100.0f - BU_VUNG_CHET_PWM_PHAN_TRAM) * fabsf(toc_do_sau_ty_le) * 0.01f);
    toc_do_bu_vung_chet = GioiHanSoThuc(toc_do_bu_vung_chet, 0.0f, 100.0f);

    if (toc_do_sau_ty_le < 0.0f) toc_do_bu_vung_chet = -toc_do_bu_vung_chet;

    if (toc_do_bu_vung_chet >= 0.0f) xung_pwm = (int32_t)((toc_do_bu_vung_chet * (float)PWM_TOI_DA) * 0.01f + 0.5f);
    else                             xung_pwm = (int32_t)((toc_do_bu_vung_chet * (float)PWM_TOI_DA) * 0.01f - 0.5f);

    if (xung_pwm >  PWM_TOI_DA) xung_pwm =  PWM_TOI_DA;
    if (xung_pwm < -PWM_TOI_DA) xung_pwm = -PWM_TOI_DA;
    return (int16_t)xung_pwm;
}

/* Gioi han buoc tang/giam PWM moi chu ky 5 ms */
static int16_t DongCo_GioiHanBuocPwm(int16_t pwm_hien_tai, int16_t pwm_muc_tieu,
                                     int16_t buoc_tang_max, int16_t buoc_giam_max)
{
    int32_t chenh_lech = (int32_t)pwm_muc_tieu - (int32_t)pwm_hien_tai;
    if (chenh_lech >  buoc_tang_max) return (int16_t)(pwm_hien_tai + buoc_tang_max);
    if (chenh_lech < -buoc_giam_max) return (int16_t)(pwm_hien_tai - buoc_giam_max);
    return pwm_muc_tieu;
}

/* Kiem tra xe co dang tra lai nhanh sau khi cua rat gat (> 220 PWM) hay khong */
static uint8_t DongCo_DangNhaLaiThoatCua(int16_t trai_hien_tai, int16_t phai_hien_tai,
                                         int16_t trai_muc_tieu, int16_t phai_muc_tieu)
{
    int32_t chenh_hien_tai  = (int32_t)trai_hien_tai - (int32_t)phai_hien_tai;
    int32_t chenh_muc_tieu  = (int32_t)trai_muc_tieu - (int32_t)phai_muc_tieu;
    int32_t do_lon_hien_tai = (chenh_hien_tai >= 0) ? chenh_hien_tai : -chenh_hien_tai;
    int32_t do_lon_muc_tieu = (chenh_muc_tieu >= 0) ? chenh_muc_tieu : -chenh_muc_tieu;

    if (do_lon_hien_tai <= NGUONG_CHENH_PWM_CUA_GAT)                 return 0U;
    if (do_lon_muc_tieu < (do_lon_hien_tai - NGUONG_GIAM_CHENH_PWM)) return 1U;
    if ((chenh_hien_tai > 0 && chenh_muc_tieu < 0) ||
        (chenh_hien_tai < 0 && chenh_muc_tieu > 0))                  return 1U;
    return 0U;
}

/* Xuat PWM 2 banh qua bo lam muot gia toc 2 chieu */
static void DongCo_ChayMuot(int16_t pwm_trai_muc_tieu, int16_t pwm_phai_muc_tieu, uint8_t che_do_cua_gat)
{
    if (s_da_bat_lam_muot == 0U)
    {
        s_pwm_muot_trai   = pwm_trai_muc_tieu;
        s_pwm_muot_phai   = pwm_phai_muc_tieu;
        s_da_bat_lam_muot = 1U;
    }
    else
    {
        uint8_t dang_nha_lai  = DongCo_DangNhaLaiThoatCua(s_pwm_muot_trai, s_pwm_muot_phai,
                                                          pwm_trai_muc_tieu, pwm_phai_muc_tieu);
        int16_t buoc_tang_max = BUOC_TANG_PWM_THUONG;
        int16_t buoc_giam_max = BUOC_GIAM_PWM_THUONG;

        if (che_do_cua_gat != 0U || dang_nha_lai != 0U)
        {
            buoc_tang_max = BUOC_TANG_PWM_CUA_GAT;
            buoc_giam_max = BUOC_GIAM_PWM_CUA_GAT;
        }

        s_pwm_muot_trai = DongCo_GioiHanBuocPwm(s_pwm_muot_trai, pwm_trai_muc_tieu, buoc_tang_max, buoc_giam_max);
        s_pwm_muot_phai = DongCo_GioiHanBuocPwm(s_pwm_muot_phai, pwm_phai_muc_tieu, buoc_tang_max, buoc_giam_max);
    }

    dongco_trai(s_pwm_muot_trai);
    dongco_phai(s_pwm_muot_phai);
}

/* Quay xe theo huong cua / tim vach: banh ngoai = pwm_banh_ngoai, banh trong = pwm_banh_trong */
static void DongCo_QuayTheoHuong(float huong_quay, int16_t pwm_banh_ngoai, int16_t pwm_banh_trong)
{
    float chieu_quay;
    if (huong_quay >= 0.0f) chieu_quay =  DAU_CHIEU_LAI;
    else                    chieu_quay = -DAU_CHIEU_LAI;

    if (chieu_quay >= 0.0f) DongCo_ChayMuot(pwm_banh_ngoai, pwm_banh_trong, 1U);
    else                    DongCo_ChayMuot(pwm_banh_trong, pwm_banh_ngoai, 1U);
}

/* ============================================================================
 * 5. MAY TRANG THAI DIEU KHIEN 200 HZ (RO RANG TUNG TRANG THAI)
 * ============================================================================ */

/* Tinh toc do nen hieu dung: vao cua giam nhanh (0.22), thoat cua tang em (0.06) */
static float DieuKhien_TinhTocDoTheoDoCong(float vbase_mo, float do_lech_tuyet_doi)
{
    float he_so_bam = 0.06f;
    float toc_do_nen;

    if (do_lech_tuyet_doi > s_muc_do_vao_cua)
    {
        he_so_bam = 0.22f;
    }

    s_muc_do_vao_cua = s_muc_do_vao_cua + (he_so_bam * (do_lech_tuyet_doi - s_muc_do_vao_cua));
    toc_do_nen       = vbase_mo - (HE_SO_GIAM_TOC_THEO_CUA * s_muc_do_vao_cua);
    return GioiHanSoThuc(toc_do_nen, TOC_DO_NEN_TOI_THIEU, vbase_mo);
}

/* Tron toc do nen va lenh lai thanh PWM 2 banh (vi sai bat doi xung) */
static void DieuKhien_LaiViSaiHaiBanh(float toc_do_nen, float lenh_lai, float do_lech_tuyet_doi)
{
    float   san_banh_trong;
    float   toc_do_trai, toc_do_phai;
    uint8_t la_cua_gat = 0U;

    /* San toc do banh trong thay doi muot theo do lech */
    if (g_line_sensor.corner_dir != DUONG_THUONG || do_lech_tuyet_doi >= 1.40f)
    {
        san_banh_trong = s_cau_hinh_lai.san_banh_trong_cua;
    }
    else if (do_lech_tuyet_doi <= 0.25f)
    {
        san_banh_trong = s_cau_hinh_lai.san_banh_trong_thang;
    }
    else
    {
        float ty_le    = (do_lech_tuyet_doi - 0.25f) / 1.15f;
        san_banh_trong = s_cau_hinh_lai.san_banh_trong_thang
                       - ((s_cau_hinh_lai.san_banh_trong_thang - s_cau_hinh_lai.san_banh_trong_cua) * ty_le);
    }

    /* Vi sai bat doi xung: giam banh trong (1.25x) nhieu hon tang banh ngoai (0.85x) */
    if (lenh_lai >= 0.0f)
    {
        toc_do_trai = toc_do_nen - (1.25f * lenh_lai);
        toc_do_phai = toc_do_nen + (0.85f * lenh_lai);
    }
    else
    {
        toc_do_trai = toc_do_nen - (0.85f * lenh_lai);
        toc_do_phai = toc_do_nen + (1.25f * lenh_lai);
    }

    /* Bu 72% phan thieu cua banh trong sang banh ngoai */
    if (toc_do_trai < san_banh_trong)
    {
        toc_do_phai = GioiHanSoThuc(toc_do_phai + (0.72f * (san_banh_trong - toc_do_trai)),
                                    san_banh_trong, s_cau_hinh_lai.tran_banh_ngoai);
        toc_do_trai = san_banh_trong;
    }
    if (toc_do_phai < san_banh_trong)
    {
        toc_do_trai = GioiHanSoThuc(toc_do_trai + (0.72f * (san_banh_trong - toc_do_phai)),
                                    san_banh_trong, s_cau_hinh_lai.tran_banh_ngoai);
        toc_do_phai = san_banh_trong;
    }

    toc_do_trai = GioiHanSoThuc(toc_do_trai, san_banh_trong, s_cau_hinh_lai.tran_banh_ngoai);
    toc_do_phai = GioiHanSoThuc(toc_do_phai, san_banh_trong, s_cau_hinh_lai.tran_banh_ngoai);

    if (do_lech_tuyet_doi >= 2.10f) la_cua_gat = 1U;
    DongCo_ChayMuot(DongCo_PhanTramSangPwm(toc_do_trai), DongCo_PhanTramSangPwm(toc_do_phai), la_cua_gat);
}

/* Cap nhat Fuzzy-PID va tinh toc do nen khi dang thay vach (dung cho BAM_LINE & CUA_GOC_90) */
static void DieuKhien_CapNhatFuzzyPID(float *lenh_lai_ra, float *toc_do_nen_ra)
{
    float vi_tri_vach       = g_line_sensor.position;
    float do_lech_tuyet_doi = fabsf(vi_tri_vach);
    float ngo_ra_pid;

    /* Reset PID thong minh sau khi mat line (mat ngan < 30 ms thi giu lai phanh Kd) */
    if (s_so_chu_ky_mat_line >= SO_CHU_KY_RESET_PID)
    {
        FuzzyPID_Reset(&g_fuzzy_pid);
    }
    else if (s_so_chu_ky_mat_line >= SO_CHU_KY_GIU_HUONG)
    {
        g_fuzzy_pid.integral = 0.0f;
    }
    s_so_chu_ky_mat_line = 0U;

    ngo_ra_pid     = FuzzyPID_Update(&g_fuzzy_pid, 0.0f, vi_tri_vach, CHU_KY_DIEU_KHIEN_GIAY);
    *lenh_lai_ra   = ngo_ra_pid * DAU_CHIEU_LAI * s_cau_hinh_lai.he_so_lai;
    *toc_do_nen_ra = DieuKhien_TinhTocDoTheoDoCong(g_fuzzy_pid.v_base_eff, do_lech_tuyet_doi);
}

/* Quyet dinh trang thai hien tai cua xe tu ket qua cam bien */
static TrangThaiXe_t TrangThai_XacDinhTiepTheo(void)
{
    /* 1. Cam bien loi / rut day */
    if (g_line_sensor.frame_max < NGUONG_ADC_LOI_CAM_BIEN)
    {
        return TRANG_THAI_LOI_CAM_BIEN;
    }

    /* 2. Dang thay line */
    if (g_line_sensor.line_detected != 0U)
    {
        if (g_line_sensor.corner_dir == GOC_VUONG_90_PHAI ||
            g_line_sensor.corner_dir == GOC_VUONG_90_TRAI)
        {
            return TRANG_THAI_CUA_GOC_90;
        }
        return TRANG_THAI_BAM_LINE;
    }

    /* 3. Mat line: chuyen dan qua 4 bac an toan theo thoi gian mat vach */
    s_so_chu_ky_mat_line++;
    if (s_so_chu_ky_mat_line < SO_CHU_KY_GIU_HUONG)    return TRANG_THAI_MAT_LINE_GIU_HUONG;
    if (s_so_chu_ky_mat_line < SO_CHU_KY_TIM_VACH_1)   return TRANG_THAI_MAT_LINE_TIM_VACH_1;
    if (s_so_chu_ky_mat_line < SO_CHU_KY_DUNG_AN_TOAN) return TRANG_THAI_MAT_LINE_TIM_VACH_2;
    return TRANG_THAI_DUNG_XE;
}

/* --- Cac ham xu ly rieng cho tung trang thai (ngan gon, de hieu) --- */

/* Trang thai 1: Cam bien loi -> dung xe an toan */
static void TrangThai_XuLyLoiCamBien(uint32_t thoi_gian_ms)
{
    s_so_chu_ky_mat_line = 0U;
    s_muc_do_vao_cua     = 0.0f;
    dongco_stop();
    ESP32_UART_SendTelemetry(0.0f, 0.0f, 0.0f, 0.0f, thoi_gian_ms);
}

/* Trang thai 2: Bam line binh thuong -> chay Fuzzy-PID + vi sai muot */
static void TrangThai_XuLyBamLine(uint32_t thoi_gian_ms)
{
    float lenh_lai   = 0.0f;
    float toc_do_nen = 0.0f;

    DieuKhien_CapNhatFuzzyPID(&lenh_lai, &toc_do_nen);
    DieuKhien_LaiViSaiHaiBanh(toc_do_nen, lenh_lai, fabsf(g_line_sensor.position));
    ESP32_UART_SendTelemetry(g_fuzzy_pid.prev_error, g_fuzzy_pid.de_filtered,
                             g_fuzzy_pid.last_output, toc_do_nen, thoi_gian_ms);
}

/* Trang thai 3: Bat goc vuong 90 do chu L -> cua luc cao (+410 / 0) */
static void TrangThai_XuLyCuaGoc90(uint32_t thoi_gian_ms)
{
    float lenh_lai   = 0.0f;
    float toc_do_nen = 0.0f;

    DieuKhien_CapNhatFuzzyPID(&lenh_lai, &toc_do_nen);
    DongCo_QuayTheoHuong((float)g_line_sensor.corner_dir, PWM_NGOAI_CUA_90, PWM_TRONG_CUA_90);
    ESP32_UART_SendTelemetry(g_fuzzy_pid.prev_error, g_fuzzy_pid.de_filtered,
                             g_fuzzy_pid.last_output, toc_do_nen, thoi_gian_ms);
}

/* Trang thai 4: Mat line < 10 ms -> giu goc lai cu theo last_position */
static void TrangThai_XuLyMatLineGiuHuong(uint32_t thoi_gian_ms)
{
    float goc_giu_tho = -HE_SO_KP_GIU_HUONG * g_line_sensor.last_position * DAU_CHIEU_LAI;
    float goc_giu     = GioiHanSoThuc(goc_giu_tho, -FUZZY_PID_OUT_MAX, FUZZY_PID_OUT_MAX) * s_cau_hinh_lai.he_so_lai;
    float toc_do_trai = GioiHanSoThuc(TOC_DO_GIU_HUONG_PHAN_TRAM - (0.65f * goc_giu),
                                      s_cau_hinh_lai.san_banh_trong_cua, s_cau_hinh_lai.tran_banh_ngoai);
    float toc_do_phai = GioiHanSoThuc(TOC_DO_GIU_HUONG_PHAN_TRAM + (0.65f * goc_giu),
                                      s_cau_hinh_lai.san_banh_trong_cua, s_cau_hinh_lai.tran_banh_ngoai);
    float gui_u       = GioiHanSoThuc(goc_giu * DAU_CHIEU_LAI, -FUZZY_PID_OUT_MAX, FUZZY_PID_OUT_MAX);

    DongCo_ChayMuot(DongCo_PhanTramSangPwm(toc_do_trai), DongCo_PhanTramSangPwm(toc_do_phai), 1U);
    ESP32_UART_SendTelemetry(-g_line_sensor.position, 0.0f, gui_u, TOC_DO_GIU_HUONG_PHAN_TRAM, thoi_gian_ms);
}

/* Trang thai 5 & 6: Quay tim vach (Pha 1: +415/0 | Pha 2: +445/-290) */
static void TrangThai_XuLyMatLineTimVach(uint32_t thoi_gian_ms, int16_t pwm_banh_ngoai, int16_t pwm_banh_trong)
{
    float gui_u = FUZZY_PID_OUT_MAX;
    if (g_line_sensor.last_position >= 0.0f) gui_u = -FUZZY_PID_OUT_MAX;

    DongCo_QuayTheoHuong(g_line_sensor.last_position, pwm_banh_ngoai, pwm_banh_trong);
    ESP32_UART_SendTelemetry(-g_line_sensor.position, 0.0f, gui_u, TOC_DO_GIU_HUONG_PHAN_TRAM, thoi_gian_ms);
}

/* Trang thai 7: Mat line >= 1.6 s (het sa hinh) -> dung han */
static void TrangThai_XuLyDungXe(uint32_t thoi_gian_ms)
{
    s_muc_do_vao_cua = 0.0f;
    dongco_stop();
    ESP32_UART_SendTelemetry(-g_line_sensor.position, 0.0f, 0.0f, 0.0f, thoi_gian_ms);
}

/* Cap nhat LED bao trang thai PC13 (Active-Low: RESET = sang, SET = tat) */
static void Led_CapNhatTrangThai(uint32_t thoi_gian_ms)
{
    int8_t lenh_led = ESP32_UART_GetLedOverride();

    if (lenh_led == 1)
    {
        HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_RESET);
        return;
    }
    if (lenh_led == 0)
    {
        HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_SET);
        return;
    }

    if (g_trang_thai_xe == TRANG_THAI_LOI_CAM_BIEN)
    {
        uint32_t pha = thoi_gian_ms % 800U;
        if (pha < 80U || (pha >= 180U && pha < 260U))
            HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_RESET);
        else
            HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_SET);
    }
    else if (g_line_sensor.line_detected != 0U)
    {
        HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_RESET);
    }
    else if ((thoi_gian_ms - s_moc_nhay_led_ms) >= 100U)
    {
        s_moc_nhay_led_ms = thoi_gian_ms;
        HAL_GPIO_TogglePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin);
    }
}

/*
 * Vong lap dieu khien chinh (goi trong while(1), tu can dung 200 Hz = 5 ms):
 *   1. Doc cam bien 8 mat (do_line).
 *   2. Chon trang thai xe (TrangThai_XacDinhTiepTheo).
 *   3. Thuc thi dung ham cua trang thai do (switch g_trang_thai_xe).
 *   4. Cap nhat LED bao trang thai.
 */
void xu_ly_line(void)
{
    uint32_t thoi_gian_ms = HAL_GetTick();

    if ((thoi_gian_ms - s_moc_dieu_khien_ms) >= CHU_KY_DIEU_KHIEN_MS)
    {
        if ((thoi_gian_ms - s_moc_dieu_khien_ms) >= (CHU_KY_DIEU_KHIEN_MS * 4U))
        {
            s_moc_dieu_khien_ms = thoi_gian_ms;
        }
        else
        {
            s_moc_dieu_khien_ms += CHU_KY_DIEU_KHIEN_MS;
        }

        /* 1. Doc cam bien -> 2. Xac dinh trang thai */
        do_line();
        g_trang_thai_xe = TrangThai_XacDinhTiepTheo();

        /* 3. Thuc thi hanh dong tuong ung voi tung trang thai */
        switch (g_trang_thai_xe)
        {
            case TRANG_THAI_LOI_CAM_BIEN:
                TrangThai_XuLyLoiCamBien(thoi_gian_ms);
                break;

            case TRANG_THAI_BAM_LINE:
                TrangThai_XuLyBamLine(thoi_gian_ms);
                break;

            case TRANG_THAI_CUA_GOC_90:
                TrangThai_XuLyCuaGoc90(thoi_gian_ms);
                break;

            case TRANG_THAI_MAT_LINE_GIU_HUONG:
                TrangThai_XuLyMatLineGiuHuong(thoi_gian_ms);
                break;

            case TRANG_THAI_MAT_LINE_TIM_VACH_1:
                TrangThai_XuLyMatLineTimVach(thoi_gian_ms, PWM_NGOAI_TIM_VACH_1, PWM_TRONG_TIM_VACH_1);
                break;

            case TRANG_THAI_MAT_LINE_TIM_VACH_2:
                TrangThai_XuLyMatLineTimVach(thoi_gian_ms, PWM_NGOAI_TIM_VACH_2, PWM_TRONG_TIM_VACH_2);
                break;

            case TRANG_THAI_DUNG_XE:
            default:
                TrangThai_XuLyDungXe(thoi_gian_ms);
                break;
        }
    }

    Led_CapNhatTrangThai(thoi_gian_ms);
}

/* ============================================================================
 * 6. KHOI TAO PHAN CUNG STM32 HAL & HAM MAIN
 * ============================================================================ */

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef       osc  = {0};
    RCC_ClkInitTypeDef       clk  = {0};
    RCC_PeriphCLKInitTypeDef pclk = {0};

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState       = RCC_HSE_ON;
    osc.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    osc.HSIState       = RCC_HSI_ON;
    osc.PLL.PLLState   = RCC_PLL_ON;
    osc.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLMUL     = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) Error_Handler();

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV2;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_2) != HAL_OK) Error_Handler();

    pclk.PeriphClockSelection = RCC_PERIPHCLK_ADC;
    pclk.AdcClockSelection    = RCC_ADCPCLK2_DIV6; /* ADCCLK = 72 / 6 = 12 MHz */
    if (HAL_RCCEx_PeriphCLKConfig(&pclk) != HAL_OK) Error_Handler();
}

static void PhanCung_KhoiTaoGPIO(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    HAL_GPIO_WritePin(MOTOR_IN_GPIO_Port,
                      MOTOR_IN1_Pin | MOTOR_IN2_Pin | MOTOR_IN3_Pin | MOTOR_IN4_Pin,
                      GPIO_PIN_RESET);
    gpio.Pin   = MOTOR_IN1_Pin | MOTOR_IN2_Pin | MOTOR_IN3_Pin | MOTOR_IN4_Pin;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(MOTOR_IN_GPIO_Port, &gpio);

    HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_SET);
    gpio.Pin = LED_STATUS_Pin;
    HAL_GPIO_Init(LED_STATUS_GPIO_Port, &gpio);
}

static void PhanCung_KhoiTaoDMA(void)
{
    __HAL_RCC_DMA1_CLK_ENABLE();
    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 0U, 0U);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
}

static void PhanCung_KhoiTaoTimerPWM(void)
{
    TIM_ClockConfigTypeDef  clk_src = {0};
    TIM_MasterConfigTypeDef master  = {0};
    TIM_OC_InitTypeDef      oc      = {0};

    htim4.Instance               = TIM4;
    htim4.Init.Prescaler         = 35U;     /* 72 MHz / 36 = 2 MHz -> PWM 2 kHz */
    htim4.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim4.Init.Period            = PWM_TOI_DA;
    htim4.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_Base_Init(&htim4) != HAL_OK) Error_Handler();

    clk_src.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim4, &clk_src) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_Init(&htim4) != HAL_OK) Error_Handler();

    master.MasterOutputTrigger = TIM_TRGO_RESET;
    master.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &master) != HAL_OK) Error_Handler();

    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = 0U;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    if (HAL_TIM_PWM_ConfigChannel(&htim4, &oc, TIM_CHANNEL_1) != HAL_OK) Error_Handler();
    if (HAL_TIM_PWM_ConfigChannel(&htim4, &oc, TIM_CHANNEL_2) != HAL_OK) Error_Handler();

    HAL_TIM_MspPostInit(&htim4);
}

static void PhanCung_KhoiTaoADC8Mat(void)
{
    static const uint32_t s_kenh_adc[LINE_SENSOR_COUNT] = {
        ADC_CHANNEL_0, ADC_CHANNEL_1, ADC_CHANNEL_2, ADC_CHANNEL_3,
        ADC_CHANNEL_4, ADC_CHANNEL_5, ADC_CHANNEL_6, ADC_CHANNEL_7
    };
    static const uint32_t s_thu_tu_quet[LINE_SENSOR_COUNT] = {
        ADC_REGULAR_RANK_1, ADC_REGULAR_RANK_2, ADC_REGULAR_RANK_3, ADC_REGULAR_RANK_4,
        ADC_REGULAR_RANK_5, ADC_REGULAR_RANK_6, ADC_REGULAR_RANK_7, ADC_REGULAR_RANK_8
    };
    ADC_ChannelConfTypeDef cfg = {0};
    uint32_t i;

    hadc1.Instance                   = ADC1;
    hadc1.Init.ScanConvMode          = ADC_SCAN_ENABLE;
    hadc1.Init.ContinuousConvMode    = ENABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion       = LINE_SENSOR_COUNT;
    if (HAL_ADC_Init(&hadc1) != HAL_OK) Error_Handler();

    cfg.SamplingTime = ADC_SAMPLETIME_239CYCLES_5;
    for (i = 0U; i < LINE_SENSOR_COUNT; i++)
    {
        cfg.Channel = s_kenh_adc[i];
        cfg.Rank    = s_thu_tu_quet[i];
        if (HAL_ADC_ConfigChannel(&hadc1, &cfg) != HAL_OK) Error_Handler();
    }
}

static void CamBien_OnDinhKhiKhoiDong(uint32_t thoi_gian_cho_ms)
{
    uint32_t bat_dau = HAL_GetTick();
    uint32_t i;

    HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_RESET);
    while ((HAL_GetTick() - bat_dau) < thoi_gian_cho_ms)
    {
        CamBien_DocGiaTriTho(0U);
        if (g_line_sensor.frame_span >= DO_TUONG_PHAN_TOI_THIEU)
        {
            for (i = 0U; i < LINE_SENSOR_COUNT; i++)
            {
                if (g_line_sensor.raw[i] > g_line_sensor.max_cal[i])
                {
                    g_line_sensor.max_cal[i] = g_line_sensor.raw[i];
                }
            }
        }
        HAL_Delay(5U);
    }

    for (i = 0U; i < 3U; i++)
    {
        HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_RESET);
        HAL_Delay(100U);
        HAL_GPIO_WritePin(LED_STATUS_GPIO_Port, LED_STATUS_Pin, GPIO_PIN_SET);
        HAL_Delay(100U);
    }
}

int main(void)
{
    /* 1. Khoi tao he thong & ngoai vi */
    HAL_Init();
    SystemClock_Config();
    PhanCung_KhoiTaoGPIO();
    PhanCung_KhoiTaoDMA();
    PhanCung_KhoiTaoTimerPWM();
    PhanCung_KhoiTaoADC8Mat();
    ESP32_UART_Init();

    /* 2. Khoi dong PWM + ADC DMA & cho on dinh cam bien */
    CamBien_KhoiTao();
    dongco_stop();
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2);
    HAL_ADCEx_Calibration_Start(&hadc1);
    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)&s_bo_dem_adc_dma[0][0], LINE_ADC_OVERSAMPLE * LINE_SENSOR_COUNT);
    HAL_Delay(10U);
    CamBien_OnDinhKhiKhoiDong(THOI_GIAN_ON_DINH_ADC_MS);

    /* 3. Khoi tao tham so lai, Fuzzy-PID va chay may trang thai 200 Hz */
    DieuKhien_KhoiTaoCauHinhLai();
    FuzzyPID_Init(&g_fuzzy_pid, FUZZY_E_MAX, FUZZY_DE_MAX,
                  -FUZZY_PID_OUT_MAX, FUZZY_PID_OUT_MAX, FUZZY_PID_INT_MAX);

    s_moc_dieu_khien_ms = HAL_GetTick();
    s_moc_nhay_led_ms   = s_moc_dieu_khien_ms;

    while (1)
    {
        xu_ly_line();
    }
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {}
}
