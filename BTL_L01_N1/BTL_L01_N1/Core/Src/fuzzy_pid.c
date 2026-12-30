/**
  * @file    fuzzy_pid.c
  * @brief   Bo dieu khien PID mo lai (Sugeno + Mamdani 5x5) cho xe do line 8 mat Analog.
  *
  * Luong xu ly moi chu ky 5 ms (khop 1-1 voi so do khoi ly thuyet):
  *   Buoc 1: FuzzyPID_TinhDaoHam      -> Tinh sai so e va dao ham loc muot de/dt.
  *   Buoc 2: FuzzyPID_MoHoa           -> Chuan hoa [-1, +1] va mo hoa bang 5 tap tam giac (NB..PB).
  *   Buoc 3: FuzzyPID_SuyDienVaGiaiMo -> Suy dien 2x2 luat & giai mo -> Kp, Ki, Kd, Vbase, u_mo.
  *   Buoc 4: FuzzyPID_TinhNgoRaLai    -> Tong hop PID + chong bao hoa (Anti-Windup) + loc muot U.
  */

#include "fuzzy_pid.h"
#include <math.h>

/* ============================================================================
 * 1. HANG SO LOC & TAM 5 HAM THUOC DAU VAO (NB, NS, ZE, PS, PB)
 * ============================================================================ */

#define HE_SO_LOC_DAO_HAM           0.20f   /* Loc thong thap de/dt de giam nhieu rung 200 Hz */
#define HE_SO_LOC_NGO_RA            0.52f   /* Loc muot ngo ra lai U de dong co luot em */
#define NGUONG_BAT_TICH_PHAN        1.20f   /* Chi tich luy Ki khi |e| < 1.2 mat (gan tam) */
#define HE_SO_XA_TICH_PHAN          0.90f   /* Giam dan tich phan khi xe lech xa tam */

/* Tam 5 ham thuoc tam giac tren mien chuan [-1, +1]: NB, NS, ZE, PS, PB */
static const float s_tam_ham_thuoc[FUZZY_TERM_COUNT] = {
    -0.70f, -0.28f, 0.00f, 0.28f, 0.70f
};

/* ============================================================================
 * 2. NAM BANG LUAT MO 5x5 (25 LUAT / BANG)
 *    - Hang (row): sai so chuan hoa e_norm        (NB, NS, ZE, PS, PB)
 *    - Cot  (col): dao ham chuan hoa de_norm      (NB, NS, ZE, PS, PB)
 * ============================================================================ */

/* Bang 1: Ngo ra PD mo bo tro u_fuzzy_norm (doi xung, duong cheo hoi tam = 0) */
static const float s_bang_luat_u_mo[FUZZY_TERM_COUNT][FUZZY_TERM_COUNT] = {
/*  e \ de :    NB      NS      ZE      PS      PB   */
/* NB */    { -1.00f, -1.00f, -0.70f, -0.35f,  0.00f },
/* NS */    { -1.00f, -0.70f, -0.35f,  0.00f,  0.35f },
/* ZE */    { -0.70f, -0.35f,  0.00f,  0.35f,  0.70f },
/* PS */    { -0.35f,  0.00f,  0.35f,  0.70f,  1.00f },
/* PB */    {  0.00f,  0.35f,  0.70f,  1.00f,  1.00f }
};

/* Bang 2: He so ty le Kp (em o tam = 6.5, giam khi hoi ve tam, manh khi lech lon = 22.5) */
static const float s_bang_luat_kp[FUZZY_TERM_COUNT][FUZZY_TERM_COUNT] = {
/*  e \ de :    NB     NS     ZE     PS     PB   */
/* NB */    { 22.5f, 21.0f, 18.5f, 13.0f,  9.5f },
/* NS */    { 18.0f, 16.0f, 13.5f, 10.0f,  8.5f },
/* ZE */    { 11.5f,  8.8f,  6.5f,  8.8f, 11.5f },
/* PS */    {  8.5f, 10.0f, 13.5f, 16.0f, 18.0f },
/* PB */    {  9.5f, 13.0f, 18.5f, 21.0f, 22.5f }
};

/* Bang 3: He so tich phan Ki (chi hoat dong quanh tam de bu lech co khi 2 banh) */
static const float s_bang_luat_ki[FUZZY_TERM_COUNT][FUZZY_TERM_COUNT] = {
/*  e \ de :    NB     NS     ZE     PS     PB   */
/* NB */    { 0.00f, 0.00f, 0.00f, 0.00f, 0.00f },
/* NS */    { 0.00f, 0.00f, 0.45f, 0.45f, 0.00f },
/* ZE */    { 0.00f, 0.60f, 1.50f, 0.60f, 0.00f },
/* PS */    { 0.00f, 0.45f, 0.45f, 0.00f, 0.00f },
/* PB */    { 0.00f, 0.00f, 0.00f, 0.00f, 0.00f }
};

/* Bang 4: He so dao ham Kd (tang manh 1.65..2.05 khi hoi ve tam de chong qua lo 90 do) */
static const float s_bang_luat_kd[FUZZY_TERM_COUNT][FUZZY_TERM_COUNT] = {
/*  e \ de :    NB     NS     ZE     PS     PB   */
/* NB */    { 1.15f, 1.15f, 1.10f, 1.65f, 2.05f },
/* NS */    { 1.35f, 1.15f, 1.00f, 1.45f, 1.75f },
/* ZE */    { 1.50f, 1.25f, 0.95f, 1.25f, 1.50f },
/* PS */    { 1.75f, 1.45f, 1.00f, 1.15f, 1.35f },
/* PB */    { 2.05f, 1.65f, 1.10f, 1.15f, 1.15f }
};

/* Bang 5: Toc do nen V_base % (nhanh tren duong thang = 49%, giam sau khi cua gat = 16%) */
static const float s_bang_luat_vbase[FUZZY_TERM_COUNT][FUZZY_TERM_COUNT] = {
/*  e \ de :    NB     NS     ZE     PS     PB   */
/* NB */    { 16.0f, 16.0f, 18.0f, 22.0f, 26.0f },
/* NS */    { 22.0f, 27.0f, 35.0f, 38.0f, 34.0f },
/* ZE */    { 36.0f, 43.0f, 49.0f, 43.0f, 36.0f },
/* PS */    { 34.0f, 38.0f, 35.0f, 27.0f, 22.0f },
/* PB */    { 26.0f, 22.0f, 18.0f, 16.0f, 16.0f }
};

/* ============================================================================
 * 3. CAC HAM NOI BO TUONG UNG 4 BUOC CUA BO DIEU KHIEN FUZZY-PID
 * ============================================================================ */

/* Gioi han mot so thuc nam trong doan [min_val, max_val] */
static float FuzzyPID_GioiHan(float gia_tri, float min_val, float max_val)
{
    if (gia_tri < min_val) return min_val;
    if (gia_tri > max_val) return max_val;
    return gia_tri;
}

/* Buoc 1: Tinh dao ham sai so de/dt va loc muot EMA */
static void FuzzyPID_TinhDaoHam(FuzzyPID_Controller_t *pid, float sai_so, float dt_giay)
{
    float gioi_han_de = FUZZY_DE_MAX;

    if (pid->de_scale > 0.001f)
    {
        gioi_han_de = 1.0f / pid->de_scale;
    }

    if (pid->has_prev != 0U)
    {
        float dao_ham_tho = (sai_so - pid->prev_error) / dt_giay;
        dao_ham_tho       = FuzzyPID_GioiHan(dao_ham_tho, -gioi_han_de, gioi_han_de);
        pid->de_filtered  = (HE_SO_LOC_DAO_HAM * dao_ham_tho)
                          + ((1.0f - HE_SO_LOC_DAO_HAM) * pid->de_filtered);
    }
    else
    {
        pid->de_filtered = 0.0f;
        pid->has_prev    = 1U;
    }

    pid->prev_error = sai_so;
}

/*
 * Buoc 2: Mo hoa mot gia tri dau vao trong [-1, +1] bang 5 ham thuoc tam giac.
 * Ket qua tra ve cap tap mo lien ke (*tap_dau_tien, *tap_dau_tien + 1) va 2 do thuoc tuong ung.
 */
static void FuzzyPID_MoHoa(float gia_tri_chuan, uint32_t *tap_dau_tien, float do_thuoc[2])
{
    uint32_t i;

    /* Nam ngoai bien trai (<= -0.70): thuoc 100% tap NB */
    if (gia_tri_chuan <= s_tam_ham_thuoc[0])
    {
        *tap_dau_tien = 0U;
        do_thuoc[0]   = 1.0f;
        do_thuoc[1]   = 0.0f;
        return;
    }

    /* Nam ngoai bien phai (>= +0.70): thuoc 100% tap PB */
    if (gia_tri_chuan >= s_tam_ham_thuoc[FUZZY_TERM_COUNT - 1U])
    {
        *tap_dau_tien = FUZZY_TERM_COUNT - 2U;
        do_thuoc[0]   = 0.0f;
        do_thuoc[1]   = 1.0f;
        return;
    }

    /* Noi suy tuyen tinh giua 2 tam ke nhau */
    for (i = 0U; i < (FUZZY_TERM_COUNT - 1U); i++)
    {
        if (gia_tri_chuan <= s_tam_ham_thuoc[i + 1U])
        {
            float khoang_cach = s_tam_ham_thuoc[i + 1U] - s_tam_ham_thuoc[i];
            float ty_le       = (gia_tri_chuan - s_tam_ham_thuoc[i]) / khoang_cach;
            *tap_dau_tien = i;
            do_thuoc[0]   = 1.0f - ty_le;
            do_thuoc[1]   = ty_le;
            return;
        }
    }

    *tap_dau_tien = FUZZY_TERM_COUNT - 2U;
    do_thuoc[0]   = 0.0f;
    do_thuoc[1]   = 1.0f;
}

/*
 * Buoc 3: Suy dien Sugeno 2x2 luat tich cuc & giai mo trung binh co trong so.
 * Vi tong 2 do thuoc luon = 1 (phan hoach Ruspini), tong 4 trong so cung luon = 1
 * nen khong can phep chia o mau so khi giai mo.
 */
static void FuzzyPID_SuyDienVaGiaiMo(FuzzyPID_Controller_t *pid,
                                     uint32_t chi_so_e,  const float do_thuoc_e[2],
                                     uint32_t chi_so_de, const float do_thuoc_de[2])
{
    uint32_t r, c;
    float tong_kp    = 0.0f;
    float tong_ki    = 0.0f;
    float tong_kd    = 0.0f;
    float tong_vbase = 0.0f;
    float tong_u_mo  = 0.0f;

    for (r = 0U; r < 2U; r++)
    {
        for (c = 0U; c < 2U; c++)
        {
            uint32_t hang     = chi_so_e  + r;
            uint32_t cot      = chi_so_de + c;
            float    trong_so = do_thuoc_e[r] * do_thuoc_de[c]; /* T-norm tich dai so */

            if (trong_so <= 0.0f) continue;

            tong_kp    += trong_so * s_bang_luat_kp[hang][cot];
            tong_ki    += trong_so * s_bang_luat_ki[hang][cot];
            tong_kd    += trong_so * s_bang_luat_kd[hang][cot];
            tong_vbase += trong_so * s_bang_luat_vbase[hang][cot];
            tong_u_mo  += trong_so * s_bang_luat_u_mo[hang][cot];
        }
    }

    pid->kp_eff       = tong_kp;
    pid->ki_eff       = tong_ki;
    pid->kd_eff       = tong_kd;
    pid->v_base_eff   = tong_vbase;
    pid->u_fuzzy_norm = tong_u_mo;
}

/* Buoc 4: Tong hop tin hieu lai PID + PD mo bo tro, chong bao hoa tich phan & loc muot U */
static float FuzzyPID_TinhNgoRaLai(FuzzyPID_Controller_t *pid, float sai_so, float dt_giay)
{
    float   do_lech_tuyet_doi = fabsf(sai_so);
    float   tich_phan_moi;
    float   thanh_phan_p, thanh_phan_d, thanh_phan_mo;
    float   ngo_ra_tho, ngo_ra_muot;
    uint8_t dang_bao_hoa_cung_chieu = 0U;

    /* Tich phan co dieu kien: chi tich luy khi gan tam, lech xa thi xa dan */
    if (do_lech_tuyet_doi < NGUONG_BAT_TICH_PHAN)
    {
        tich_phan_moi = pid->integral + (sai_so * dt_giay);
        tich_phan_moi = FuzzyPID_GioiHan(tich_phan_moi, -pid->integral_max, pid->integral_max);
    }
    else
    {
        tich_phan_moi = pid->integral * HE_SO_XA_TICH_PHAN;
    }

    thanh_phan_p  = pid->kp_eff * sai_so;
    thanh_phan_d  = pid->kd_eff * pid->de_filtered;
    thanh_phan_mo = FUZZY_PD_GAIN * pid->u_fuzzy_norm;

    ngo_ra_tho = thanh_phan_p + (pid->ki_eff * tich_phan_moi) + thanh_phan_d + thanh_phan_mo;

    /* Chong bao hoa (Anti-Windup): neu ngo ra vuot bien cung chieu sai so thi giu tich phan cu */
    if ((ngo_ra_tho > pid->out_max && sai_so > 0.0f) ||
        (ngo_ra_tho < pid->out_min && sai_so < 0.0f))
    {
        dang_bao_hoa_cung_chieu = 1U;
    }

    if (dang_bao_hoa_cung_chieu != 0U)
    {
        ngo_ra_tho = thanh_phan_p + (pid->ki_eff * pid->integral) + thanh_phan_d + thanh_phan_mo;
    }
    else
    {
        pid->integral = tich_phan_moi;
    }

    /* Loc muot ngo ra dieu khien U */
    ngo_ra_muot      = (HE_SO_LOC_NGO_RA * ngo_ra_tho) + ((1.0f - HE_SO_LOC_NGO_RA) * pid->last_output);
    ngo_ra_muot      = FuzzyPID_GioiHan(ngo_ra_muot, pid->out_min, pid->out_max);
    pid->last_output = ngo_ra_muot;

    return ngo_ra_muot;
}

/* ============================================================================
 * 4. HAM GIAO TIEP CONG KHAI (GOI TU MAIN.C)
 * ============================================================================ */

/* Khoi tao cac he so chuan hoa va gioi han cua bo Fuzzy-PID */
void FuzzyPID_Init(FuzzyPID_Controller_t *pid,
                   float e_max, float de_max,
                   float out_min, float out_max, float integral_max)
{
    if (pid == 0) return;

    pid->e_scale      = (e_max > 0.001f) ? (1.0f / e_max) : 1.0f;
    pid->de_scale     = (de_max > 0.001f) ? (1.0f / de_max) : 1.0f;
    pid->integral_max = (integral_max > 0.0f) ? integral_max : 0.0f;
    pid->out_min      = out_min;
    pid->out_max      = out_max;

    FuzzyPID_Reset(pid);
}

/* Dua trang thai bo dieu khien ve mac dinh (khi dung xe hoac mat line lau) */
void FuzzyPID_Reset(FuzzyPID_Controller_t *pid)
{
    if (pid == 0) return;

    pid->integral     = 0.0f;
    pid->prev_error   = 0.0f;
    pid->de_filtered  = 0.0f;
    pid->has_prev     = 0U;
    pid->e_norm       = 0.0f;
    pid->de_norm      = 0.0f;
    pid->u_fuzzy_norm = 0.0f;
    pid->kp_eff       = s_bang_luat_kp[2][2];
    pid->ki_eff       = s_bang_luat_ki[2][2];
    pid->kd_eff       = s_bang_luat_kd[2][2];
    pid->v_base_eff   = s_bang_luat_vbase[2][2];
    pid->last_output  = 0.0f;
}

/* Cap nhat 1 chu ky dieu khien Fuzzy-PID -> tra ve tin hieu lai U trong [-65, +65] */
float FuzzyPID_Update(FuzzyPID_Controller_t *pid,
                      float gia_tri_dat, float gia_tri_do, float dt_giay)
{
    uint32_t chi_so_e  = 0U;
    uint32_t chi_so_de = 0U;
    float    do_thuoc_e[2];
    float    do_thuoc_de[2];
    float    sai_so;

    if (pid == 0 || dt_giay <= 0.0f) return 0.0f;

    /* Buoc 1: Tinh sai so e va dao ham loc muot de/dt */
    sai_so = gia_tri_dat - gia_tri_do;
    FuzzyPID_TinhDaoHam(pid, sai_so, dt_giay);

    /* Buoc 2: Chuan hoa ve [-1, +1] va mo hoa tam giac */
    pid->e_norm  = FuzzyPID_GioiHan(sai_so * pid->e_scale, -1.0f, 1.0f);
    pid->de_norm = FuzzyPID_GioiHan(pid->de_filtered * pid->de_scale, -1.0f, 1.0f);
    FuzzyPID_MoHoa(pid->e_norm,  &chi_so_e,  do_thuoc_e);
    FuzzyPID_MoHoa(pid->de_norm, &chi_so_de, do_thuoc_de);

    /* Buoc 3: Suy dien 2x2 luat mo & giai mo ra Kp, Ki, Kd, Vbase, u_mo */
    FuzzyPID_SuyDienVaGiaiMo(pid, chi_so_e, do_thuoc_e, chi_so_de, do_thuoc_de);

    /* Buoc 4: Tinh ngo ra lai tong hop U co Anti-Windup & loc muot */
    return FuzzyPID_TinhNgoRaLai(pid, sai_so, dt_giay);
}
