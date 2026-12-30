/**
  * @file    fuzzy_pid.h
  * @brief   Giao dien bo dieu khien PID mo lai (Sugeno + Mamdani 5x5) cho xe do line 8 mat Analog.
  */

#ifndef __FUZZY_PID_H
#define __FUZZY_PID_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/* Tham so mien chuan hoa va gioi han bo dieu khien Fuzzy-PID */
#define FUZZY_TERM_COUNT    5U      /* 5 tap mo dau vao: NB, NS, ZE, PS, PB */
#define FUZZY_E_MAX         3.5f    /* Sai so vi tri cuc dai (+-3.5 mat cam bien) */
#define FUZZY_DE_MAX        22.0f   /* Toc do thay doi sai so cuc dai (mat/giay) */
#define FUZZY_PD_GAIN       17.5f   /* Do loi cua nhanh PD mo bo tro u_fuzzy */
#define FUZZY_PID_OUT_MAX   65.0f   /* Bien do ngo ra dieu khien lai U cuc dai */
#define FUZZY_PID_INT_MAX   2.0f    /* Gioi han tich luy khau tich phan Ki */

typedef struct {
    /* Tham so cau hinh (nap 1 lan trong FuzzyPID_Init) */
    float   e_scale;                /* He so quy doi e ve [-1, +1] (= 1 / e_max) */
    float   de_scale;               /* He so quy doi de/dt ve [-1, +1] (= 1 / de_max) */
    float   out_min;                /* Gioi han duoi ngo ra U */
    float   out_max;                /* Gioi han tren ngo ra U */
    float   integral_max;           /* Gioi han tich phan chong bao hoa */

    /* Trang thai noi bo luu giua cac chu ky 5 ms */
    float   integral;               /* Gia tri tich phan hien tai */
    float   prev_error;             /* Sai so e cua chu ky truoc */
    float   de_filtered;            /* Dao ham de/dt sau loc thong thap EMA */
    uint8_t has_prev;               /* Co danh dau da co mau truoc de tinh de/dt */

    /* Ket qua trung gian & ngo ra (theo doi truc tiep trong Keil Debug Watch) */
    float   e_norm;                 /* Sai so chuan hoa trong [-1, +1] */
    float   de_norm;                /* Dao ham chuan hoa trong [-1, +1] */
    float   u_fuzzy_norm;           /* Ngo ra PD mo bo tro trong [-1, +1] */
    float   kp_eff;                 /* He so Kp tu chinh boi Fuzzy */
    float   ki_eff;                 /* He so Ki tu chinh boi Fuzzy */
    float   kd_eff;                 /* He so Kd tu chinh boi Fuzzy */
    float   v_base_eff;             /* Toc do nen V_base (%) tu chinh boi Fuzzy */
    float   last_output;            /* Tin hieu dieu khien lai U sau loc muot */
} FuzzyPID_Controller_t;

void  FuzzyPID_Init(FuzzyPID_Controller_t *pid,
                    float e_max, float de_max,
                    float out_min, float out_max, float integral_max);
void  FuzzyPID_Reset(FuzzyPID_Controller_t *pid);
float FuzzyPID_Update(FuzzyPID_Controller_t *pid,
                      float gia_tri_dat, float gia_tri_do, float dt_giay);

#ifdef __cplusplus
}
#endif

#endif /* __FUZZY_PID_H */
