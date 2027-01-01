#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H

/*
 * P1 预研阶段小功率表贴式 PMSM 假设参数（非实测值，正式实验前须用 LCR/实测替换）。
 * 与毕设方向定稿 §3.2 量级预算保持一致：V_DC=24 V、转速 500 rpm 级低压台架。
 * 不再沿用旧 C620/M3508 对照电机的参数占位。
 */

#define MOTOR_POLE_PAIRS_DEFAULT    4.0f        /* 假设 4 对极（8 极），待实测电机核对 */
#define MOTOR_RS_OHM_DEFAULT        0.25f       /* 相电阻假设 0.25 Ohm（LCR/直流压降法实测替换） */
#define MOTOR_LD_H_DEFAULT          0.00020f    /* 假设 Ld = Lq = 0.20 mH（表贴式简化） */
#define MOTOR_LQ_H_DEFAULT          0.00020f
#define MOTOR_FLUX_WB_DEFAULT       0.015f      /* 永磁磁链假设 0.015 Wb（500 rpm 相电势峰值约 3.14 V） */

#define MOTOR_I_RATED_A             10.0f       /* 默认电流给定限幅 i_limit 占位 10 A（按最终电机额定下调） */
#define MOTOR_I_PEAK_A              20.0f

#endif
