#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H

/*
 * 电机默认参数（以 M3508 为参考的占位值）。
 * 电阻/电感/磁链的单位：Ohm / H / Wb；
 * 标称值仅用于上电默认配置，实际值通过自标定（P4）或在线调参更新。
 */

#define MOTOR_POLE_PAIRS_DEFAULT    7.0f        /* M3508：7 对极 / 14 极 */
#define MOTOR_RS_OHM_DEFAULT        0.30f       /* 相电阻，待自标定 */
#define MOTOR_LD_H_DEFAULT          0.00010f    /* d 轴电感 100 uH，待自标定 */
#define MOTOR_LQ_H_DEFAULT          0.00010f    /* q 轴电感 100 uH，待自标定 */
#define MOTOR_FLUX_WB_DEFAULT       0.006f      /* 永磁磁链，待自标定 */

#define MOTOR_I_RATED_A             10.0f       /* M3508 额定连续电流 */
#define MOTOR_I_PEAK_A              20.0f       /* M3508 峰值电流 */

#endif
