#ifndef CTRL_CONFIG_H
#define CTRL_CONFIG_H

/*
 * 控制与保护默认参数。
 * 电流环 PI 默认按带宽法生成：
 *     kp = L * wc,  ki = R * wc,  wc = 2*pi*f_bw
 * 反算抗饱和增益默认取 kaw = ki / kp（时间常数 Tt = kp/ki）
 */

#define CTRL_CURRENT_BW_HZ_DEFAULT  800.0f
#define CTRL_I_LIMIT_A_DEFAULT      MOTOR_I_RATED_A     /* d/q 电流给定限幅 */
#define CTRL_OVERCURRENT_A_DEFAULT  25.0f               /* 软件过流保护阈值（峰值） */
#define CTRL_V_UTIL_DEFAULT         0.95f               /* SVPWM 电压利用率（圆限幅系数） */
#define CTRL_THETA_OFFSET_DEFAULT   0.0f                /* 电角度零位偏置（rad） */
#define CTRL_VBUS_MIN_V_DEFAULT     16.0f
#define CTRL_VBUS_MAX_V_DEFAULT     30.0f

#endif
