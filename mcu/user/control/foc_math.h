#ifndef FOC_MATH_H
#define FOC_MATH_H

/*
 * FOC 纯数学层：不依赖任何 MCU 外设/寄存器，可在 PC 上单元测试。
 * 变换约定：等幅值 Clarke / Park（幅值不变，便于直接与电流给定比较）。
 * 角度约定：电角度 rad，顺时针数学正方向为α轴到β轴。
 */

typedef struct
{
    float a;
    float b;
    float c;
} FocAbc_t;

typedef struct
{
    float alpha;
    float beta;
} FocAlphaBeta_t;

typedef struct
{
    float d;
    float q;
} FocDq_t;

/* 等幅值 Clarke：三相电流 -> αβ */
void Foc_Clarke(const FocAbc_t *i_abc, FocAlphaBeta_t *i_ab);

/* Park：αβ -> dq（使用电角度 theta_elec_rad） */
void Foc_Park(const FocAlphaBeta_t *i_ab, float theta_elec_rad, FocDq_t *i_dq);

/* 反 Park：dq 电压 -> αβ */
void Foc_InvPark(const FocDq_t *v_dq, float theta_elec_rad, FocAlphaBeta_t *v_ab);

/* 电压矢量圆限幅：超限时保持方向等比缩放，返回缩放系数（<=1） */
float Foc_LimitVoltageCircle(float *vd, float *vq, float v_max);

/* 七段式 SVPWM（min-max 零序注入等效），输出三相上桥臂占空比 0..1 */
void Foc_Svpwm(const FocAlphaBeta_t *v_ab, float vbus, float duty[3]);

/* 角度归一化到 [0, 2*pi) */
float Foc_WrapAngle(float rad);

/* 机械角 -> 电角度：[0, 2*pi) */
float Foc_GetElecAngle(float mech_rad, float pole_pairs, float theta_offset_rad);

/* sin/cos 统一入口（后续可替换为查表/多项式，不散落调用） */
void Foc_SinCos(float theta_rad, float *s, float *c);

#endif
