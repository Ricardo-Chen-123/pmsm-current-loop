#include "bsp_encoder.h"

void BspEncoder_Init(void)
{
    /* TODO(P2): 按实际位置传感器初始化（SPI 磁编码器 / TIM 编码器模式 / FPGA 数据口） */
}

uint8_t BspEncoder_Read(float *mech_rad, float *speed_rad_s)
{
    if (mech_rad != 0)
    {
        *mech_rad = 0.0f;
    }
    if (speed_rad_s != 0)
    {
        *speed_rad_s = 0.0f;
    }
    /* TODO(P2): 读取机械角，折算到 [0, 2*pi) 并计算角速度 */
    return 0u;
}
