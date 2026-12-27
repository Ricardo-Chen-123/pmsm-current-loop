#include "bsp_adc.h"

void BspAdc_Init(void)
{
    /* TODO(P2): 初始化 ADC 注入通道 / FPGA 采样数据接口，并标定零漂 */
}

uint8_t BspAdc_ReadCurrents(float *ia, float *ib, float *ic)
{
    if (ia != 0)
    {
        *ia = 0.0f;
    }
    if (ib != 0)
    {
        *ib = 0.0f;
    }
    if (ic != 0)
    {
        *ic = 0.0f;
    }
    /* TODO(P2): 读采样值并折算为 A（减去零漂、乘采样标定系数） */
    return 0u;
}

uint8_t BspAdc_ReadVbus(float *vbus)
{
    if (vbus != 0)
    {
        *vbus = 0.0f;
    }
    /* TODO(P2): 读母线电压并折算为 V */
    return 0u;
}
