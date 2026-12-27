#include "hal_sense.h"
#include "bsp_adc.h"

void HalSense_Init(void)
{
    BspAdc_Init();
}

bool HalSense_ReadCurrents(float *ia, float *ib, float *ic)
{
    return (BspAdc_ReadCurrents(ia, ib, ic) != 0u);
}

bool HalSense_ReadVbus(float *vbus)
{
    return (BspAdc_ReadVbus(vbus) != 0u);
}
