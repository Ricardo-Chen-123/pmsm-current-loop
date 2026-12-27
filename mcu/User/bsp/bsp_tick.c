#include "bsp_tick.h"

#include "stm32f4xx_hal.h"
#include "board_config.h"

/*
 * 1 ms SysTick 时基（CubeMX 适配版）：
 *   HAL_Init() 与 SystemClock_Config()（HSE 12 MHz -> PLL 180 MHz + OverDrive + Flash 5WS）
 *   均已由 CubeMX 生成的 main() 完成，这里绝不重复调用 HAL_Init 或重配 PLL，
 *   只确保 SysTick 重装值为 1 kHz 且优先级与 board_config.h 一致。
 *   SysTick_Handler -> HAL_IncTick() 在 Core/Src/stm32f4xx_it.c 中（由 CubeMX 维护）。
 */

void BspTick_Init(void)
{
    /* 时钟若未配到 180 MHz（例如 HSE_VALUE 不匹配）直接停住，避免带错误时基运行 */
    if (SystemCoreClock != (uint32_t)BOARD_SYSCLK_HZ)
    {
        __disable_irq();
        while (1)
        {
        }
    }

    (void)HAL_SYSTICK_Config(SystemCoreClock / TICK_FREQ_HZ);
    HAL_NVIC_SetPriority(SysTick_IRQn, BOARD_IRQ_PRIO_TICK, 0U);
}

uint32_t BspTick_GetMs(void)
{
    return HAL_GetTick();
}

void BspTick_DelayMs(uint32_t ms)
{
    HAL_Delay(ms);
}
