#include "bsp_tick.h"

#include "board_config.h"
#include "stm32f4xx_hal.h"

/*
 * 时基与系统时钟（HAL 版）
 *   BspTick_Init() = HAL_Init() -> 180 MHz 时钟（HSE 12 MHz + PLL + Over-Drive）
 *                     -> 1 kHz SysTick
 *   原先由 SPL system_stm32f4xx.c 的 SystemInit()/SetSysClock() 完成时钟配置；
 *   现在由 HAL_RCC_OscConfig/HAL_RCC_ClockConfig 完成，结果一致：
 *     HCLK = 180 MHz, PCLK1 = 45 MHz, PCLK2 = 90 MHz, Flash 5 WS。
 *   时钟配置失败时停在 bsp_clock_fail()，由调试器定位（PWM 此时尚未初始化）。
 */

#define BSP_PLL_M   12U                        /* 12 MHz / 12 = 1 MHz PLL 输入 */
#define BSP_PLL_N   360U                       /* VCO = 1 MHz * 360 = 360 MHz */
#define BSP_PLL_P   RCC_PLLP_DIV2              /* SYSCLK = 360 MHz / 2 = 180 MHz */
#define BSP_PLL_Q   8U                         /* 45 MHz；本工程不用 USB/SDIO，仅需合法值 */

#if (BOARD_HSE_HZ != 12000000UL) || (BOARD_SYSCLK_HZ != 180000000UL)
#error "bsp_tick.c 的 PLL 参数按 HSE=12MHz / SYSCLK=180MHz 写死，改板请同步修改"
#endif

static void bsp_clock_fail(void)
{
    __disable_irq();
    while (1)
    {
    }
}

static void bsp_clock_config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    /* 180 MHz 需要 Scale 1 + Over-Drive（F427），顺序与 CubeF4 官方例程一致 */
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = BSP_PLL_M;
    osc.PLL.PLLN = BSP_PLL_N;
    osc.PLL.PLLP = BSP_PLL_P;
    osc.PLL.PLLQ = BSP_PLL_Q;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK)
    {
        bsp_clock_fail();
    }

    if (HAL_PWREx_EnableOverDrive() != HAL_OK)
    {
        bsp_clock_fail();
    }

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                  | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV4;
    clk.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK)
    {
        bsp_clock_fail();
    }

    /* HSE_VALUE 若与板上晶振不符 HAL 仍返回 OK，这里再对一次目标主频 */
    if (SystemCoreClock != (uint32_t)BOARD_SYSCLK_HZ)
    {
        bsp_clock_fail();
    }
}

void BspTick_Init(void)
{
    if (HAL_Init() != HAL_OK)
    {
        bsp_clock_fail();
    }

    bsp_clock_config();

    /* 1 kHz SysTick；优先级与 board_config.h 一致 */
    (void)HAL_SYSTICK_Config(SystemCoreClock / TICK_FREQ_HZ);
    HAL_NVIC_SetPriority(SysTick_IRQn, BOARD_IRQ_PRIO_TICK, 0U);
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

uint32_t BspTick_GetMs(void)
{
    return HAL_GetTick();
}

void BspTick_DelayMs(uint32_t ms)
{
    HAL_Delay(ms);
}
