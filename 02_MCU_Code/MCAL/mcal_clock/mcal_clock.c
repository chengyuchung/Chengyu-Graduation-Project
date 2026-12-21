/**
 * @file    mcal_clock.c
 * @brief   系统时钟初始化 - MCAL 层实现
 * @note    从原 main.c 的 SystemClock_Config() / PeriphCommonClock_Config() 移植
 *          HSI 16MHz → PLL (×10, /2) → SYSCLK 80MHz
 *          PLLSAI1 → ADC 时钟源
 */

#include "mcal_clock.h"
#include "main.h"          /* RCC HAL 类型定义 */

/**
 * @brief  错误处理（由 main.c 提供，作为 HAL 库的标准错误出口）
 */
extern void Error_Handler(void);

/* ================================================================ */
/*                   系统主时钟配置（80MHz）                          */
/* ================================================================ */
static void _system_clock_config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    /* 电压调节器输出电压：Scale1（CPU 80MHz 必须） */
    if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK) {
        Error_Handler();
    }

    /* 配置 HSI + PLL：HSI 16MHz × 10 / 2 = 80MHz（PLLM=1, PLLN=10, PLLR=2；
     * PLLP=7 为 SAI 分频输出，不在 SYSCLK 路径上） */
    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM            = 1;
    RCC_OscInitStruct.PLL.PLLN            = 10;
    RCC_OscInitStruct.PLL.PLLP            = RCC_PLLP_DIV7;
    RCC_OscInitStruct.PLL.PLLQ            = RCC_PLLQ_DIV2;
    RCC_OscInitStruct.PLL.PLLR            = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    /* 配置总线时钟：SYSCLK = PLLCLK，所有总线 DIV1 */
    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK  | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK) {
        Error_Handler();
    }
}

/* ================================================================ */
/*              外设专用时钟配置（PLLSAI1 → ADC）                     */
/* ================================================================ */
static void _periph_clock_config(void)
{
    RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

    /* ADC 时钟源选择 PLLSAI1 */
    PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
    PeriphClkInit.AdcClockSelection    = RCC_ADCCLKSOURCE_PLLSAI1;

    /* PLLSAI1 配置：与主 PLL 相同的 N/M */
    PeriphClkInit.PLLSAI1.PLLSAI1Source  = RCC_PLLSOURCE_HSI;
    PeriphClkInit.PLLSAI1.PLLSAI1M       = 1;
    PeriphClkInit.PLLSAI1.PLLSAI1N       = 10;
    PeriphClkInit.PLLSAI1.PLLSAI1P       = RCC_PLLP_DIV7;
    PeriphClkInit.PLLSAI1.PLLSAI1Q       = RCC_PLLQ_DIV2;
    PeriphClkInit.PLLSAI1.PLLSAI1R       = RCC_PLLR_DIV2;
    PeriphClkInit.PLLSAI1.PLLSAI1ClockOut = RCC_PLLSAI1_ADC1CLK;

    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK) {
        Error_Handler();
    }
}

/* ================================================================ */
/*                           公共接口实现                              */
/* ================================================================ */
void mcal_clock_init(void)
{
    _system_clock_config();
    _periph_clock_config();
}

/* ================================================================ */
/*        IWDG 独立看门狗（LSI 驱动，系统安全网；共置时钟域模块）         */
/* ================================================================ */

/* IWDG 仅一个实例；句柄需文件作用域持久，供 refresh 复用 */
static IWDG_HandleTypeDef s_hiwdg;

void mcal_iwdg_init(void)
{
    /* 调试器 halt 内核时冻结 IWDG，避免开发期断点触发复位（正常运行仍计数） */
    __HAL_DBGMCU_FREEZE_IWDG();

    s_hiwdg.Instance       = IWDG;
    s_hiwdg.Init.Prescaler = MCAL_IWDG_PRESCALER;
    s_hiwdg.Init.Reload    = MCAL_IWDG_RELOAD;
    s_hiwdg.Init.Window    = IWDG_WINDOW_DISABLE;   /* 禁用窗口，任意时刻可喂 */

    /* HAL_IWDG_Init 内部先启动 IWDG（自动开 LSI）、再写 PR/RLR、等 SR 更新、退出前 reload。
     * 一旦启动不可软件停止（仅复位可停）。若返回失败（SR 更新超时），IWDG 其实已启动，
     * Error_Handler 关中断死循环将由 IWDG ~2s 超时复位重启（安全恢复，不会永久挂死）。 */
    if (HAL_IWDG_Init(&s_hiwdg) != HAL_OK)
    {
        Error_Handler();
    }

    /* 立即喂狗，确保从启动到 idle 首喂之间计数器为满量程 */
    mcal_iwdg_refresh();
}

void mcal_iwdg_refresh(void)
{
    /* 快寄存器写（KR=0xAAAA），无阻塞，可在 idle hook 安全调用 */
    HAL_IWDG_Refresh(&s_hiwdg);
}
