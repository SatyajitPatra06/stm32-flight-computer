/* Clocks, LEDs, watchdog, servo PWM and the HAL time base. */
#include "FreeRTOS.h"
#include "board.h"

static IWDG_HandleTypeDef hiwdg;
static TIM_HandleTypeDef htim3, htim6;

/* ---- HAL time base on TIM6: SysTick belongs to FreeRTOS ---- */

HAL_StatusTypeDef HAL_InitTick(uint32_t prio)
{
    (void)prio;
    __HAL_RCC_TIM6_CLK_ENABLE();
    RCC_ClkInitTypeDef clk;
    uint32_t latency;
    HAL_RCC_GetClockConfig(&clk, &latency);
    uint32_t f = HAL_RCC_GetPCLK1Freq() * (clk.APB1CLKDivider == RCC_HCLK_DIV1 ? 1 : 2);
    htim6.Instance = TIM6;
    htim6.Init.Prescaler = f / 1000000 - 1;
    htim6.Init.Period = 1000 - 1;
    htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
    if (HAL_TIM_Base_Init(&htim6) != HAL_OK) return HAL_ERROR;
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, IRQ_PRIO_HAL_TICK, 0);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
    return HAL_TIM_Base_Start_IT(&htim6);
}

void TIM6_DAC_IRQHandler(void)
{
    __HAL_TIM_CLEAR_IT(&htim6, TIM_IT_UPDATE);
    HAL_IncTick();
}

/* 8 MHz crystal -> 168 MHz core, 42 MHz APB1, 84 MHz APB2, 48 MHz SDIO/USB. */
static void clock_init(void)
{
    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    RCC_OscInitTypeDef osc = {0};
    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState = RCC_HSE_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = 8;
    osc.PLL.PLLN = 336;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = 7;
    configASSERT(HAL_RCC_OscConfig(&osc) == HAL_OK);
    RCC_ClkInitTypeDef clk = {0};
    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV4;
    clk.APB2CLKDivider = RCC_HCLK_DIV2;
    configASSERT(HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) == HAL_OK);
}

void board_init(void)
{
    HAL_Init();
    clock_init();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Pin = LED_STATUS | LED_FAULT | LED_GPS;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(GPIOC, &g);
    /* Cycle counter: FreeRTOS run-time statistics. */
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t runtime_counter(void) { return DWT->CYCCNT; }

void led_set(led_t led, bool on)
{
    HAL_GPIO_WritePin(GPIOC, led, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* About 500 ms; 340-940 ms over the LSI oscillator's 17-47 kHz spread. */
void watchdog_start(void)
{
    __HAL_DBGMCU_FREEZE_IWDG(); /* do not reset while halted in a debugger */
    hiwdg.Instance = IWDG;
    hiwdg.Init.Prescaler = IWDG_PRESCALER_32;
    hiwdg.Init.Reload = 499;
    HAL_IWDG_Init(&hiwdg);
}

void watchdog_kick(void) { HAL_IWDG_Refresh(&hiwdg); }

/* ---- servos: TIM3 at 1 MHz, 50 Hz frame ---- */

static const uint32_t servo_ch[SERVO_COUNT] = {TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4};

void servo_pwm_init(void)
{
    __HAL_RCC_TIM3_CLK_ENABLE();
    GPIO_InitTypeDef g = {0};
    g.Pin = GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_0 | GPIO_PIN_1;
    g.Mode = GPIO_MODE_AF_PP;
    g.Pull = GPIO_PULLDOWN;
    g.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOB, &g);
    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 84 - 1;
    htim3.Init.Period = 20000 - 1;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    configASSERT(HAL_TIM_PWM_Init(&htim3) == HAL_OK);
    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = SERVO_NEUTRAL_US;
    for (int i = 0; i < SERVO_COUNT; i++) {
        configASSERT(HAL_TIM_PWM_ConfigChannel(&htim3, &oc, servo_ch[i]) == HAL_OK);
        HAL_TIM_PWM_Start(&htim3, servo_ch[i]);
    }
}

void servo_pwm_write(const uint16_t us[SERVO_COUNT])
{
    for (int i = 0; i < SERVO_COUNT; i++) __HAL_TIM_SET_COMPARE(&htim3, servo_ch[i], us[i]);
}
