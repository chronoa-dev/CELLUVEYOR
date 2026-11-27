/**
 * @file main.c
 * @brief STM32F103C8T6 Slave Hexagonal Cell Controller entry point and HAL bindings.
 *
 * Drives 3 omnidirectional DC gearmotors via 20 kHz PWM (TIM1 CH1..CH3) with
 * closed-loop quadrature encoder feedback (TIM2, TIM3, TIM4) over a 500 kbps CAN bus.
 *
 * Build for any specific cell ID [1..10] with:
 *   make SLAVE_ID=3
 */

#include "main.h"
#include "celluveyor_can_protocol.h"
#include "motor_driver.h"
#include "slave_config.h"
#include "slave_controller.h"
#include <string.h>

/* Compile-time guard ensuring valid cell ID [1..10] */
_Static_assert((SLAVE_NODE_ID >= 1U) && (SLAVE_NODE_ID <= CELLUVEYOR_NUM_CELLS),
               "SLAVE_NODE_ID must be between 1 and 10");

/* Peripheral handles (referenced by stm32f1xx_it.c) */
CAN_HandleTypeDef hcan;
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

/* Lock-free ISR-to-main CAN RX ring buffer (never transmits CAN inside ISR) */
static CanMessage       s_can_ring[SLAVE_CAN_RX_RING_SIZE];
static volatile uint8_t s_can_head = 0U;
static volatile uint8_t s_can_tail = 0U;

static SlaveController  s_slave_ctrl;

/* Peripheral initialization prototypes */
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);

/* -------------------------------------------------------------------------- */
/* Hardware Abstraction Callbacks                                             */
/* -------------------------------------------------------------------------- */

static CelluveyorStatus hal_can_send_adapter(const CanMessage *msg, void *ctx)
{
    (void)ctx;
    CAN_TxHeaderTypeDef tx_header = {0};
    uint32_t tx_mailbox = 0U;

    tx_header.StdId              = msg->std_id;
    tx_header.IDE                = CAN_ID_STD;
    tx_header.RTR                = CAN_RTR_DATA;
    tx_header.DLC                = msg->dlc;
    tx_header.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0U) {
        return CELLUVEYOR_ERR_BUS;
    }
    if (HAL_CAN_AddTxMessage(&hcan, &tx_header, (uint8_t *)msg->data, &tx_mailbox) != HAL_OK) {
        return CELLUVEYOR_ERR_BUS;
    }
    return CELLUVEYOR_OK;
}

static void hal_set_duty_adapter(uint8_t motor_idx, float duty_norm, void *ctx)
{
    (void)ctx;
    motor_driver_set_duty(motor_idx, duty_norm);
}

static void hal_stop_all_adapter(void *ctx)
{
    (void)ctx;
    motor_driver_stop_all();
}

static int16_t hal_read_encoder_delta_adapter(uint8_t motor_idx, void *ctx)
{
    (void)ctx;
    return motor_driver_read_encoder_delta(motor_idx);
}

/* -------------------------------------------------------------------------- */
/* CAN Interrupt Callback (strictly non-blocking)                             */
/* -------------------------------------------------------------------------- */

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can_handle)
{
    CAN_RxHeaderTypeDef rx_header = {0};
    uint8_t rx_data[8] = {0};

    if (HAL_CAN_GetRxMessage(can_handle, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK) {
        const uint8_t next_head = (uint8_t)((s_can_head + 1U) & (SLAVE_CAN_RX_RING_SIZE - 1U));
        if (next_head != s_can_tail) {
            s_can_ring[s_can_head].std_id = (uint16_t)rx_header.StdId;
            s_can_ring[s_can_head].dlc    = (uint8_t)rx_header.DLC;
            (void)memcpy(s_can_ring[s_can_head].data, rx_data, sizeof(rx_data));
            s_can_head = next_head;
        }
    }
}

/* -------------------------------------------------------------------------- */
/* Application Entry Point                                                    */
/* -------------------------------------------------------------------------- */

int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_CAN_Init();
    MX_TIM1_Init();
    MX_TIM2_Init();
    MX_TIM3_Init();
    MX_TIM4_Init();

    /* Start 20 kHz PWM outputs for all 3 motors */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);

    /* Start quadrature encoders in hardware counting mode (no wasted per-edge IRQs) */
    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);

    motor_driver_init(&htim1, &htim2, &htim3, &htim4);

    if (HAL_CAN_Start(&hcan) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
        Error_Handler();
    }

    const SlaveHardwareOps hw_ops = {
        .can_send           = hal_can_send_adapter,
        .set_motor_duty     = hal_set_duty_adapter,
        .stop_all_motors    = hal_stop_all_adapter,
        .read_encoder_delta = hal_read_encoder_delta_adapter,
        .user_ctx           = NULL
    };

    slave_controller_init(&s_slave_ctrl, (uint8_t)SLAVE_NODE_ID, &hw_ops);

    while (1) {
        /* 1. Drain CAN RX ring buffer */
        while (s_can_tail != s_can_head) {
            const CanMessage rx_msg = s_can_ring[s_can_tail];
            s_can_tail = (uint8_t)((s_can_tail + 1U) & (SLAVE_CAN_RX_RING_SIZE - 1U));
            slave_controller_on_can_rx(&s_slave_ctrl, &rx_msg);
        }

        /* 2. Flush deferred CAN ACKs and run deterministic 100 Hz 3-axis PID tick */
        slave_controller_tick(&s_slave_ctrl, HAL_GetTick());

        /* 3. Status LED (active-low PC13): ON once registered on CAN bus */
        HAL_GPIO_WritePin(GPIOC,
                          GPIO_PIN_13,
                          s_slave_ctrl.registered ? GPIO_PIN_RESET : GPIO_PIN_SET);
    }
}

/* -------------------------------------------------------------------------- */
/* STM32 Peripheral Configuration                                             */
/* -------------------------------------------------------------------------- */

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState       = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.HSIState       = RCC_HSI_ON;
    RCC_OscInitStruct.PLL.PLLState   = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource  = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL     = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    /* SYSCLK = 72 MHz, HCLK = PCLK1 = PCLK2 = 36 MHz */
    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV2;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
        Error_Handler();
    }
}

static void MX_CAN_Init(void)
{
    hcan.Instance                  = CAN1;
    hcan.Init.Prescaler            = 8;
    hcan.Init.Mode                 = CAN_MODE_NORMAL;
    hcan.Init.SyncJumpWidth        = CAN_SJW_1TQ;
    hcan.Init.TimeSeg1             = CAN_BS1_4TQ;
    hcan.Init.TimeSeg2             = CAN_BS2_4TQ;
    hcan.Init.TimeTriggeredMode    = DISABLE;
    hcan.Init.AutoBusOff           = ENABLE;
    hcan.Init.AutoWakeUp           = ENABLE;
    hcan.Init.AutoRetransmission   = ENABLE;
    hcan.Init.ReceiveFifoLocked    = DISABLE;
    hcan.Init.TransmitFifoPriority = DISABLE;
    if (HAL_CAN_Init(&hcan) != HAL_OK) {
        Error_Handler();
    }

    /* Hardware filter: accept only Master commands (0x501, 0x503, 0x504), ignoring Slave ACKs */
    CAN_FilterTypeDef filter = {0};
    filter.FilterActivation     = CAN_FILTER_ENABLE;
    filter.FilterBank           = 0;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterMode           = CAN_FILTERMODE_IDLIST;
    filter.FilterScale          = CAN_FILTERSCALE_16BIT;
    filter.FilterIdHigh         = (uint32_t)(CELLUVEYOR_CAN_ID_REGISTER_REQ << 5U);
    filter.FilterIdLow          = (uint32_t)(CELLUVEYOR_CAN_ID_MOTION_CMD << 5U);
    filter.FilterMaskIdHigh     = (uint32_t)(CELLUVEYOR_CAN_ID_STATE_CMD << 5U);
    filter.FilterMaskIdLow      = (uint32_t)(CELLUVEYOR_CAN_ID_STATE_CMD << 5U);
    filter.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(&hcan, &filter) != HAL_OK) {
        Error_Handler();
    }
}

static void MX_TIM1_Init(void)
{
    TIM_MasterConfigTypeDef        sMasterConfig        = {0};
    TIM_OC_InitTypeDef             sConfigOC            = {0};
    TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

    /* 36 MHz / ((0 + 1) * (1799 + 1)) = 20,000 Hz (20 kHz silent ultrasonic motor PWM) */
    htim1.Instance               = TIM1;
    htim1.Init.Prescaler         = SLAVE_PWM_PRESCALER;
    htim1.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim1.Init.Period            = SLAVE_PWM_PERIOD_ARR;
    htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    if (HAL_TIM_PWM_Init(&htim1) != HAL_OK) {
        Error_Handler();
    }

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK) {
        Error_Handler();
    }

    sConfigOC.OCMode       = TIM_OCMODE_PWM1;
    sConfigOC.Pulse        = 0;
    sConfigOC.OCPolarity   = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
    sConfigOC.OCFastMode   = TIM_OCFAST_DISABLE;
    sConfigOC.OCIdleState  = TIM_OCIDLESTATE_RESET;
    sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK) {
        Error_Handler();
    }

    sBreakDeadTimeConfig.OffStateRunMode  = TIM_OSSR_DISABLE;
    sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
    sBreakDeadTimeConfig.LockLevel        = TIM_LOCKLEVEL_OFF;
    sBreakDeadTimeConfig.DeadTime         = 0;
    sBreakDeadTimeConfig.BreakState       = TIM_BREAK_DISABLE;
    sBreakDeadTimeConfig.BreakPolarity    = TIM_BREAKPOLARITY_HIGH;
    sBreakDeadTimeConfig.AutomaticOutput  = TIM_AUTOMATICOUTPUT_DISABLE;
    if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK) {
        Error_Handler();
    }

    HAL_TIM_MspPostInit(&htim1);
}

static void init_encoder_timer(TIM_HandleTypeDef *htim, TIM_TypeDef *instance)
{
    TIM_Encoder_InitTypeDef sConfig       = {0};
    TIM_MasterConfigTypeDef sMasterConfig = {0};

    htim->Instance               = instance;
    htim->Init.Prescaler         = 0;
    htim->Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim->Init.Period            = 65535;
    htim->Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim->Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    sConfig.EncoderMode  = TIM_ENCODERMODE_TI12;
    sConfig.IC1Polarity  = TIM_ICPOLARITY_RISING;
    sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
    sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
    sConfig.IC1Filter    = 4; /* Hardware digital glitch filter */
    sConfig.IC2Polarity  = TIM_ICPOLARITY_RISING;
    sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
    sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
    sConfig.IC2Filter    = 4;

    if (HAL_TIM_Encoder_Init(htim, &sConfig) != HAL_OK) {
        Error_Handler();
    }

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(htim, &sMasterConfig) != HAL_OK) {
        Error_Handler();
    }
}

static void MX_TIM2_Init(void) { init_encoder_timer(&htim2, TIM2); }
static void MX_TIM3_Init(void) { init_encoder_timer(&htim3, TIM3); }
static void MX_TIM4_Init(void) { init_encoder_timer(&htim4, TIM4); }

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3 | GPIO_PIN_4, GPIO_PIN_RESET);

    GPIO_InitStruct.Pin   = GPIO_PIN_13;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_3 | GPIO_PIN_4 | GPIO_PIN_5;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_3 | GPIO_PIN_4;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

void Error_Handler(void)
{
    motor_driver_stop_all();
    __disable_irq();
    while (1) {
    }
}
