/**
 * @file main.c
 * @brief STM32F103C8T6 Master Controller entry point and HAL peripheral bindings.
 *
 * Bridges USART1 (115200 bps framed binary protocol with CRC-8) to CAN1 (500 kbps)
 * across 10 hexagonal Celluveyor Slave nodes via lock-free ISR ring buffers and
 * the non-blocking MasterController FSM.
 */

#include "main.h"
#include "celluveyor_can_protocol.h"
#include "celluveyor_uart_protocol.h"
#include "master_config.h"
#include "master_controller.h"
#include <string.h>

/* Peripheral handles (referenced by stm32f1xx_it.c) */
CAN_HandleTypeDef  hcan;
UART_HandleTypeDef huart1;

/* Lock-free single-producer/single-consumer UART RX ring buffer */
static volatile uint8_t s_uart_ring[MASTER_UART_RX_RING_SIZE];
static volatile uint8_t s_uart_head = 0U;
static volatile uint8_t s_uart_tail = 0U;
static uint8_t          s_uart_rx_byte = 0U;

/* Lock-free single-producer/single-consumer CAN RX ring buffer */
static CanMessage       s_can_ring[MASTER_CAN_RX_RING_SIZE];
static volatile uint8_t s_can_head = 0U;
static volatile uint8_t s_can_tail = 0U;

/* Application protocol & coordinator instances */
static UartFrameParser  s_uart_parser;
static MasterController s_master_ctrl;

/* Peripheral initialization prototypes */
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_CAN_Init(void);
static void MX_USART1_UART_Init(void);

/* -------------------------------------------------------------------------- */
/* HAL Transport Adapters                                                     */
/* -------------------------------------------------------------------------- */

static CelluveyorStatus hal_can_send_adapter(const CanMessage *msg, void *user_ctx)
{
    (void)user_ctx;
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

static void update_status_led(const MasterController *ctrl, uint32_t now_ms)
{
    if (ctrl->fsm_state == MASTER_FSM_REGISTERING) {
        /* Active-low LED OFF while discovering Slaves */
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);
    } else if (ctrl->fsm_state == MASTER_FSM_FAULT) {
        /* Blink at 5 Hz on CAN fault */
        const GPIO_PinState pin = ((now_ms / 100U) % 2U == 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET;
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, pin);
    } else {
        /* Active-low LED ON when system is operational */
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
    }
}

/* -------------------------------------------------------------------------- */
/* Interrupt Callbacks (strictly non-blocking)                                */
/* -------------------------------------------------------------------------- */

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *can_handle)
{
    CAN_RxHeaderTypeDef rx_header = {0};
    uint8_t rx_data[8] = {0};

    if (HAL_CAN_GetRxMessage(can_handle, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK) {
        const uint8_t next_head = (uint8_t)((s_can_head + 1U) & (MASTER_CAN_RX_RING_SIZE - 1U));
        if (next_head != s_can_tail) {
            s_can_ring[s_can_head].std_id = (uint16_t)rx_header.StdId;
            s_can_ring[s_can_head].dlc    = (uint8_t)rx_header.DLC;
            (void)memcpy(s_can_ring[s_can_head].data, rx_data, sizeof(rx_data));
            s_can_head = next_head;
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *uart_handle)
{
    if (uart_handle->Instance == USART1) {
        const uint8_t byte      = s_uart_rx_byte;
        const uint8_t next_head = (uint8_t)((s_uart_head + 1U) & (MASTER_UART_RX_RING_SIZE - 1U));
        if (next_head != s_uart_tail) {
            s_uart_ring[s_uart_head] = byte;
            s_uart_head = next_head;
        }
        (void)HAL_UART_Receive_IT(&huart1, &s_uart_rx_byte, 1U);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart_handle)
{
    if (uart_handle->Instance == USART1) {
        __HAL_UART_CLEAR_OREFLAG(uart_handle);
        __HAL_UART_CLEAR_NEFLAG(uart_handle);
        __HAL_UART_CLEAR_FEFLAG(uart_handle);
        __HAL_UART_CLEAR_PEFLAG(uart_handle);
        (void)HAL_UART_Receive_IT(&huart1, &s_uart_rx_byte, 1U);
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
    MX_USART1_UART_Init();

    if (HAL_CAN_Start(&hcan) != HAL_OK) {
        Error_Handler();
    }
    if (HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK) {
        Error_Handler();
    }

    celluveyor_uart_parser_init(&s_uart_parser);
    master_controller_init(&s_master_ctrl, hal_can_send_adapter, NULL);

    /* Arm byte-by-byte interrupt-driven UART reception */
    (void)HAL_UART_Receive_IT(&huart1, &s_uart_rx_byte, 1U);

    while (1) {
        const uint32_t now_ms = HAL_GetTick();

        /* 1. Drain CAN RX ring buffer */
        while (s_can_tail != s_can_head) {
            const CanMessage rx_msg = s_can_ring[s_can_tail];
            s_can_tail = (uint8_t)((s_can_tail + 1U) & (MASTER_CAN_RX_RING_SIZE - 1U));
            master_controller_on_can_rx(&s_master_ctrl, &rx_msg);
        }

        /* 2. Drain UART RX ring buffer into streaming CRC-8 parser */
        while (s_uart_tail != s_uart_head) {
            const uint8_t rx_byte = s_uart_ring[s_uart_tail];
            s_uart_tail = (uint8_t)((s_uart_tail + 1U) & (MASTER_UART_RX_RING_SIZE - 1U));

            UartCommandFrame cmd;
            if (celluveyor_uart_parser_feed(&s_uart_parser, rx_byte, &cmd)) {
                master_controller_on_uart_cmd(&s_master_ctrl, &cmd, now_ms);
            }
        }

        /* 3. Advance non-blocking CAN transaction queue and FSM */
        master_controller_tick(&s_master_ctrl, now_ms);

        /* 4. Update diagnostic LED */
        update_status_led(&s_master_ctrl, now_ms);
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

    /* Hardware filter: accept only Slave responses (0x502 Register ACK, 0x505 Cmd ACK) */
    CAN_FilterTypeDef filter = {0};
    filter.FilterActivation     = CAN_FILTER_ENABLE;
    filter.FilterBank           = 0;
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterMode           = CAN_FILTERMODE_IDLIST;
    filter.FilterScale          = CAN_FILTERSCALE_16BIT;
    filter.FilterIdHigh         = (uint32_t)(CELLUVEYOR_CAN_ID_REGISTER_ACK << 5U);
    filter.FilterIdLow          = (uint32_t)(CELLUVEYOR_CAN_ID_CMD_ACK << 5U);
    filter.FilterMaskIdHigh     = (uint32_t)(CELLUVEYOR_CAN_ID_REGISTER_ACK << 5U);
    filter.FilterMaskIdLow      = (uint32_t)(CELLUVEYOR_CAN_ID_CMD_ACK << 5U);
    filter.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(&hcan, &filter) != HAL_OK) {
        Error_Handler();
    }
}

static void MX_USART1_UART_Init(void)
{
    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = 115200;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart1) != HAL_OK) {
        Error_Handler();
    }
}

static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_SET);

    GPIO_InitStruct.Pin   = GPIO_PIN_13;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
}

void Error_Handler(void)
{
    __disable_irq();
    while (1) {
    }
}
