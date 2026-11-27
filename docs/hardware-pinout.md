# STM32F103C8T6 Hardware Pinout & Timing Budget

## 1. Clock Tree (Master & Slave)

| Clock Domain | Configuration | Frequency |
| :--- | :--- | :---: |
| External Crystal (`HSE`) | 8 MHz quartz resonator | `8 MHz` |
| System Clock (`SYSCLK`) | `HSE × PLL_MUL9` | `72 MHz` |
| Core & Bus Clocks (`HCLK`, `PCLK1`, `PCLK2`) | `SYSCLK / 2` (`AHB_DIV2`, `APB1_DIV1`, `APB2_DIV1`) | `36 MHz` |
| CAN1 Bit Timing | `Prescaler = 8`, `SJW = 1 TQ`, `BS1 = 4 TQ`, `BS2 = 4 TQ` | `500 kbps` |
| TIM1 PWM Carrier (Slave) | `Prescaler = 0`, `ARR = 1799` @ `36 MHz` | `20.0 kHz` |
| Control Loop Tick (Slave) | `SysTick` (`HAL_GetTick()`) scheduler | `100 Hz` (`10 ms`) |

---

## 2. Master MCU Pinout (`firmware/master/`)

| STM32 Pin | Peripheral / Signal | Function |
| :--- | :--- | :--- |
| `PA9` | `USART1_TX` | UART transmit to USB-UART bridge (115200 8N1) |
| `PA10` | `USART1_RX` | UART receive from Host PC (pull-up, RX interrupt) |
| `PA11` | `CAN_RX` | CAN transceiver RXD (pull-up, FIFO0 interrupt) |
| `PA12` | `CAN_TX` | CAN transceiver TXD (alternate push-pull) |
| `PC13` | `GPIO_Output` | Active-low status LED (OFF: registering, ON: ready, 5 Hz blink: CAN fault) |
| `PA13` / `PA14` | `SWDIO` / `SWCLK` | ST-Link SWD debug & flashing interface |

---

## 3. Slave MCU Pinout (`firmware/slave/`)

| Motor Axis | PWM Output (TIM1 @ 20 kHz) | Direction IN1 | Direction IN2 | Quadrature Encoder (x4 TI12) |
| :--- | :--- | :---: | :---: | :--- |
| **Motor 0** | `PA10` (`TIM1_CH3`) | `PB4` | `PB3` | `TIM2`: `PA0` (CH1), `PA1` (CH2) |
| **Motor 1** | `PA8` (`TIM1_CH1`) | `PA3` | `PA2` | `TIM3`: `PA6` (CH1), `PA7` (CH2) |
| **Motor 2** | `PA9` (`TIM1_CH2`) | `PA4` | `PA5` | `TIM4`: `PB6` (CH1), `PB7` (CH2) |

| Shared Signal | STM32 Pin | Function |
| :--- | :--- | :--- |
| CAN Bus | `PA11` (`CAN_RX`), `PA12` (`CAN_TX`) | 500 kbps shared fieldbus |
| Status LED | `PC13` (`GPIO_Output`) | Active-low LED (ON once registered with Master) |
| Debug / Flash | `PA13` (`SWDIO`), `PA14` (`SWCLK`) | ST-Link SWD interface |

---

## 4. Measured Memory Footprint (`arm-none-eabi-gcc -O2`)

| Firmware Target | Flash (`text + data`) | RAM (`data + bss`) | STM32F103C8 Utilization (64 KB / 20 KB) |
| :--- | :---: | :---: | :---: |
| **Master** (`celluveyor_master.elf`) | `10,116 B` (~9.9 KB) | `2,616 B` (~2.6 KB) | `15.4% Flash / 12.8% RAM` |
| **Slave** (`celluveyor_slave_nodeN.elf`) | `16,780 B` (~16.4 KB) | `2,560 B` (~2.5 KB) | `25.6% Flash / 12.5% RAM` |
