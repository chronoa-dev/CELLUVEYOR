################################################################################
# STM32F103C8Tx Slave Cell Controller Firmware Makefile (Cross-Platform ARM-GCC)
#
# Usage:
#   make SLAVE_ID=1            -> builds build/node_1/celluveyor_slave_node1.{elf,hex,bin}
#   make all-nodes             -> builds all 10 hexagonal cell binaries (IDs 1..10)
#   make SLAVE_ID=3 flash      -> flashes node 3 via ST-Link SWD
################################################################################

SLAVE_ID  ?= 1
TARGET     = celluveyor_slave_node$(SLAVE_ID)
DEBUG     ?= 0
OPT       ?= -O2
BUILD_ROOT = build
BUILD_DIR  = $(BUILD_ROOT)/node_$(SLAVE_ID)

ifeq ($(OS),Windows_NT)
  MKDIR = cmd /c if not exist "$(subst /,\,$(1))" mkdir "$(subst /,\,$(1))"
  RMDIR = cmd /c if exist "$(subst /,\,$(1))" rmdir /s /q "$(subst /,\,$(1))"
else
  MKDIR = mkdir -p $(1)
  RMDIR = rm -rf $(1)
endif

APP_SOURCES = \
../common/src/celluveyor_can_protocol.c \
App/src/omni_kinematics.c \
App/src/pid_controller.c \
App/src/motor_driver.c \
App/src/slave_controller.c \
Core/Src/main.c

HAL_SOURCES = \
Core/Src/stm32f1xx_it.c \
Core/Src/stm32f1xx_hal_msp.c \
Core/Src/system_stm32f1xx.c \
../drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio_ex.c \
../drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_can.c \
../drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal.c \
../drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc.c \
../drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_rcc_ex.c \
../drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_gpio.c \
../drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_dma.c \
../drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_cortex.c \
../drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_pwr.c \
../drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_flash.c \
../drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_flash_ex.c \
../drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_exti.c \
../drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim.c \
../drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_tim_ex.c

ASM_SOURCES = startup_stm32f103c8tx.s

PREFIX = arm-none-eabi-
CC     = $(PREFIX)gcc
AS     = $(PREFIX)gcc -x assembler-with-cpp
CP     = $(PREFIX)objcopy
SZ     = $(PREFIX)size

MCU    = -mcpu=cortex-m3 -mthumb

C_DEFS = \
-DUSE_HAL_DRIVER \
-DSTM32F103xB \
-DSLAVE_NODE_ID=$(SLAVE_ID)U

C_INCLUDES = \
-I../common/include \
-IApp/include \
-ICore/Inc \
-I../drivers/STM32F1xx_HAL_Driver/Inc \
-I../drivers/STM32F1xx_HAL_Driver/Inc/Legacy \
-I../drivers/CMSIS/Device/ST/STM32F1xx/Include \
-I../drivers/CMSIS/Include

BASE_FLAGS = $(MCU) $(C_DEFS) $(C_INCLUDES) $(OPT) -std=c11 -fdata-sections -ffunction-sections
ifeq ($(DEBUG), 1)
BASE_FLAGS += -g -gdwarf-2
endif
BASE_FLAGS += -MMD -MP -MF"$(@:%.o=%.d)"

APP_CFLAGS = $(BASE_FLAGS) -Wall -Wextra -Werror
HAL_CFLAGS = $(BASE_FLAGS) -Wall

LDSCRIPT = STM32F103C8Tx_FLASH.ld
LDFLAGS  = $(MCU) -specs=nano.specs -T$(LDSCRIPT) -lc -lm -lnosys -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections

APP_OBJS = $(addprefix $(BUILD_DIR)/,$(notdir $(APP_SOURCES:.c=.o)))
HAL_OBJS = $(addprefix $(BUILD_DIR)/,$(notdir $(HAL_SOURCES:.c=.o)))
ASM_OBJS = $(addprefix $(BUILD_DIR)/,$(notdir $(ASM_SOURCES:.s=.o)))
OBJECTS  = $(APP_OBJS) $(HAL_OBJS) $(ASM_OBJS)

vpath %.c $(sort $(dir $(APP_SOURCES) $(HAL_SOURCES)))
vpath %.s $(sort $(dir $(ASM_SOURCES)))

.PHONY: all all-nodes clean flash

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex $(BUILD_DIR)/$(TARGET).bin

all-nodes:
	$(MAKE) -j4 SLAVE_ID=1 all
	$(MAKE) -j4 SLAVE_ID=2 all
	$(MAKE) -j4 SLAVE_ID=3 all
	$(MAKE) -j4 SLAVE_ID=4 all
	$(MAKE) -j4 SLAVE_ID=5 all
	$(MAKE) -j4 SLAVE_ID=6 all
	$(MAKE) -j4 SLAVE_ID=7 all
	$(MAKE) -j4 SLAVE_ID=8 all
	$(MAKE) -j4 SLAVE_ID=9 all
	$(MAKE) -j4 SLAVE_ID=10 all

$(APP_OBJS): $(BUILD_DIR)/%.o: %.c Makefile | $(BUILD_DIR)
	$(CC) -c $(APP_CFLAGS) $< -o $@

$(HAL_OBJS): $(BUILD_DIR)/%.o: %.c Makefile | $(BUILD_DIR)
	$(CC) -c $(HAL_CFLAGS) $< -o $@

$(ASM_OBJS): $(BUILD_DIR)/%.o: %.s Makefile | $(BUILD_DIR)
	$(AS) -c $(HAL_CFLAGS) $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) Makefile
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@
	$(SZ) $@

$(BUILD_DIR)/%.hex: $(BUILD_DIR)/%.elf | $(BUILD_DIR)
	$(CP) -O ihex $< $@

$(BUILD_DIR)/%.bin: $(BUILD_DIR)/%.elf | $(BUILD_DIR)
	$(CP) -O binary -S $< $@

$(BUILD_DIR):
	$(call MKDIR,$(BUILD_DIR))

clean:
	$(call RMDIR,$(BUILD_ROOT))

STM32_PROG ?= "C:/Program Files/STMicroelectronics/STM32Cube/STM32CubeProgrammer/bin/STM32_Programmer_CLI.exe"

flash: $(BUILD_DIR)/$(TARGET).bin
	$(STM32_PROG) -c port=SWD -w $(BUILD_DIR)/$(TARGET).bin 0x08000000 -v -rst

-include $(wildcard $(BUILD_DIR)/*.d)
