TARGET := VL53L0X_Quad
BUILD_DIR := build

CC := arm-none-eabi-gcc
OBJCOPY := arm-none-eabi-objcopy
SIZE := arm-none-eabi-size

CPU := -mcpu=cortex-m3 -mthumb
DEFS := -DSTM32F10X_MD -DUSE_STDPERIPH_DRIVER
INCS := -IApp -IDrivers/CMSIS -IDrivers/StdPeriph -IDrivers/VL53L0X

CFLAGS := $(CPU) $(DEFS) $(INCS) -Os -ffunction-sections -fdata-sections \
          -Wall -Wextra -Wno-unused-parameter -std=gnu11 -g
ASFLAGS := $(CPU) -x assembler-with-cpp -g
LDFLAGS := $(CPU) -TSTM32F103C8Tx_FLASH.ld --specs=nano.specs --specs=nosys.specs \
           -Wl,--gc-sections,-Map=$(BUILD_DIR)/$(TARGET).map

C_SRCS := \
  App/main.c \
  App/board.c \
  App/frame.c \
  App/vl53l0x_platform.c \
  Drivers/CMSIS/core_cm3.c \
  Drivers/CMSIS/system_stm32f10x.c \
  Drivers/StdPeriph/misc.c \
  Drivers/StdPeriph/stm32f10x_exti.c \
  Drivers/StdPeriph/stm32f10x_gpio.c \
  Drivers/StdPeriph/stm32f10x_i2c.c \
  Drivers/StdPeriph/stm32f10x_rcc.c \
  Drivers/StdPeriph/stm32f10x_usart.c \
  Drivers/VL53L0X/vl53l0x_api.c \
  Drivers/VL53L0X/vl53l0x_api_calibration.c \
  Drivers/VL53L0X/vl53l0x_api_core.c \
  Drivers/VL53L0X/vl53l0x_api_ranging.c \
  Drivers/VL53L0X/vl53l0x_api_strings.c

ASM_SRCS := Drivers/CMSIS/startup_stm32f10x_md.s

OBJS := $(addprefix $(BUILD_DIR)/,$(C_SRCS:.c=.o) $(ASM_SRCS:.s=.o))

.PHONY: all release clean flash flash-openocd flash-uart

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).bin $(BUILD_DIR)/$(TARGET).hex

release: all
	@mkdir -p release
	cp -f $(BUILD_DIR)/$(TARGET).bin $(BUILD_DIR)/$(TARGET).hex release/
	@echo "Release updated: release/$(TARGET).bin & release/$(TARGET).hex"

$(BUILD_DIR)/%.o: %.c
	@mkdir -p $(dir $@)
	$(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/%.o: %.s
	@mkdir -p $(dir $@)
	$(CC) $(ASFLAGS) -c $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJS) STM32F103C8Tx_FLASH.ld
	$(CC) $(OBJS) $(LDFLAGS) -o $@
	$(SIZE) $@

$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O binary $< $@

$(BUILD_DIR)/$(TARGET).hex: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

flash: release
	st-flash --reset write release/$(TARGET).bin 0x08000000

flash-openocd: release
	openocd -f interface/stlink.cfg -f target/stm32f1x.cfg \
	  -c "program release/$(TARGET).hex verify reset exit"

flash-uart: release
	stm32flash -w release/$(TARGET).bin -v -g 0x0 $${PORT:-/dev/ttyUSB0}

clean:
	rm -rf $(BUILD_DIR)
