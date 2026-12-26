# STM32F103C8T6 Fixed-Point DSP HIL Firmware Makefile

TARGET      := stm32-dsp-filter
BUILD_DIR   := build

TOOLCHAIN_BIN ?=
CC      := $(TOOLCHAIN_BIN)arm-none-eabi-gcc
AS      := $(TOOLCHAIN_BIN)arm-none-eabi-gcc -x assembler-with-cpp
OBJCOPY := $(TOOLCHAIN_BIN)arm-none-eabi-objcopy
SIZE    := $(TOOLCHAIN_BIN)arm-none-eabi-size

PYOCD        ?= pyocd
PYOCD_TARGET ?= stm32f103c8
PYOCD_PACK   ?=
PYOCD_FLAGS  := $(if $(PYOCD_PACK),--pack $(PYOCD_PACK),)

CPU     := -mcpu=cortex-m3 -mthumb
DEFS    := -DSTM32F10X_MD -DUSE_STDPERIPH_DRIVER -DHSE_VALUE=8000000 -DDISABLEFLOAT16

INCLUDES := \
	-Iinc \
	-Ilib/CMSIS/CoreSupport \
	-Ilib/CMSIS/DeviceSupport \
	-Ilib/CMSIS_DSP/Include \
	-Ilib/STM32F10x_StdPeriph_Driver/inc

C_SOURCES := \
	src/main.c \
	src/stm32f10x_it.c \
	src/syscalls.c \
	src/dsp_protocol.c \
	src/dsp_kernels.c \
	src/oled_i2c.c \
	lib/CMSIS_DSP/Source/FilteringFunctions/arm_biquad_cascade_df1_init_q31.c \
	lib/CMSIS_DSP/Source/FilteringFunctions/arm_biquad_cascade_df1_q31.c \
	lib/CMSIS_DSP/Source/FilteringFunctions/arm_fir_init_q15.c \
	lib/CMSIS_DSP/Source/FilteringFunctions/arm_fir_fast_q15.c \
	lib/CMSIS/CoreSupport/core_cm3.c \
	lib/CMSIS/DeviceSupport/system_stm32f10x.c \
	lib/STM32F10x_StdPeriph_Driver/src/misc.c \
	lib/STM32F10x_StdPeriph_Driver/src/stm32f10x_dma.c \
	lib/STM32F10x_StdPeriph_Driver/src/stm32f10x_gpio.c \
	lib/STM32F10x_StdPeriph_Driver/src/stm32f10x_rcc.c \
	lib/STM32F10x_StdPeriph_Driver/src/stm32f10x_usart.c

ASM_SOURCES := \
	lib/CMSIS/DeviceSupport/startup/startup_stm32f10x_md.s

CFLAGS  := $(CPU) $(DEFS) $(INCLUDES) -O2 -g3 -Wall -Wextra -Werror -fdata-sections -ffunction-sections -std=c11
ASFLAGS := $(CPU) -g3 -fdata-sections -ffunction-sections

LDSCRIPT := linker/STM32F103C8Tx_FLASH.ld
LDFLAGS  := $(CPU) -specs=nano.specs -specs=nosys.specs -T$(LDSCRIPT) \
            -Wl,-Map=$(BUILD_DIR)/$(TARGET).map,--cref -Wl,--gc-sections -Wl,--print-memory-usage -Wl,--no-warn-rwx-segments

OBJECTS := $(addprefix $(BUILD_DIR)/,$(C_SOURCES:.c=.o))
OBJECTS += $(addprefix $(BUILD_DIR)/,$(ASM_SOURCES:.s=.o))

.PHONY: all clean flash size

all: $(BUILD_DIR)/$(TARGET).elf $(BUILD_DIR)/$(TARGET).hex $(BUILD_DIR)/$(TARGET).bin size

$(BUILD_DIR)/%.o: %.c Makefile
	@mkdir -p $(dir $@)
	$(CC) -c $(CFLAGS) $< -o $@

$(BUILD_DIR)/%.o: %.s Makefile
	@mkdir -p $(dir $@)
	$(AS) -c $(ASFLAGS) $< -o $@

$(BUILD_DIR)/$(TARGET).elf: $(OBJECTS) $(LDSCRIPT)
	$(CC) $(OBJECTS) $(LDFLAGS) -o $@

$(BUILD_DIR)/$(TARGET).hex: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O ihex $< $@

$(BUILD_DIR)/$(TARGET).bin: $(BUILD_DIR)/$(TARGET).elf
	$(OBJCOPY) -O binary -S $< $@

size: $(BUILD_DIR)/$(TARGET).elf
	$(SIZE) $<

flash: $(BUILD_DIR)/$(TARGET).hex
	$(PYOCD) flash $(PYOCD_FLAGS) -t $(PYOCD_TARGET) $<

clean:
	rm -rf $(BUILD_DIR)
