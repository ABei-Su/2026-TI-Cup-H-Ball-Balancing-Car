MSPM0_SDK_INSTALL_DIR ?= E:/ee/ti/mspm0_sdk_2_02_00_05
TICLANG_ARMCOMPILER ?= E:/ee/ccs/ccs/tools/compiler/ti-cgt-armllvm_5.1.1.LTS
SYSCONFIG_TOOL ?= E:/ee/ti/sysconfig/sysconfig_cli.bat

CC := $(TICLANG_ARMCOMPILER)/bin/tiarmclang.exe
LD := $(CC)
OBJCOPY := $(TICLANG_ARMCOMPILER)/bin/tiarmobjcopy.exe
SIZE := $(TICLANG_ARMCOMPILER)/bin/tiarmsize.exe
NAME := MSPM0G3507_ICM42688_UART_TEST
BUILD_DIR := build/obj
GENERATED_DIR := build/generated
BUILD_DIR_WIN := build\obj
GENERATED_DIR_WIN := build\generated

SOURCES := main.c \
    app/app.c \
    drivers/icm42688.c \
    platform/uart_console.c \
    platform/delay.c \
    system/interrupt_handlers.c \
    $(GENERATED_DIR)/ti_msp_dl_config.c \
    $(MSPM0_SDK_INSTALL_DIR)/examples/nortos/LP_MSPM0G3507/drivers/uart_echo/ticlang/startup_mspm0g3507_ticlang.c

OBJECTS := $(addprefix $(BUILD_DIR)/,$(notdir $(SOURCES:.c=.obj)))
VPATH := . app drivers platform system $(GENERATED_DIR) \
    $(MSPM0_SDK_INSTALL_DIR)/examples/nortos/LP_MSPM0G3507/drivers/uart_echo/ticlang

CFLAGS := -I. -I$(GENERATED_DIR) \
    -I$(MSPM0_SDK_INSTALL_DIR)/source/third_party/CMSIS/Core/Include \
    -I$(MSPM0_SDK_INSTALL_DIR)/source \
    -D__MSPM0G3507__ -O2 -gdwarf-3 -mcpu=cortex-m0plus -march=thumbv6m \
    -mfloat-abi=soft -mthumb -Wall -Wextra -Werror \
    -Wno-unused-parameter -Wno-unused-but-set-variable

LFLAGS := -Wl,-u,_c_int00 $(GENERATED_DIR)/device_linker.cmd \
    -L$(MSPM0_SDK_INSTALL_DIR)/source \
    -L$(TICLANG_ARMCOMPILER)/lib \
    -l$(MSPM0_SDK_INSTALL_DIR)/source/ti/driverlib/lib/ticlang/m0p/mspm0g1x0x_g3x0x/driverlib.a \
    -llibc.a -Wl,-m,build/$(NAME).map -Wl,--rom_model -Wl,--warn_sections

.PHONY: all clean sysconfig size

all: build/$(NAME).out build/$(NAME).hex size

sysconfig: $(GENERATED_DIR)/ti_msp_dl_config.c

$(GENERATED_DIR)/ti_msp_dl_config.c: icm42688_uart_test.syscfg
	@ if not exist $(GENERATED_DIR_WIN) mkdir $(GENERATED_DIR_WIN)
	@ cmd /c call $(SYSCONFIG_TOOL) --product $(MSPM0_SDK_INSTALL_DIR)/.metadata/product.json --compiler ticlang --script $< --output $(GENERATED_DIR)

$(GENERATED_DIR)/ti_msp_dl_config.h: $(GENERATED_DIR)/ti_msp_dl_config.c

$(BUILD_DIR):
	@ if not exist $(BUILD_DIR_WIN) mkdir $(BUILD_DIR_WIN)

$(BUILD_DIR)/%.obj: %.c $(GENERATED_DIR)/ti_msp_dl_config.h | $(BUILD_DIR)
	@ echo Building $<
	@ $(CC) $(CFLAGS) -c $< -o $@

build/$(NAME).out: $(OBJECTS)
	@ echo Linking $@
	@ $(LD) $(OBJECTS) $(LFLAGS) -o $@

build/$(NAME).hex: build/$(NAME).out
	@ echo Generating $@
	@ $(OBJCOPY) -O ihex $< $@

size: build/$(NAME).out
	@ $(SIZE) $<

clean:
	@ if exist build rmdir /S /Q build
