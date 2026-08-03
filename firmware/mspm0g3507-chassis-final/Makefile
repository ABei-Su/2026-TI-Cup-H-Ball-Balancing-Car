MSPM0_SDK_INSTALL_DIR ?= ../ti/mspm0_sdk_2_02_00_05
TICLANG_ARMCOMPILER ?= ../ccs/ccs/tools/compiler/ti-cgt-armllvm_5.1.1.LTS
SYSCONFIG_TOOL ?= ../ti/sysconfig/sysconfig_cli.bat

CC := $(TICLANG_ARMCOMPILER)/bin/tiarmclang
LD := $(CC)
NAME := MSPM0G3507_H_TRACK_MG513X_ICM42688
BUILD_DIR := ../.standalone_build/MSPM0G3507_H_TRACK_MG513X_ICM42688/obj
GENERATED_DIR := ../.standalone_build/MSPM0G3507_H_TRACK_MG513X_ICM42688/generated
BUILD_DIR_WIN := ..\.standalone_build\MSPM0G3507_H_TRACK_MG513X_ICM42688\obj
GENERATED_DIR_WIN := ..\.standalone_build\MSPM0G3507_H_TRACK_MG513X_ICM42688\generated

SOURCES := main.c \
    app/app.c \
    common/log.c \
    common/ring_buffer.c \
    diagnostics/robot_log.c \
    platform/log_uart_backend.c \
    drivers/motor_driver.c \
    drivers/encoder.c \
    drivers/yahboom_ir8_sensor.c \
    drivers/icm42688.c \
    drivers/oled_ssd1306.c \
    control/speed_pi.c \
    control/motion_controller.c \
    control/line_controller.c \
    control/yaw_controller.c \
    system/control_loop.c \
    system/interrupt_handlers.c \
    $(GENERATED_DIR)/ti_msp_dl_config.c \
    $(MSPM0_SDK_INSTALL_DIR)/examples/nortos/LP_MSPM0G3507/drivers/uart_echo/ticlang/startup_mspm0g3507_ticlang.c

OBJECTS := $(addprefix $(BUILD_DIR)/,$(notdir $(SOURCES:.c=.obj)))
VPATH := . app common diagnostics platform drivers control system \
    $(GENERATED_DIR) \
    $(MSPM0_SDK_INSTALL_DIR)/examples/nortos/LP_MSPM0G3507/drivers/uart_echo/ticlang

CFLAGS := -I. -I$(GENERATED_DIR) \
    -I$(MSPM0_SDK_INSTALL_DIR)/source/third_party/CMSIS/Core/Include \
    -I$(MSPM0_SDK_INSTALL_DIR)/source \
    -D__MSPM0G3507__ -O2 -gdwarf-3 -mcpu=cortex-m0plus -march=thumbv6m \
    -mfloat-abi=soft -mthumb -Wall -Wextra -Wno-unused-parameter -Wno-unused-but-set-variable
CFLAGS += $(EXTRA_CFLAGS)

LFLAGS := -Wl,-u,_c_int00 $(GENERATED_DIR)/device_linker.cmd \
    -L$(MSPM0_SDK_INSTALL_DIR)/source \
    -L$(TICLANG_ARMCOMPILER)/lib \
    -l$(MSPM0_SDK_INSTALL_DIR)/source/ti/driverlib/lib/ticlang/m0p/mspm0g1x0x_g3x0x/driverlib.a \
    -llibc.a -Wl,-m,$(BUILD_DIR)/$(NAME).map -Wl,--rom_model -Wl,--warn_sections

.PHONY: all clean sysconfig

all: sysconfig $(BUILD_DIR)/$(NAME).out

sysconfig: $(GENERATED_DIR)/ti_msp_dl_config.c

$(GENERATED_DIR)/ti_msp_dl_config.c: line_follower.syscfg
	@ if not exist $(GENERATED_DIR_WIN) mkdir $(GENERATED_DIR_WIN)
	@ cmd /c call $(SYSCONFIG_TOOL) --product $(MSPM0_SDK_INSTALL_DIR)/.metadata/product.json --compiler ticlang --script $< --output $(GENERATED_DIR)

$(GENERATED_DIR)/ti_msp_dl_config.h: $(GENERATED_DIR)/ti_msp_dl_config.c

$(BUILD_DIR):
	@ if not exist $(BUILD_DIR_WIN) mkdir $(BUILD_DIR_WIN)

$(BUILD_DIR)/%.obj: %.c $(GENERATED_DIR)/ti_msp_dl_config.h | $(BUILD_DIR)
	@ echo Building $<
	@ $(CC) $(CFLAGS) -c $< -o $@

$(BUILD_DIR)/$(NAME).out: $(OBJECTS)
	@ echo Linking $@
	@ $(LD) $(OBJECTS) $(LFLAGS) -o $@

clean:
	@ if exist $(BUILD_DIR_WIN) rmdir /S /Q $(BUILD_DIR_WIN)
	@ if exist $(GENERATED_DIR_WIN) rmdir /S /Q $(GENERATED_DIR_WIN)
