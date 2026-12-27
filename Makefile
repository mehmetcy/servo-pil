# make: firmware | make flash: program the board | make test: host tests | make clean
CROSS  ?= arm-none-eabi-
HOSTCC ?= gcc
PYTHON ?= python
OPENOCD ?= "$(subst \,/,$(USERPROFILE))/.platformio/packages/tool-openocd/bin/openocd"

PORTABLE := src/crc16.c src/frame.c src/control.c src/control_q15.c src/app.c
FW_SRC   := src/main.c src/board.c src/tick.c src/uart.c $(PORTABLE)
STARTUP  := third_party/cmsis/startup_stm32f070xb.s
LDSCRIPT := linker/stm32f070rb.ld
HEADERS  := $(wildcard src/*.h)

WARN    := -std=c11 -Wall -Wextra -Wconversion -Wshadow -Werror
CPU     := -mcpu=cortex-m0 -mthumb
CFLAGS  := $(CPU) $(WARN) -O2 -g3 -ffunction-sections -fdata-sections \
           -DSTM32F070xB -Isrc -isystem third_party/cmsis
LDFLAGS := $(CPU) -T$(LDSCRIPT) --specs=nano.specs --specs=nosys.specs \
           -Wl,--gc-sections -Wl,-Map=build/servo.map

ifeq ($(wildcard build),)
$(shell mkdir build)
endif

all: build/servo.bin

build/servo.elf: $(FW_SRC) $(STARTUP) $(HEADERS) $(LDSCRIPT) Makefile
	$(CROSS)gcc $(CFLAGS) $(LDFLAGS) $(FW_SRC) $(STARTUP) -o $@
	$(CROSS)size $@

build/servo.bin: build/servo.elf
	$(CROSS)objcopy -O binary $< $@

flash: build/servo.bin
	$(OPENOCD) -f interface/stlink.cfg -f target/stm32f0x.cfg -c "program $< 0x08000000 verify reset exit"

test:
	$(HOSTCC) $(WARN) -O1 -Isrc tests/test_main.c $(PORTABLE) -o build/unit_tests.exe
	./build/unit_tests.exe
	$(HOSTCC) $(WARN) -O2 -Isrc tests/compare_q15.c src/control.c src/control_q15.c -lm -o build/compare_q15.exe
	./build/compare_q15.exe
	$(PYTHON) tools/servo_link.py selftest

clean:
	$(PYTHON) -c "import shutil; shutil.rmtree('build', ignore_errors=True)"

.PHONY: all flash test clean
