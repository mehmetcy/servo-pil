# Servo PIL

Groundwork for a servo controller on the STM32 Nucleo-F070RB: a 1 kHz control tick, a CRC-protected UART protocol and a PC test tool. Requirements: [docs/requirements.md](docs/requirements.md)

## What you need

- Nucleo-F070RB and a USB cable
- `arm-none-eabi-gcc`, `gcc`, `make`
- Python 3 and `pyserial`
- OpenOCD: `pio pkg install -g -t platformio/tool-openocd` (if it is elsewhere: `make flash OPENOCD=path`)

## Usage

1. Build: `make`
2. Run the PC tests: `make test`
3. Plug in the board and program it: `make flash`. The green LED blinks once per second.
4. Verify the board: `python tools/servo_link.py check`

For a quick look at the board: `python tools/servo_link.py status`. If the port is not found, add `--port COMx`.
