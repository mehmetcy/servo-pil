# Servo PIL

Processor-in-the-loop test of a servo controller: the controller runs on an STM32 Nucleo-F070RB and the DC motor model runs in MATLAB. Requirements: [docs/requirements.md](docs/requirements.md)

## What you need

- Nucleo-F070RB and a USB cable
- `arm-none-eabi-gcc`, `gcc`, `make`
- Python 3 and `pyserial`
- MATLAB with Control System Toolbox; Simulink only for `build_simulink_model`
- OpenOCD: `pio pkg install -g -t platformio/tool-openocd` (if it is elsewhere: `make flash OPENOCD=path`)

## Usage

1. Build: `make`
2. Run the PC tests: `make test`
3. Plug in the board and program it: `make flash`. The green LED blinks once per second.
4. Verify the board: `python tools/servo_link.py check`. Compare the float and Q15 controllers: `python tools/servo_link.py timing`

5. In MATLAB, from the project folder:

```matlab
addpath matlab
motor_analysis          % motor model and stability margins, no board needed
build_simulink_model    % same motor in Simulink, saved as build/servo_motor.slx
pid_design              % P, PI and PID compared in simulation, no board needed
run_pil("COM10")        % closed loop with the board and a live plot, use your own port
run_pil("COM10", "q15") % same test with the fixed-point controller
```

![PIL result](docs/images/pil_result.png)

For a quick look at the board: `python tools/servo_link.py status`. If the port is not found, add `--port COMx`.
