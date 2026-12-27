# Servo actuator controller: requirements

System: a DC motor servo that drives a UAV control surface. The controller runs on an STM32F070RB and the motor model runs on a PC (PIL).

Version 0.3. Numbers marked **Proposed** still need an engineering decision. The motor parameters in `matlab/servo_params.m` are assumptions, not measurements.

Verification methods: **T** unit test (PC), **H** board test, **S** simulation, **P** PIL test.

## Control performance

Status is for the PID controller with anti-windup that runs on the board. The load torque in PIL is 0.5 N·m at the surface.

| ID | Requirement | Method | Status |
|---|---|---|---|
| SRV-001 | Overshoot shall not exceed 5% for a 10° step command. | S, P | Pass: 1.9% (`run_pil`) |
| SRV-002 | The output shall settle within ±2% of a 10° step command in at most 0.2 s. | S, P | Pass: 60 ms (`run_pil`) |
| SRV-003 | Steady-state error shall not exceed 0.1° for a constant command under a constant load torque. *(Proposed)* | S, P | Pass: 0.03° measured 250 ms after the load (`run_pil`). The earlier P controller failed with 0.36° |
| SRV-004 | The controller output shall never exceed ±12 V. | T, S, P | Pass (`test_control_limits`, `run_pil`) |
| SRV-005 | The phase margin shall stay at or above 45° when each motor parameter varies by ±20%. *(Proposed)* | S | Pass: 59.1° with one parameter off at a time, including 1.5 ms delay (`pid_design`) |
| SRV-006 | For the same input sequence, the difference between the board output and the PC reference output shall not exceed 0.01% of the voltage limit for float and 0.5% for Q15. *(Proposed)* | P | Float: pass, no difference in 500 steps (`run_pil`). Q15 on the PC (`compare_q15`): 0.6 mV from the arithmetic; rounding the inputs adds a difference that grows with the length of the run, 30 mV in 500 steps and 105 mV (over the 60 mV limit) in 10,000 noisy steps. Q15 on the board: pass, 31 mV in the 500-step test (`run_pil`) |

## Timing and communication

| ID | Requirement | Method | Verified by |
|---|---|---|---|
| SRV-010 | The control tick shall run at 1 kHz ±0.5%. | H | `servo_link.py check` |
| SRV-011 | The difference between the largest and smallest interrupt latency (jitter) shall not exceed 5 µs under UART traffic. *(Proposed)* | H | `servo_link.py check` |
| SRV-012 | The tick interrupt shall take at most 500 µs and no period shall be missed. *(Proposed)* | H | `servo_link.py check`: 66 µs at most with the float PID inside, 4.6 µs with the Q15 PID (`servo_link.py timing`) |
| SRV-013 | A frame with a wrong CRC shall not be processed or answered, and shall be counted. | T, H | `test_single_bit_errors`, `servo_link.py check` |
| SRV-014 | After a corrupted or truncated frame, the first valid frame that follows 20 ms of silence shall be accepted. | T, H | `test_truncated_frame`, `servo_link.py check` |
| SRV-015 | The response to every valid request shall reach the PC within 50 ms. | H | `servo_link.py check` |
| SRV-016 | A request with a correct CRC but an unknown type or wrong length shall be answered with a NACK that states the reason. | T, H | `test_app_nack`, `servo_link.py check` |

## Frame format

115200 baud, 8N1. Multi-byte fields are little-endian.

| Field | Bytes | Description |
|---|---|---|
| SOF | 1 | `0xA5` |
| LEN | 1 | Payload length, 0-32 |
| TYPE | 1 | Message type |
| SEQ | 1 | Matches a response to its request |
| PAYLOAD | LEN | |
| CRC | 2 | CRC-16/CCITT-FALSE, from LEN to the end of PAYLOAD |

| TYPE | Request | Response |
|---|---|---|
| `0x01` PING | 0-32 bytes | `0x81`, same payload |
| `0x02` GET_STATUS | empty | `0x82`, 20-byte status |
| `0x03` RESET_STATS | empty | `0x83`, empty |
| `0x04` CONTROL_STEP | reference f32, angle f32 [rad] | `0x84`, voltage f32 [V] |
| `0x05` CONTROL_RESET | empty | `0x85`, empty; clears the controller state |
| `0x06` CONTROL_Q15 | reference i16, angle i16 (32768 = 2 rad) | `0x86`, voltage i16 (32768 = 16 V) |
| other | | `0xFF` NACK: request type, reason (1: unknown type, 2: bad length) |

Status payload: `uptime_ms` u32, `latency_min` u16, `latency_max` u16, `exec_max` u16, `overruns` u16, `uart_errors` u16, `dropped` u16, `bad_frames` u16, `clock_source` u8 (1: HSE, 0: HSI), `version` u8. Times are in 48 MHz cycles.

## Real time and PIL

In PIL the board and the PC advance in lockstep: the PC sends a measurement, the board computes one control step and replies. Each step is 1 ms of **simulated** time but takes longer in reality because of UART and USB. PIL therefore shows numerical equivalence, while meeting the 1 kHz deadline is shown separately by SRV-010, 011 and 012. The control step runs inside the 1 kHz tick interrupt, in the first tick after its request arrives, so SRV-012 covers it.

The interrupt time is a measured maximum, not a proven worst case. It also has a tighter practical limit than SRV-012: the UART interrupt has to wait for the tick, and a received byte is lost after about 87 µs (one byte at 115200 baud).
