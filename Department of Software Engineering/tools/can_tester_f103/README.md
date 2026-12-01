# F103 CAN tester: setup guide

A second CAN node for the ELENA Mk1 bench tests, built on the **VolRemote Prototype 2** board
(STM32F103C8 + TJA1051T). For L2 (L2-5 to L2-7) it ACKs and logs every frame, sends the test frames, and checks
the H562's `canburst` sequence. For L3 it also **emulates the four UNIDRIVE wheel drivers** (section 8), so the
H562's driver code can be tested before the real G431 boards exist. You drive it from a terminal on its own UART.

Files in this folder:

| File | What it is |
| --- | --- |
| `App/can_tester.c`, `App/can_tester.h` | The tester. Drop into a CubeMX project, three lines in `main.c` |
| `App/unidrive_emu.c`, `App/unidrive_emu.h` | L3: UNIDRIVE driver emulator, called by the tester |
| `README.md` | This guide |

Compiled here against STM32CubeF1 HAL with `arm-none-eabi-gcc -Wall -Wextra`: no warnings, about 20 KB flash,
3.8 KB RAM with the emulator. The L2 part ran on the board; the emulator is not yet run on the board.

---

## 1. What the schematic gives us

| Function | Pin | Notes |
| --- | --- | --- |
| HSE crystal | PD0/PD1 | 8 MHz (Y1) |
| CAN RX / TX | PA11 / PA12 | To TJA1051T (U4). S pin tied to GND = always normal mode |
| CAN termination | R12 | **120 Ω fitted on this board** |
| Debug UART | **USART2: PA2 TX, PA3 RX** | Header J7 pin 3 = PA2, pin 4 = PA3, pins 5/6 = GND |
| LEDs D1..D6 | PB10..PB15 | Active high (pin → LED → 510 Ω → GND) |
| Relays K1..K4 | PA8, PA10, PA9, PA15 | **Active low** (optocoupler LED pulls from 5 V into the pin). Leave unassigned |
| SWD | J6: 1 SWDIO (PA13), 2 SWCLK (PA14), 3 GND | No 3.3 V and no NRST on J6 |
| Power | J5 pin 1 +24 V, pin 2 GND | LMR51450 → 5 V → AP2112 → 3.3 V. 12 to 24 V works |
| CAN bus | J5 pin 3 CANH, pin 4 CANL | Same connector as power |

Two consequences:

- **USART1 is not usable**: PA9/PA10 drive relays 3 and 2. The tester talks on USART2 (PA2/PA3 on J7).
- **No USB**: CAN and USB share PA11/PA12 on the F103. Use a USB-UART adapter on J7.

---

## 2. Wiring

```
 Bench PSU 12-24 V ──► J5.1 (+24V)      J5.2 (GND) ──┬── PSU GND
                                                     └── HAT GND   (common ground for CAN)
 J5.3 CANH ───────────────────────────────────────────── HAT CANH
 J5.4 CANL ───────────────────────────────────────────── HAT CANL

 USB-UART adapter (3.3 V):  adapter RX ◄── J7.3 (PA2 TX)
                            adapter TX ──► J7.4 (PA3 RX)
                            GND ────────── J7.5 or J7.6

 ST-Link:  SWDIO ── J6.1,  SWCLK ── J6.2,  GND ── J6.3   (board powered from J5)
```

**Termination check, power off:** measure resistance between CANH and CANL with both boards connected.

- about **60 Ω**: both ends terminated, correct.
- about **120 Ω**: only this board's R12. Add 120 Ω across CANH/CANL at the HAT end.

---

## 3. CubeMX configuration

New project → MCU **STM32F103C8Tx**. Toolchain: **CMake** (same as the HAT project).

### 3.1 System Core

- **SYS → Debug: Serial Wire.** Do not skip this. Without it, CubeMX turns PA13/PA14 into plain GPIO,
  SWD stops working after the first flash, and BOOT0 on this board is hard-wired low through R7, so recovery
  means soldering.
- SYS → Timebase source: SysTick.
- **RCC → High Speed Clock (HSE): Crystal/Ceramic Resonator.**
- GPIO: set **PB10, PB11, PB12, PB13, PB14, PB15** to `GPIO_Output`, output level Low, no pull.
  Optional labels: `LED1` .. `LED6`.
- Do **not** touch PA8, PA9, PA10, PA15. Left unassigned they stay high-Z after reset, and all relays stay off.

### 3.2 Clock Configuration

| Item | Value |
| --- | --- |
| Input frequency | 8 MHz |
| PLL Source Mux | HSE (HSE prescaler /1) |
| PLLMul | ×9 |
| System Clock Mux | PLLCLK → **SYSCLK 72 MHz** |
| AHB prescaler | /1 → HCLK 72 MHz |
| **APB1 prescaler** | **/2 → PCLK1 36 MHz** (CAN and USART2 clock) |
| APB2 prescaler | /1 → 72 MHz |

### 3.3 Connectivity → CAN

Mode: **Activated** (PA11 = CAN_RX, PA12 = CAN_TX are the defaults).

Bit timing, 36 MHz / 9 = 4 MHz time quantum, 16 tq per bit = **250 kbit/s, sample point 87.5 %**
(same as the H562):

| Parameter | Value |
| --- | --- |
| Prescaler (for Time Quantum) | **9** |
| Time Quanta in Bit Segment 1 | **13 Times** |
| Time Quanta in Bit Segment 2 | **2 Times** |
| ReSynchronization Jump Width | **1 Time** |
| (shown) Time Quantum | 250 ns |
| (shown) Baud Rate | **250000 bit/s** |

Basic parameters:

| Parameter | Value | Why |
| --- | --- | --- |
| Time Triggered Communication Mode | Disable | |
| Automatic Bus-Off Management | **Enable** | Tester rejoins by itself after the bus-off test |
| Automatic Wake-Up Mode | Disable | |
| Automatic Retransmission | **Enable** | Normal CAN behaviour |
| Receive Fifo Locked Mode | Disable | Newest frame overwrites when full |
| Transmit Fifo Priority | **Enable** | Frames leave in the order they were queued (flood counter stays in order) |
| Operating Mode | **Normal** | Must be Normal to ACK the H562's frames |

NVIC Settings tab: tick **USB low priority or CAN RX0 interrupts**.

### 3.4 Connectivity → USART2

Mode: **Asynchronous** (PA2 TX, PA3 RX). 115200, 8 bits, no parity, 1 stop, TX and RX, oversampling 16.
NVIC Settings tab: tick **USART2 global interrupt**.

Leave USART1 and USB disabled.

### 3.5 Generate

Project Manager → Toolchain/IDE **CMake** → Generate Code.

---

## 4. Add the tester code

1. Copy the four files from `App/` into the generated project, under `App/`.
2. In the project's top `CMakeLists.txt`, user section:
   ```cmake
   target_sources(${CMAKE_PROJECT_NAME} PRIVATE
       App/can_tester.c
       App/unidrive_emu.c
   )
   target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
       App
   )
   ```
3. In `Core/Src/main.c`, inside the USER CODE blocks only:
   ```c
   /* USER CODE BEGIN Includes */
   #include "can_tester.h"
   /* USER CODE END Includes */

   /* USER CODE BEGIN 2 */
   tester_init();
   /* USER CODE END 2 */

   while (1)
   {
     /* USER CODE END WHILE */
     /* USER CODE BEGIN 3 */
     tester_poll();
   }
   /* USER CODE END 3 */
   ```
   The code expects CubeMX's default handle names `hcan` and `huart2`.
4. Build and flash.

---

## 5. First power-up, on its own (no HAT on the bus)

Terminal 115200 8N1, **Send CRLF on**. Expect:

```
ELENA CAN tester on F103, 250 kbit/s, SYSCLK 72 MHz, CAN clock (APB1) 36 MHz
Type 'help'.
>
```

- All six LEDs flash for 300 ms, then D1 blinks at 1 Hz.
- `SYSCLK 72` proves the crystal and PLL. `36` must be exactly 36, or the bit rate is wrong.
- `send 123 01` with nobody else on the bus: the frame is queued (`ok`) but never ACKed. `stat` then shows
  `last error ACK`, TEC rising to 128, `error-passive`, and D4 lights up. That proves the transceiver is driving
  the bus. After 3 such sends the mailboxes are full and further sends report `FAILED`. It recovers once the HAT is on the bus.

---

## 6. Commands

| Command | Does |
| --- | --- |
| `help` | List of commands |
| `send <id> [b0..b7]` | Standard data frame. `send 281 11 22 33` |
| `sendx <id> [b0..b7]` | Extended 29-bit frame. `sendx 18FF0001 01` |
| `rtr <id> [dlc]` | Standard remote frame |
| `flood <id> <n> [ms]` | n frames to `<id>`, one every `ms` (default 1), DLC 8, bytes 0..3 = counter. Monitor printing pauses meanwhile |
| `stop` | End a flood early |
| `suite` | The L2-6 filter test: 5 frames the H562 must accept, 7 it must reject |
| `burst` | Checks the frames from the H562's last `canburst`: count, gaps, order → PASS/FAIL |
| `mon on` / `mon off` | Print every received frame (default on) |
| `stat` | rx/tx counters, ring overflows, TEC, REC, last error, error-passive / bus-off |
| `clear` | Reset counters and the burst checker |
| `emu` | UNIDRIVE emulator table: state, faults, speed, target, encoder, frame counts |
| `emu <n> on` / `off` | Emulate driver n (1 to 4, or 0 for all four) |
| `emu <n> fault <hex>` | Raise STATUS fault bits on driver n, which sends a FAULT_EVENT |
| `emu <n> badcrc [k]` | The next k FEEDBACK frames from driver n carry a wrong CRC-8 |
| `emu <n> mute <ms>` | Driver n sends nothing for that long (offline test) |
| `emu <n> boot` | Send the BOOT frame again, as after a driver reboot |
| `emu timeout on` / `off` | The 100 ms SPEED_CMD timeout fault (on by default, as on a real driver) |

LEDs: D1 heartbeat, D2 frame received, D3 frame sent, D4 error-passive or bus-off, D5 bus-off, D6 flood running.

---

## 7. Using it for the L2 tests

| Test | On the H562 shell | On the F103 tester |
| --- | --- | --- |
| L2-5 single frame | `cantx 201 40 06 02 37 00 00 00 12` | Prints `RX std 0x201 DLC 8 : 40 06 02 37 00 00 00 12` |
| L2-5 burst | `canburst 20` | 20 lines, then `burst` → `20 frames ... 0 gaps -> PASS` |
| L2-5 no ACK | Power the F103 board off, `cantx 201 01`, `stat` | Power it back on: the frame arrives |
| L2-6 filters | `canmon` | `suite`. The H562 must print exactly the 5 ACCEPT frames (data A0..A4) |
| L2-6 flood | `canmon` off, `stat`, wait, `stat` | `flood 281 10000 1` (10 s). The H562's `rx` grows by 10000, `dropped 0 hw-lost 0` |
| L2-7 bus-off | `canburst 5` with CANH-CANL shorted | D4/D5 light during the short; after removing it the tester rejoins by itself |

---

## 8. UNIDRIVE emulator (L3 tests)

`emu 0 on` makes the tester answer as all four wheel drivers, following the frame spec:

| The H562 sends | The emulator does |
| --- | --- |
| (nothing, at `emu n on`) | Sends BOOT `0x700+n`, DLC 4, `45 4D 01 00` ("EM" v1.0), then STATUS `0x300+n` every 100 ms |
| SPEED_CMD `0x200+n` | Checks DLC, CRC-8 and that COUNTER changed, then answers at once with FEEDBACK `0x280+n` echoing the COUNTER |
| CONTROL `0x000` | 01 enable (disabled to enabled), 02 disable, 80 e-stop (stops at once, latched), 81 clear (fault or e-stop to disabled) |
| PARAM_REQ `0x600+n` | Answers PARAM_RESP `0x580+n` from a 16-entry table of floats. Read 01, write 02, save 03. Index 16 or more answers `FF` with error code 1 |

How the emulated wheel behaves:

- It only moves while **enabled**. A new node starts **disabled**, so send `drvctl enable` first.
- MODE 2 sets the target speed. MODE 3 maps 100.00 % duty to 300 rpm. MODE 0 and 1 set the target to 0.
- The speed ramps at 600 rpm/s. The encoder counts 8192 per wheel turn, so at 160 rpm the 16-bit count wraps about
  every 3 s. That exercises the H562's encoder unwrap.
- Like a real driver, it faults on a bad CRC or a frozen COUNTER (bit 6), and on no SPEED_CMD for 100 ms while
  enabled (bit 4). It then sends FAULT_EVENT `0x080+n`, goes to FAULT and stops. `drvctl clear` brings it back to
  disabled. The H562's `drvspeed` stops sending when it finishes, so a timeout fault 100 ms after each run is
  **expected**. `emu timeout off` turns that off when it gets in the way.
- Supply voltage reads 24.00 V (it moves by a few counts so you can see updates), driver temperature 35 °C,
  motor temperature "no sensor".

Frames the emulator answers are not printed by the monitor, since at 100 Hz they would swamp the UART. Everything
else still is. Turn the emulator off (`emu 0 off`) before `suite` or `canburst`, which use IDs it would answer.

