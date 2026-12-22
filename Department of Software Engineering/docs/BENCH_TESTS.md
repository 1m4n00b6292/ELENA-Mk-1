# ELENA Mk1 firmware: bench tests

One section per firmware layer, added as each layer is generated. Run every test of a
layer before starting on the next one, and tick the box. If a test fails, note what you
saw under **Result** and stop there.

**Common setup for every layer**

- HAT powered from the bench supply, no Pi 5 needed.
- ST-Link on SWD (PA13/PA14 + NRST) for flashing and debugging.
- USB-UART adapter on USART1: adapter RX to PB14 (MCU TX), adapter TX to PB15 (MCU RX), GND to GND.
- Terminal at 115200 8N1, no flow control. Set it to show `\r\n` as one new line.
- `App/Inc/config.h` at its shipped defaults unless a test says otherwise:
  `CFG_IWDG_ENABLE 0`, `CFG_HOST_WDT_ENABLE 0`, `CFG_FAULT_RESET 0`, `CFG_TEST_FAULT 0`.
- Build: `cmake --preset Debug && cmake --build --preset Debug` (or the VS Code / CubeIDE build).

Results log format: `date, FW version, pass/fail, notes`.

---

## L1: BSP (reset cause, fault capture, LEDs, µs clock, debug UART, IWDG)

Files: `App/bsp/*`, `App/Inc/config.h`.

### L1-1 Boot banner and clock

1. Flash, open the terminal, press the reset button.
2. Expect:
   ```
   ELENA Mk1 FW 0.1.0 (built <date> <time>)      (0.2.0 from L2 on)
   SYSCLK 168 MHz, reset cause: NRST pin
   IWDG OFF (100 ms), host watchdog OFF
   ```
3. Power-cycle the board instead of pressing reset: the cause must read `power-on`.

- [ ] Banner prints once per reset, no garbage characters (garbage = wrong baud or clock).
- [ ] `SYSCLK 168 MHz`.
- [ ] Reset cause is `NRST pin` after the button and `power-on` after a power cycle.

Optional clock check: scope LED_1 (PC3). Its period must be 1.000 s ±0.1 %. A larger error
means the 8 MHz crystal is not running and the clock fell back to HSI.

Result:

### L1-2 LEDs

1. Reset and watch the four LEDs.
2. Expect a chase LED_1 → LED_2 → LED_3 → LED_4 (100 ms each), then LED_1 (heartbeat) blinking at 1 Hz,
   the other three off. (From firmware 0.3 on, LED_3 shows live fault blink codes, see L3-9.)

- [ ] Chase order matches the silkscreen: LED_1 (PC3), LED_2 (PC2), LED_3 (PC1), LED_4 (PC0).
- [ ] LED_1 blinks at 1 Hz (500 ms on, 500 ms off).

Result:

### L1-3 Fault capture (BusFault)

1. Set `CFG_TEST_FAULT 1` in `config.h`, rebuild, flash, reset. Do not start a debug session for this one
   (with a debugger attached the firmware stops on a breakpoint instead).
2. After 5 s expect `CFG_TEST_FAULT: reading an unmapped address now`, then a dump that starts with
   `*** BusFault ***` and lists PC, LR, xPSR, R0..R3, R12, CFSR, HFSR, MMFAR, BFAR, EXC_RETURN and the uptime.
3. LED_3 (FAULT) blinks fast, LED_1 stops.
4. Press reset (do not power-cycle: backup SRAM is lost without power).
5. Expect the banner, then `Previous run ended in a fault:` and the same dump again.
6. Look up the PC in the `.map` file or with `arm-none-eabi-addr2line -e build/Debug/ELENA_Mk1_FW_V1.elf <PC>`:
   it must point into `bsp_test_fault_check()` in `bsp.c`. From L2 on, LR points into `hb_task()` in
   `app_main.c` and EXC_RETURN is `0xFFFFFFBC` (Cortex-M33: bit 2 set = the fault came from a task,
   on the process stack; `0xFFFFFFAC` if that task had used the FPU).
7. Set `CFG_FAULT_RESET 1`, rebuild, flash: after the dump the MCU resets by itself, and the next banner
   says `reset cause: software` followed by the stored fault.
8. Put `CFG_TEST_FAULT 0` and `CFG_FAULT_RESET 0` back.

- [ ] Dump printed, `CFSR` has BusFault bits set (`BFARVALID`/`PRECISERR`, 0x00008200 typical).
- [ ] LED_3 blinks after the fault.
- [ ] The dump survives a reset button press.
- [ ] PC resolves to `bsp_test_fault_check()`.
- [ ] `CFG_FAULT_RESET 1` resets automatically and reports `software`.

Result: 2026-11-20, FW 0.2 code (banner still says 0.1.0), CFG_FAULT_RESET 0. Steps 1-5 pass: BusFault after
5020 ms, CFSR 0x00008200 (PRECISERR + BFARVALID), BFAR 0x0FF00000, dump survives reset and is printed once.
PC 0x0800E804, LR 0x0800E87B, EXC_RETURN 0xFFFFFFBC (task stack, correct). Step 7 pass: CFG_FAULT_RESET 1 resets by
itself, next banner says `reset cause: software`. Still to do: addr2line on the PC/LR.

### L1-4 Independent watchdog (IWDG)

1. Set `CFG_IWDG_ENABLE 1`, rebuild, flash, reset.
2. Banner must say `IWDG on (100 ms)`. The board must keep running normally for at least 1 minute:
   no repeated banners.
3. Press reset: the cause still reads `NRST pin`, not `watchdog`.
4. Prove the watchdog bites (needs the L2 shell, firmware 0.2+): type `wdtstall`. The firmware masks all
   interrupts and spins, like a real hang. Within ~100 ms the MCU resets and the banner says `reset cause: IWDG`.
   (With `CFG_IWDG_ENABLE 0` the command refuses, otherwise it would hang forever.)
   No UART input working? Set `CFG_TEST_IWDG 1` instead: the firmware hangs by itself 5 s after boot, prints
   `CFG_TEST_IWDG: hanging...`, and the next banner must say `reset cause: IWDG` (it repeats every ~5 s).
   Put it back to 0 afterwards.
   Optional, debugger freeze: with `CFG_IWDG_FREEZE_IN_DEBUG 0`, pause in the debugger for 1 s then press
   Continue: the banner says `reset cause: IWDG`. Nothing prints while paused, because the probe usually keeps the
   core halted after the reset until you continue. With `CFG_IWDG_FREEZE_IN_DEBUG 1`, pause and continue: no reset.
5. Put `CFG_IWDG_ENABLE 0` back for the next layers unless you want it on.

- [ ] Runs 1 min with the IWDG on, no unexpected resets.
- [ ] `wdtstall` resets the MCU, cause `IWDG`.
- [ ] Optional: halting with freeze off resets it after Continue; with freeze on it does not.

Result: 2026-11-20, pass (IWDG reset reported as `IWDG`). Note: no UART input at first was a cracked Dupont
wire on the RX line, not firmware.

---

## L2: FreeRTOS and bus drivers

Files: `Middlewares/Third_Party/FreeRTOS/*` (V11.1.0), `App/os/*`, `App/drivers/bus/*`, `App/app/*`.
Firmware version `0.2.0`. After boot the UART runs a temporary **bring-up shell** (type `help`);
the L4 console replaces it.

Extra equipment for some tests:

- A second CAN node at 250 kbit/s. On this bench: the **F103 CAN tester** (VolRemote board, STM32F103C8 +
  TJA1051T), see `tools/can_tester_f103/README.md`. Section 7 there maps each L2 CAN test to its commands
  (`suite`, `flood`, `burst`), and L2-5 to L2-7 below are written for it. The same board doubles as the
  UNIDRIVE emulator for L3; keep the emulator off during L2. One 120 Ω terminator at each end of the bus (the HAT end counts if it has one fitted).
- The ICM-42688 on the external SPI3 header (CS1 = PD2).
- Oscilloscope for L2-4 (SCK frequency and CS framing; decode by eye at 6 MHz).

Host-side unit test (no hardware, needs a PC C compiler such as MinGW gcc): from the project root run
`cmake -S tests/host -B build-host`, `cmake --build build-host`, `ctest --test-dir build-host --output-on-failure`.
It must report `100% tests passed`. It checks both CRCs against the check values and all four examples
in the frame spec.

### L2-1 Scheduler start and boot self-test

1. Flash, open the terminal, reset.
2. After the L1 banner expect:
   ```
   FreeRTOS V11.1.0 running, heap free ~29000 bytes
   Self-test:
     [PASS] CRC16 software "123456789" = 0x29B1 (want 0x29B1)
     [PASS] CRC16 peripheral 0x29B1, spec frame 0x2ED3 (want 0x29B1, 0x2ED3)
     [PASS] CRC8 J1850 0x4B, spec 0x202 frame 0x12 (want 0x4B, 0x12)
     UART DMA probe 0123456789abcdefghijklmnopqrstuvwxyz
     [PASS] UART TX through DMA, nothing dropped
     [PASS] CAN internal loopback 0x281 -> FIFO0, 0x301 -> FIFO1
     [PASS] CAN filters reject 0x202 and 0x7FF
     [PASS] SPI3 ICM-42688 WHO_AM_I = 0x47 (want 0x47), status 0
   Self-test passed (fail mask 0x00)

   Type 'help' for commands.
   >
   ```
3. LED_1 blinks at 1 Hz. LED_3: off if every check passes and the four drivers (or the F103 emulator) are on the
   bus. With no drivers it starts blinking code 1-1 (one long, one short) 3 s after boot; that is expected, see L3-9.
   Type `drvset none` to silence it on a bench without drivers.

- [ ] Every line PASS. (The CAN checks run in internal loopback, so they pass with no bus attached.)
- [ ] If the IMU is not fitted, only the WHO_AM_I line fails (reads 0x00 or 0xFF) and LED_3 blinks code 3-1
      (three long, one short). That is expected, and it stops by itself once the IMU answers.

Result: 2026-11-20. All PASS except IMU WHO_AM_I = 0xFF (status 0, so the SPI3 transfer itself ran).
0xFF = MISO stayed high: IMU not fitted yet, so this FAIL is expected. Heap free 24136 bytes. Re-run with the IMU, then L2-4.
2026-11-20 evening: with the ICM-42688 fitted and powered from **3.3 V**, all checks PASS, UART shell fine.
**Hardware note:** powering the IMU module from J4's +5V pin (the only supply on J4) made it fail and also
broke UART receive on the H562. On 3.3 V everything works. Keep the module on 3.3 V; for the next HAT
revision, put +3V3 on J4 (instead of, or next to, +5V).

### L2-2 Tasks, stacks and CPU load

1. Type `top`.
2. Expect tasks `boot`, `hb`, `IDLE`, `Tmr Svc`. IDLE should have > 95 % of the CPU.
3. Type `stat` and note the heap: `heap free` and `min` should be equal or close, and stay the same if you run
   `stat` again a minute later (no leak).

- [ ] Every task shows a stack-free column above 40 words.
- [ ] IDLE above 95 %.
- [ ] Heap free unchanged after 1 minute.

Result:

### L2-3 UART DMA: echo, line input, bulk output

1. Type `help` slowly: every key echoes once, backspace erases.
2. Paste `crc 123456789` in one go. Expect `CRC16 hw 0x29B1 sw 0x29B1, CRC8 0x4B`.
3. Run `top` and `help` several times quickly (large outputs back to back). Then `stat`.
4. Paste about 1 KB of text with no line breaks, then press Enter, then run `stat`.

- [ ] Echo correct, no doubled or missing characters.
- [ ] CRC values match.
- [ ] `stat`: `uart: tx ... dropped 0`, `rx ... errors 0` after the quick outputs.
- [ ] During the paste the echo stops after 96 characters (the line buffer size, the rest is ignored),
      Enter answers `unknown command`, and `stat` shows `rx ... dropped 0 errors 0`.

Result: 2026-11-23. **Hardware fault found:** console RX died at random (the H562 never saw a byte, D5 dark)
while the signal was clean at the adapter and at the PB15 pad. Cause: the PB15 pin (LQFP64 pin 36) was bent on
delivery and only tacked to its pad, so the leg kept lifting off. Fixed by pushing the leg back onto the pad and
reflowing with fresh paste; the CLI is stable since. If RX ever dies again with D3 dark too, inspect that joint first.

### L2-4 SPI3 bus and chip selects

1. Type `imu`. Expect `WHO_AM_I = 0x47 (ICM-42688), status 0`.
2. Type `spi 1 F5 00`. Expect `status 0, rx: xx 47` (the second byte is WHO_AM_I).
3. With a logic analyser on PC10 (SCK), PC12 (MOSI), PC11 (MISO), PD2 (CS1), run `imu`:
   CS1 goes low, 16 clocks at 6 MHz, mode 0 (clock idles low, data sampled on the rising edge), CS1 high.
4. Run `spi 2 AA 55` and `spi 3 AA 55`: only PB3 (CS2), then only PB4 (CS3) go low. CS1 stays high.
5. `stat`: `spi3: errors 0 timeouts 0`.

- [ ] WHO_AM_I 0x47 both ways.
- [ ] SCK about 6 MHz, CS framing correct, only the addressed CS moves.
- [ ] No SPI errors or timeouts.

Result:

### L2-5 CAN transmit on the real bus

Second node: the **F103 tester** (`tools/can_tester_f103/README.md`), wired CANH-CANH, CANL-CANL, GND-GND,
its own terminal at 115200 8N1 with Send CRLF on. Leave its UNIDRIVE emulator **off** for all of L2 (it is
off after every reset; `emu` shows the table, `emu 0 off` turns it off). Tester `mon on` (the default).

1. On the tester: `clear`.
2. On the H562: `cantx 201 40 06 02 37 00 00 00 12`.
   The tester prints `RX std 0x201     DLC 8 : 40 06 02 37 00 00 00 12`.
3. On the H562: `canburst 20`. Expect `canburst: 20 of 20 queued`. The tester prints 20 lines, IDs 0x201,
   0x202, 0x203, 0x204, 0x201, ... with the first data byte counting 00 to 13.
   On the tester: `burst` → `20 frames, last frame number 19, 0 gaps/out-of-order -> PASS`.
4. On the H562: `stat` → `tx 21 dropped 0`, `TEC 0`.
5. No ACK: power the F103 board off (it is then the only other node, so nobody ACKs). On the H562
   `cantx 201 01`, then `stat`: TEC climbs to 128, `error-passive` shows, `last error 3` (ACK).
   Power the F103 back on: within a second of its banner the tester prints `RX std 0x201 DLC 1 : 01`
   and the H562's TEC drops back below 128.

- [ ] Single frame correct on the tester.
- [ ] Burst of 20 complete, in order, tester `burst` says PASS.
- [ ] No ACK → error-passive with last error 3; the frame goes out once the tester is back.

Result:

**With only one USB-UART adapter (on the H562): echo round trip.** The F103 runs in **echo mode**: every frame
it receives on 0x201 to 0x204 it sends straight back, same DLC and bytes, on 0x281 to 0x284 (IDs the H562's
filters accept). Echo mode is on from power-up, so the F103 needs no terminal.

What the H562 prints on its own, and what it proves:

- `cantx ...` → `queued`: only that the frame went into the H562's TX ring. Not proof it was sent.
- `stat` → `tx` counts frames handed to the CAN controller. Still not proof.
- `stat` → `TEC 0`, no `error-passive`, `last error 0` after sending: **some node ACKed the frames**. A frame
  nobody ACKs is retried forever, TEC climbs by 8 per try and `last error 3` shows. Proves the bus works,
  not that the other side's program got the data.
- `canmon` → prints every frame the H562 receives (ID, FIFO, DLC, bytes).
- `canping` → **end-to-end proof**: sends, waits for the echo, compares every byte.

Steps:

1. Power the F103 in echo mode (its D6 LED solid). On the H562: `canping 10`. Expect ten lines like
   `#0 TX 0x201 00 00 00 .. EC  RX 0x281 00 00 00 .. EC  OK 1200 us`, then
   `canping: 10 ok, 0 no echo, 0 mismatch, 0 refused ... -> PASS`, round trip about 1 to 1.5 ms (two 8-byte frames at 250 kbit/s), `TEC 0 REC 0`.
2. `canping 10000` (about 25 s, summary only): `10000 ok ... -> PASS`, max round trip under a few ms.
3. `canping 5 3`: same through 0x203 / 0x283.
4. Power the F103 off, `canping 3`: `no echo within 50 ms` three times, FAIL, TEC rising and `last error 3`.
5. To see raw frames instead: `canmon`, then `cantx 202 11 22 33`. The H562 prints
   `ID 0x282  FIFO0  DLC 3 : 11 22 33`. `canmon` again to stop.

- [ ] `canping 10` and `canping 10000` PASS, TEC/REC 0.
- [ ] With the F103 off: no echo, FAIL, last error 3.
- [ ] `canmon` shows the echoed frame with the right bytes.

Result:

### L2-6 CAN receive and hardware filters

1. On the H562: `canmon` (prints `CAN monitor on`).
2. On the tester: `suite`. It sends 12 frames, 20 ms apart, each filled with A0, A1, ... so you can tell them apart:
   - ACCEPT `0x081`, `0x284` → the H562 prints them with `FIFO0`.
   - ACCEPT `0x301`, `0x584`, `0x701` → printed with `FIFO1`.
   - REJECT `0x080`, `0x085`, `0x202`, `0x600`, `0x123`, extended `0x18FF0001`, remote frame on `0x281`
     → the H562 prints none of these.
   So the H562 shows exactly 5 lines, data A0 to A4.
3. On the H562: `canmon` again to turn the monitor off (1000 lines a second would outrun the UART), then `stat`
   and note `rx`.
4. On the tester: `flood 281 10000 1` (one frame per ms for 10 s; LED D6 on meanwhile). It ends with
   `flood done: 10000 sent, 0 failed`.
5. On the H562: `stat`. `rx` grew by 10000, `dropped 0 hw-lost 0`.

- [ ] The five accepted IDs arrive, in the right FIFO.
- [ ] The seven others never show (and are not counted in `rx`).
- [ ] 1 kHz flood: all 10000 received, nothing dropped or lost.

Result:

### L2-7 CAN bus-off and recovery

1. Tester connected. Short CANH to CANL with a jumper wire, then on the H562 type `canburst 5` a few times.
2. `stat` on the H562 shows `BUS-OFF` and a bus-off count of 1. `cantx 201 01` now answers `REFUSED`.
   The tester's D4 (error) and D5 (bus-off) LEDs may light too: it was also transmitting ACKs into the short.
3. Remove the short. On the H562 `canrecover`, wait a second, `stat`: BUS-OFF gone, TEC 0 or low.
   The tester recovers by itself (automatic bus-off management), D4/D5 go off; its `stat` shows the error state cleared.
4. `cantx 201 01` on the H562: the tester prints it.

- [ ] Bus-off detected and counted.
- [ ] Transmit refused while bus-off (stale setpoints never go out later).
- [ ] `canrecover` brings the H562 back; the tester sees frames again.

Result:

### L2-8 IWDG and fault capture under FreeRTOS

1. Set `CFG_IWDG_ENABLE 1`, rebuild, flash. Run `selftest` and `top` a few times and leave it 5 minutes:
   no resets (the heartbeat task kicks the IWDG every 20 ms).
2. Set `CFG_TEST_FAULT 1` (IWDG back to 0): repeat L1-3. The dump must now show EXC_RETURN `0xFFFFFFBC`
   (or `0xFFFFFFAC`) and LR inside `hb_task()`.
3. Put both switches back to 0.

- [ ] No IWDG reset with the RTOS running.
- [ ] Fault dump works from a task.

Result:

---

## L3: device drivers

Files: `App/drivers/dev/*` (ICM-42688 driver, UNIDRIVE protocol and node tracking), `App/app/imu_task.*`,
`App/app/can_rx_task.*`, new shell commands in `App/app/bringup_shell.c`. Firmware version `0.3.0`.
Two new tasks: `imu` (priority 4) samples the IMU at 1 kHz, `canrx` (priority 3) hands every received CAN
frame to the UNIDRIVE code. Type `help` for the new commands (`imu`, `imustream`, `drv`, `drvspeed`,
`drvduty`, `drvctl`, `drvenc`, `drvparam`).

Extra equipment:

- ICM-42688 on J4, powered from **3.3 V** (see L2-1).
- F103 CAN tester with the **UNIDRIVE emulator** (`tools/can_tester_f103/README.md`, section 8). Rebuild and
  reflash the tester with the new `App/unidrive_emu.c` added to its CMakeLists. It plays the four wheel
  drivers until the real G431 boards exist. With real drivers the same tests apply, except the numbers that
  come from the emulator (24.00 V, 35 °C, `45 4D 01 00`).

Host-side unit test: the same `ctest` run as in L2 now has a second test, `unidrive`. It must report
`100% tests passed` (2 of 2). It packs the spec's 0x202 example and must get `40 06 02 37 00 00 00 12`,
parses the 0x282 example into 1590 / 182 / -12034 / 0x37, rejects bad CRCs and wrong lengths, and checks the
encoder unwrap across the 16-bit wrap in both directions.

### L3-1 Boot and the new tasks

1. Flash, reset. The banner shows `0.3.0`, the self-test passes as in L2-1.
2. `top`: tasks `imu`, `canrx`, `boot`, `hb`, `IDLE`, `Tmr Svc`. No task under 50 words of free stack.
   `imu` uses roughly 2 to 5 % CPU.
3. `stat`: heap free still above 15000 bytes.

- [ ] Version 0.3.0, self-test passes.
- [ ] `imu` and `canrx` tasks listed, stacks fine, CPU sensible.

Result:

### L3-2 IMU readout, scale and orientation

1. Board flat and still. `imu`. Expect `IMU sampling, last init: ok`, then raw and scaled values:
   acc about `0.000 0.000 1.000` g (each within 0.05 g; Z is the axis pointing up out of the chip),
   gyro each within ±2 dps, temperature 20 to 45 °C.
2. Tip the board so X points up, then Y: that axis reads about +1 g, the others about 0. Upside down Z reads
   about -1 g.
3. `imustream 10`: ten lines a second. Turn the board by hand around Z, counter-clockwise seen from above:
   gyro Z goes positive (right-hand rule). Same check for X and Y. `imustream 0` stops it.
4. `imu reset`, wait 10 s, `imu`: `samples` about 10000 (9900 to 10000), `bus errors 0`, `no-data 0`,
   `id-check fails 0`. `loop period min` and `max` close to 1000 us (max under 1500), `late 0` or a handful,
   `longest read` under 100 us.

- [ ] 1 g on whichever axis points up, about 0 elsewhere, gyro near 0 at rest.
- [ ] Gyro signs follow the right-hand rule.
- [ ] 1 kHz: about 1000 samples per second, no bus errors, period max under 1.5 ms.

Result:

### L3-3 IMU lost and found

1. With `imustream 2` running, pull the IMU's CS wire (J4 pin 7) or its 3.3 V wire.
2. Within about 100 ms the stream prints `IMU: no fresh sample`. `imu` shows `NOT READY`, `last init:
   wrong WHO_AM_I` (or SPI error) and `attempts` going up once a second. `lost` is 1.
3. Plug it back in. Within about 1 s `imu` shows `sampling` again and the stream resumes. Nothing else in the
   firmware stops meanwhile (LED_1 keeps blinking, the shell answers).

- [ ] Loss detected, retried every second, recovered on its own.

Result:

### L3-4 UNIDRIVE presence, STATUS and BOOT

1. H562 running, F103 tester on the bus. On the tester: `emu 0 on`.
2. On the H562: `drv`. All four nodes `online yes`, state `disabled`, faults `0x00`, vbus about `24.00`,
   Tdrv `35`, Tmot `-`, st-age under 100 ms. Second table: `boot` 1 and boot ver `45 4D 01 00` for each node.
3. Wait 10 s, `drv` again: `status` grew by about 100 per node, `crc-err 0`, `stale 0`.
4. `canmon`: STATUS frames 0x301 to 0x304 scroll at 10 Hz each. `canmon` again to stop.
5. On the tester: `emu 4 mute 2000`, then `drv` on the H562 within the next second or so: node 4 shows
   `online no` (nothing heard for 300 ms). A few seconds later `drv` shows it `yes` again.

- [ ] Four nodes online with the emulator's STATUS values and BOOT version.
- [ ] STATUS at 10 Hz per node, no CRC or stale errors.
- [ ] A silent node goes offline after 300 ms and comes back.

Result:

### L3-5 SPEED_CMD and FEEDBACK, encoder unwrap

1. `drv clear`, then `drvctl enable`. `drv` shows every node `enabled` (the F103's terminal would print
   `[emu n] CONTROL 0x01: state 1 -> 2`).
2. `drvspeed 2 160 5`. Twice a second the H562 prints node 2's speed, encoder and echo. Expect: speed
   `160.0` rpm from the first line (the ramp takes about 0.3 s), `fb-age` under 10 ms, and `echo` one
   behind the sent counter (`49/ 50`): the line is printed right after the next SPEED_CMD goes out, before its
   FEEDBACK is back. The real check is `echo-lag 0` in `drv`. The counter wraps 255 → 0, so `echo 43/ 44`
   after 2.5 s is normal. `enc` grows by about 21800 counts per second **without ever jumping back** although
   the driver's own 16-bit count wraps every 3 s. After 5 s it ends near 109000.
3. About 100 ms after the run the emulator times out (no more SPEED_CMD, like a real driver) and sends a
   FAULT_EVENT. With the USB-UART on the H562 you see it in `drv`: node 2 `FAULT 0x10`, `fault-ev 1`, speed
   left at about `46.0` (the last FEEDBACK, from the 200 ms coast-down). Other nodes stay `enabled`.
   (The F103's own terminal would print `[emu 2] FAULT 0x10 -> FAULT_EVENT 0x082`.)
   `drvctl clear` puts it back to `disabled`, then `drvctl enable`.
4. `drvspeed 2 -60 3`: speed `-60.0`, encoder now decreasing smoothly.
5. `drv clear`, `drvctl clear`, `drvctl enable`, `drvspeed 0 100 3` (all four). `drv`: each node `tx-cmd 320`,
   `rx-fb 320`, `refused 0`, `crc-err 0`, `echo-lag 0`.
6. Duty mode: `drvctl clear`, `drvctl enable`, `drvduty 1 50 2`: node 1 runs at `150.0` rpm (the emulator
   maps 100 % to 300 rpm).

- [ ] Command and answer at 100 Hz, counter echoed, no lag, nothing refused.
- [ ] Encoder position continuous across the 16-bit wrap, both directions.
- [ ] Timeout fault after the run arrives as FAULT_EVENT and clears with `drvctl clear`.

Result: 2026-11-23, steps 2 and 3 PASS. 520 frames sent and 520 FEEDBACK back, echo-lag 0, CRC 0. Speed
160.0, enc pos 108989 after 5 s, smooth across the 16-bit wraps. Node 2 then `FAULT 0x10`, fault-ev 1, others enabled.

### L3-6 Driver faults, bad CRC, e-stop, encoder reset, reboot

1. `drvctl clear`, `drvctl enable`. On the tester: `emu 3 fault 01`. The H562's `drv` shows node 3
   `FAULT 0x01`, `fault-ev 1`, others unaffected. `drvctl clear 3` puts node 3 back to `disabled` 0x00.
2. Tester: `emu 1 badcrc 5`. H562: `drvspeed 1 50 1`. `drv`: node 1 `crc-err 5`, and its `rx-fb` is 5 lower
   than `tx-cmd` (bad frames are counted, not used).
3. `drvctl estop`: every node goes `ESTOP`. `drvspeed 0 50 1`: speeds stay `0.0`. `drvctl clear` → `disabled`.
4. Note node 2's `enc pos`. `drvenc 2`: the emulator's count goes to 0 (tester `emu` shows enc16 0), but the
   H562's `enc pos` keeps its value. A new `drvctl enable`, `drvspeed 2 30 1` then continues counting from it.
5. Tester: `emu 2 boot` (driver reboot). `drv`: node 2 `boot 2`, `enc pos` unchanged.

- [ ] Fault on one node shows on that node only and clears.
- [ ] Bad CRCs counted and dropped.
- [ ] E-stop latches and holds the wheels at 0 until clear.
- [ ] Encoder reset and driver reboot do not make the H562's position jump.

Result:

### L3-7 Driver parameters

1. `drvparam 2 write 5 0.8` → `node 2 op 0x82 param 5 = 0.8000 (raw 0x3F4CCCCD)`.
2. `drvparam 2 read 5` → `op 0x81 param 5 = 0.8000`.
3. `drvparam 2 read 20` → `node 2 param 20: ERROR code 0x00000001`.
4. `drvparam 2 save` → `op 0x83`.
5. Tester: `emu 2 off`. `drvparam 2 read 5` → `no PARAM_RESP within 200 ms`. `emu 2 on` again.

- [ ] Write, read back, error and timeout behave as above.

Result:

### L3-8 Everything at once

1. `drvctl clear`, `drvctl enable`, `imu reset`, `drv clear`.
2. `drvspeed 0 160 10`: four drivers at 100 Hz, about 840 frames/s on the bus (the spec's full load).
3. Then `imu`: about 10000 more samples, `late` 0 or a handful, `bus errors 0`. `stat`: CAN `rx dropped 0
   hw-lost 0`, `tx dropped 0`, TEC/REC 0. `drv`: `refused 0`, `echo-lag 0`, `crc-err 0` on all nodes.

- [ ] The IMU keeps 1 kHz while CAN runs at full load; nothing lost on either.

Result:

### L3-9 Fault LED blink codes (LED_3, D4)

LED_3 no longer just lights at boot: it blinks a code for each live fault and goes dark when the fault is fixed.
Long flashes (0.9 s) give the subsystem, short flashes (0.25 s) the problem, then 3 s dark. Several faults
are shown one after another. `faults` on the console lists them.

| Code | Flashes | Meaning |
| --- | --- | --- |
| 1-1 | long, short | Motor driver offline (an expected node silent for 300 ms) |
| 1-2 | long, short, short | Motor driver reports FAULT or E-STOP |
| 2-1 | long, long, short | CAN bus-off |
| 2-2 | long, long, short, short | CAN error-passive: frames not ACKed (no other node, cable, termination) |
| 3-1 | 3 long, short | IMU not answering (unplugged, loose wire) |
| 4-1 | 4 long, short | Boot self-test failed (CRC, UART, CAN controller). Internal; stays until a `selftest` passes |
| 5-1 | 5 long, short | Console UART receiver not running for 200 ms (USART RX or its DMA stopped) |
| — | fast steady blink, no pause | CPU fault or RTOS assert: firmware stopped (L1-3), not a blink code |

UART RX diagnostic LEDs (while `CFG_LED_UART_RX` is 1): **D5 (LED_2)** flickers when USART1 receives bytes,
**D3 (LED_4)** flickers when the PB15 pin itself toggles (seen by EXTI, independent of the USART; L3 builds only, from L4 on D3 is the SPI link LED and the PB15 edge count stays in `stat`).
Typing with D3 dark: nothing reaches the pin (wire, connector, adapter). D3 flickers but D5 dark: the pin
sees data but the receiver does not take it (firmware or USART). `stat` shows `PB15 edges` and `receiver running`.

The first check is 3 s after boot, to give the IMU and drivers time to come up. Drivers expected on the bus:
parameter `drv_fitted`, set with `drvset` (default all four).

1. Everything connected, F103 `emu 0 on`, IMU on 3.3 V. After 3 s LED_3 is off, `faults` says `No active fault`.
2. Pull the IMU's CS wire: within a second LED_3 blinks 3 long, 1 short, repeating. `faults` shows 3-1 ACTIVE.
   Plug it back: within about 1 s LED_3 goes dark.
3. F103 `emu 2 off`: code 1-1. `emu 2 on`: dark again.
4. `drvctl estop`: code 1-2. `drvctl clear`: dark.
5. Power the F103 off and type `cantx 201 01`: codes 1-1 and 2-2 take turns (2-2 = no ACK). Power it back on: both clear.
6. With two faults at once (IMU unplugged + one driver off), the LED shows 1-1, pause, 3-1, pause, and so on.

- [ ] Each fault gives its own code, readable without the terminal.
- [ ] The LED goes dark by itself once the cause is fixed, no reboot needed.

Result:

---

## L4: link to the Pi 5 (SPI1 slave, parameters)

Files: `App/comms/spi_proto.*` (frame format), `App/comms/spi_link.*` (SPI1 slave, DRDY, NSS), `App/comms/params.*`
and `params_flash.c` (parameter table in the last flash sector), `App/app/link_app.*` (telemetry content and
commands at L4), `App/app/link_console.*` (new console commands), `tools/pi_link/elena_link.py` (Pi test tool).
Firmware version `0.4.0`. New task `link` (priority 6).

At L4 the robot **cannot be armed**: ARM, DRIVE_TWIST, WHEEL_SPEED and WHEEL_DUTY are answered `REFUSED`. ESTOP and
CLEAR_FAULTS go straight to the drivers. Motion over SPI comes with L5.

LEDs from L4: **D3 (LED_4)** toggles every 10 valid SPI frames (at 200+ frames/s it looks dimly lit; dark or
steady = no valid frames). D5 still flashes on console RX, D4 blink codes as in L3-9, D6 heartbeat.

New console commands: `link [clear|raw]`, `linkmon`, `status`, `param [list] | get | set | save | defaults`.

Extra equipment and setup:

- Pi 5 on the HAT header. Wiring: MOSI GPIO10 (pin 19), MISO GPIO9 (pin 21), SCLK GPIO11 (pin 23), CE0 GPIO8
  (pin 24) to SPI1 (PA7 / PA6 / PA5 / PA4), **DRDY PC4 to GPIO7 (pin 26)**, GND.
- `/boot/firmware/config.txt`: `dtparam=spi=on` and `dtoverlay=spi0-1cs` (frees GPIO7 for DRDY), reboot the Pi.
- `sudo apt install python3-spidev python3-libgpiod`, copy `tools/pi_link/elena_link.py` to the Pi.
- Keep the USB-UART console and the F103 emulator (`emu 0 on`) connected as in L3.

Host-side unit tests: `ctest` now runs 4 tests (`crc`, `unidrive`, `spi_proto`, `params`), all must pass.
`spi_proto` rebuilds the spec's DRIVE_TWIST and TELEMETRY examples byte for byte (CRC `D3 2E` and `C0 4E`).
On the Pi, `python3 elena_link.py selftest` checks the script's own frame code against the same examples
(`ALL PASS`, no hardware used).

### L4-1 Boot, link task, first parameter block

1. Flash, reset. Banner shows `0.4.0`, self-test passes.
2. `top`: new task `link`. No task under 50 words of free stack.
3. `param list`: on the very first boot of L4 the header says `flash block MISSING/BAD, defaults in use` and all
   16 values are at their defaults (track_width 400, wheel_diam 150, enc_cpr 8192, ...).
4. `status`: `state DISARMED`, faults include `PARAM_INVALID` (bit 19) until the first save. With the emulator and
   IMU running, nothing else is listed.

- [x] Version 0.4.0, `link` task running.
- [x] First boot: PARAM_INVALID set, defaults loaded.

Result: 2026-12-01, 0.4.0, PASS.

### L4-2 Parameters from the console, flash save survives reboot

1. `param set track_width 450` → `set: ok`. `param set track_width 10` → `out of range`, value stays 450.
   `param set 0 5` → `read-only`. `param set wheel_diam abc` → `value is not a number`.
2. `param save` → `save ok in ... us`, typically a few thousand µs (sector erase). `status`: PARAM_INVALID gone.
3. `reboot`. `param list`: header `ok, saved 1 times`, track_width **450**.
4. `param defaults`, `param save`, `reboot`: track_width back to 400, `saved 2 times`.
5. During steps 2 and 4 the heartbeat (D6) keeps blinking and nothing resets (the IWDG is on).

- [x] Values range-checked, save survives a reboot, the save counter increments.

Result: 2026-12-01, 0.4.0, PASS.

### L4-3 First contact from the Pi

1. On the Pi: `python3 elena_link.py status`. Expect a decoded TELEMETRY: `ack OK`, `state DISARMED`,
   `drv 0xF`, faults `none`, `vbus 24.00 V`, IMU raw values (Z near 8192 flat at ±4 g), temp about 25-35 C.
2. On the H562: `link`. `transfers 2, valid 2, short 0`, all error counters 0, `DRDY high (frame ready)`, `NSS high`.
3. If the script hangs or reports DRDY timeouts: check the DRDY wire on GPIO7, run with `--no-drdy` to tell a
   DRDY problem from an SPI problem. A reply of all `00` or all `FF` = MISO not connected or the H562 not armed.

- [x] Telemetry decodes with a good CRC; values match `status` on the console.

Diagnosis aids (added 2026-12-01): Pi `python3 elena_link.py raw` prints the raw reply bytes and the DRDY level;
H562 `link pins` counts edges on NSS / SCK / MOSI / MISO at the MCU pins for 1 s (run Pi `poll -n 1000000 -r 0`
meanwhile), and `link` shows the SPI1 register state at the last short transfer.

Result: 2026-12-01, 0.4.0. **Hardware fault found:** every transfer came back all `FF` on the Pi and `short` on the
H562 (`transfers 12, valid 0, short 12`) while DRDY and CE0 worked. The 4 MHz clock was present on the Pi side but did
not reach the MCU: loose solder joint on the SPI lines. Fixed by reflowing. Retest 2026-12-01 after the reflow: PASS, telemetry decodes and every transfer is valid.

### L4-4 POLL stress test

1. `link clear` on the H562.
2. Pi: `python3 elena_link.py poll -n 10000 -r 500` (500 frames/s at 4 MHz). Expect `PASS`: reply CRC errors 0,
   ack_seq mismatches 0, ack not OK 0, H562 seq gaps 0, DRDY timeouts 0. D3 looks dimly lit while it runs.
3. H562 `link`: `transfers 10000, valid 10000, short 0`, error counters 0, `turnaround max` under 200 µs.
4. Repeat at `--hz 8000000` and with `-r 0` (as fast as the Pi can go). Note the frames/s reached.

- [x] 10000 frames without a single error at 4 and 8 MHz.
- [ ] Turnaround (NSS rising to DRDY high) under 200 µs. (max 454 µs, see result)

Result: 2026-12-01, 0.4.0, PASS. Pi: 1000 frames at 200/s, 4 MHz: CRC errors 0, ack_seq mismatches 0, ack not OK 0, seq gaps 0, DRDY timeouts 0. H562 over the whole session: `transfers 21000, valid 21000, short 0`, all error counters 0, re-arm fails 0. Turnaround last 232 µs, **max 454 µs: above the 200 µs target**. No effect at these rates (a frame every 5 ms), to be profiled before L5 raises the rate.

### L4-5 Bad frames are rejected, the link realigns

Turn `linkmon` on at the console to see each frame. On the Pi, one at a time:

| Pi command | Expect on the Pi | H562 `link` counter that goes up |
| --- | --- | --- |
| `badcrc` | `BAD_CRC` | bad crc |
| `badlen` | `BAD_LEN` | bad len |
| `badkey` | `BAD_KEY` | bad key |
| `unknown` | `UNKNOWN_TYPE` | unknown type |
| `short` | `SHORT`, then `OK` on the next POLL | short |

Afterwards `poll -n 1000` must `PASS` again (no lasting misalignment). `linkmon` again to turn it off.

- [x] Each bad frame gets its own ACK code and counter; the next good frame is handled normally.

Result: 2026-12-01, 0.4.0, PASS.

### L4-6 Parameters over SPI

1. Pi: `list`: 16 values, all `[OK]`, same as `param list` on the console.
2. `set track_width 420` → `420 [OK]`. Console `param get track_width` shows 420.
3. `set track_width 5` → `[RANGE]` with the old value 420. `set 0 2` → `[READONLY]`. `get 99` → `[UNKNOWN]`.
4. `save` → `SAVE_PARAMS: OK`. Power-cycle the HAT. Pi `get track_width` → 420.
5. Restore: `set track_width 400`, `save`.

- [x] GET / SET / SAVE work over SPI with the right status codes, the value survives a power cycle.

Result: 2026-12-01, 0.4.0, PASS.

### L4-7 Robot commands at L4

1. Pi `arm` → `REFUSED`. `drive 200 0` → `REFUSED`. The wheels do not move (`drv` on the console).
2. Pi `estop` → `OK`. Console `drv`: all four nodes `estop`. LED_3 blinks 1-2. Pi `status`: faults DRV1..4_FAULT.
3. Pi `clear` → `OK`. Nodes back to `disabled`, LED_3 dark, Pi `status` faults `none`.
4. Pi `reboot` → `OK`. The console prints the boot banner within about 50 ms, reset cause `software`. The Pi's next
   `status` works without restarting the script.

- [x] Motion refused, ESTOP and CLEAR reach the drivers, REBOOT works.

Result: 2026-12-01, 0.4.0, PASS.

### L4-8 Telemetry follows the hardware

Pi `watch` (5 lines/s) while you do the following:

1. Console `drvspeed 0 160 10`: wheel rpm about 160 on all four, positions counting, `|I|` from the emulator.
2. Tilt the HAT: `acc` changes, gyro moves while you turn it.
3. Pull the IMU CS wire: `IMU_FAIL` within a second; plug back: gone.
4. F103 `emu 2 off`: `DRV2_OFFLINE`, `drv 0xD`. `emu 2 on`: back to `0xF`, fault gone.
5. Console `wdtstall`: the board resets; Pi `status` then shows `WDT_RESET`. Pi `clear` removes it.

- [x] Each change shows up in the telemetry within a second and clears by itself (WDT_RESET by CLEAR_FAULTS).

Result: 2026-12-01, 0.4.0, PASS.

### L4-9 Everything at once

1. Console: `imu reset`, `drv clear`, `link clear`.
2. Pi: `poll -n 20000 -r 500` and, while it runs, console `drvspeed 0 160 10`.
3. Pi reports `PASS`. Console: `imu` late 0 or a handful, bus errors 0; `drv` refused 0, crc-err 0; `stat` CAN
   rx dropped 0, tx dropped 0; `link` short 0 and all errors 0. `top`: no stack below 50 words.

- [x] SPI at 500 frames/s, CAN at full load and the IMU at 1 kHz together, nothing lost.

Result: 2026-12-01, 0.4.0, PASS. Nothing lost on SPI, CAN or the IMU with all three at load.

---

## L5: control (state machine, kinematics, fault manager)

Files: `App/control/ctl_core.*` (pure C: kinematics, ramps, tilt, faults, state machine), `App/app/control_task.*`
(100 Hz task, priority 5), `App/app/link_app.c` (SPI commands now go to the control task), new console commands in
`App/app/link_console.c`, `tools/pi_link/elena_link.py` (`arm`, `disarm`, `drive`, `wheels`, `teleop`).
Firmware version `0.5.1`. The equations are in the control write-up (`docs/control_math.html`, open it in a browser).

What changes for you:

- The control task sends SPEED_CMD to every fitted driver **all the time** (100 Hz), MODE coast while DISARMED, brake
  in FAULT / ESTOP. So `drv` shows `tx` counters climbing even when nothing moves, and the drivers never hit their
  own command timeout.
- **Only one link owns motion** (`ctl spi` default, `ctl uart` for the console). ESTOP, CLEAR and disarm work
  from both.
- The L3 commands that talk to the drivers directly (`drvspeed`, `drvduty`, `drvctl`, `drvenc`, `drvparam`,
  `cantx`, `canburst`, `canping`, `canmode`, `selftest`) only run while **not ARMED**; the control task pauses its
  CAN output while they run. After `selftest` (CAN loopback for a moment) run `clear`.
- **D5 (LED_2) is the ARMED LED**: steady on while ARMED; while disarmed it still flickers on console RX.
- The IWDG is now kicked only while the control task is stepping: a stalled control task resets the MCU.
- `spare15` (parameter 15) is now `wheel_invert`: bit n-1 set = wheel n's setpoint is negated (motor mounted
  mirrored). Default 0. Your saved block keeps working.

Host-side unit tests: `ctest` now runs 5 tests; the new `ctl` test (37 checks) covers the kinematics (spec example
500 mm/s, -0.2 rad/s gives left 68.75 rpm, right 58.57 rpm), saturation keeping the turn radius, ramps, tilt, and
every fault scenario below on a simulated clock.

Setup as in L4: F103 emulator `emu 0 on`, IMU on 3.3 V, Pi on the header. `param list` must show the defaults
(track_width 400, wheel_diam 150, max_wheel_rpm 300, accel_max 1000).

Numbers to expect with the defaults (D = 150 mm, W = 400 mm): 1 rpm = 7.854 mm/s of wheel surface.
`drive 500 0` gives 63.66 rpm (setpoint 637) on all wheels; `drive 0 1000` (1 rad/s spin) gives -25.46 / +25.46 rpm
(left / right); `drive 500 -200` gives left 68.75, right 58.57 rpm. Acceleration 1000 mm/s² means 0 to 500 mm/s in
0.5 s.

### L5-1 Boot and idle output

1. Flash, reset. Banner `0.5.1`, self-test passes. `top`: new task `ctrl`, stacks fine.
2. After 2 s: `status` says `state DISARMED, motion owned by SPI (Pi)`, faults none (or only PARAM_INVALID if you
   never saved, `param save` once), `output: mode coast`, `control step max` under 100 µs.
3. `drv`: all four nodes `online yes`, `disabled`, `tx` counters rising about 100 per second each.
4. Wait 10 s: no node goes to fault (no command timeout on the emulator), LED_3 dark.

- [ ] DISARMED with coast commands streaming, nothing faults by itself.

Result:

### L5-2 ARM and DISARM from the console

1. `arm` → `ARM refused: this link does not own motion`. `ctl uart` → `motion owned by UART (console)`.
2. `arm` → `ARMED`. D5 steady on. `drv`: nodes `enabled`. `status`: `mode speed`, setpoints 0.
3. `drvspeed 1 50 1` → `refused while ARMED`. `ctl spi` → `refused while ARMED`.
4. `disarm` → nodes `disabled`, D5 off, `mode coast`.

- [ ] Ownership enforced, ARM enables the drivers, DISARM disables them.

Result:

### L5-3 Driving and the kinematics

1. `ctl uart`, `arm`, `stream 5`.
2. `drive 500 0 3`: the stream shows `vx` climbing 0 → 500 in about 0.5 s, `rpm1..4` about 636 (63.6 rpm, the
   emulator follows the setpoint). After 3 s it ramps back to 0 in 0.5 s.
3. `drive 0 1000 3`: wheels 1 and 3 about -255, wheels 2 and 4 about +255 (spin left / counter-clockwise).
4. `drive 500 -200 3`: wheels 1, 3 about 688, wheels 2, 4 about 586 (right turn, the spec example).
5. `drive 5000 0 2`: clamped, all wheels 3000 (300 rpm = max_wheel_rpm).
6. `wheel 2 60 2`: only wheel 2 at 600, others 0. `stream 0`, `disarm`.

- [ ] Wheel speeds match the numbers above within the emulator's resolution; ramps take the expected time.

Result:

### L5-4 Stale command

1. `arm`, `stream 5`, `drive 300 0` (once, no seconds).
2. About 200 ms later: faults show `CMD_STALE` (0x2), vx ramps 300 → 0, state stays ARMED.
3. `drive 300 0 2`: CMD_STALE gone while commands keep coming. `stream 0`, `disarm`.

- [ ] A missing command stops the robot without disarming it.

Result:

### L5-5 E-stop and clear

1. Console (owns motion): `arm`, `drive 300 0 10`. While it runs, on the Pi: `python3 elena_link.py estop` → OK.
   The console run ends with `refused (no longer ARMED)`.
2. `status`: `ESTOP`, faults `ESTOP`, mode brake; `drv` nodes `estop`; LED_3 code 1-2.
3. `arm` → refused (`not DISARMED`). `clear` → `state DISARMED`, faults none within about 0.3 s; nodes `disabled`.
4. Console `estop` (DISARMED is fine) → ESTOP. Pi `clear` → DISARMED.

- [ ] E-stop from either link stops everything and latches until CLEAR.

Result:

### L5-6 Driver lost while driving

1. `arm`, `drive 300 0 10`. During the run, F103 `emu 2 off`.
2. Within 30 ms (one or two control steps): `FAULT`, faults `DRV2_OFFLINE`, all wheels mode brake.
3. `clear` while node 2 is still off: stays FAULT. `emu 2 on`, `clear`: DISARMED.

- [ ] One silent driver brakes all four; the fault only clears once the driver is back.

Result:

### L5-7 Tilt

1. DISARMED, board flat. Tilt it more than 30° and hold: after about 0.3 s (filter + 200 ms) `TILT`, state FAULT.
2. A quick knock or a short tilt (under 0.2 s) must NOT trigger it.
3. Level again, `clear` → DISARMED.

- [ ] TILT needs a sustained tilt and clears with CLEAR_FAULTS.

Result:

### L5-8 Bus voltage

1. `param set uvlo 25` (the emulator reports 24.00 V): `VBUS_LOW` after 100 ms, FAULT.
2. `param set uvlo 20`, `clear` → DISARMED. `param set ovp 23` → `VBUS_HIGH`, FAULT.
   `param set ovp 30`, `clear`.
3. Do not `param save` the test values.

- [ ] Both limits trip and clear.

Result:

### L5-9 Driving from the Pi

1. Console `ctl spi`. Pi: `python3 elena_link.py drive 300 0 -t 3 --arm`: ARM OK, the printed lines show state ARMED
   and wheel speeds about 38.2 rpm (300 mm/s), refused 0, DISARM OK at the end.
2. Console `drive 300 0` → refused (SPI owns motion).
3. Pi `python3 elena_link.py teleop`: w/a/s/d change the wheel speeds as expected, space stops, q disarms.
4. Pi `wheels 60 60 60 60 -t 2 --arm`: all wheels about 60 rpm.

- [ ] Pi arms, drives, and disarms; the console cannot interfere.

Result:

### L5-10 Host timeout (needs a rebuild)

1. In `config.h` set `CFG_HOST_WDT_ENABLE 1`, build and flash. `ctl spi`.
2. Pi `arm` (the script exits right after). 500 ms later the console `status` shows `HOST_TIMEOUT`, DISARMED.
3. Pi `arm` → REFUSED. Pi `clear`, then `arm` → OK. Pi `disarm`.
4. With the console owning motion (`ctl uart`) the Pi may be silent: no HOST_TIMEOUT.
5. Put `CFG_HOST_WDT_ENABLE` back to 0 for bench work if you like (1 is the setting for the robot).

- [ ] Losing the Pi stops and disarms the robot; it does not re-arm by itself.

Result:

### L5-11 Turnaround profile and full load

1. `link clear`. Pi `poll -n 10000 -r 500`, then H562 `link`. Note the new line
   `turnaround worst case by step: wake .., wait for SPI done .., handle + build .., re-arm DMA ..`.
   Target: `turnaround max` under 200 µs (telemetry is now copied from the control task's snapshot).
2. Pi `teleop` for one minute of driving while console `imu reset`, `drv clear` were done before.
   Afterwards `imu` late 0 or a handful, `drv` refused 0, `link` errors 0, `status` control step max under 200 µs.

- [ ] Turnaround numbers recorded; nothing lost with control, SPI, CAN and IMU all running.

Result:

### L5-12 Wheel directions (real drivers only)

On the real robot, wheels off the ground: `ctl uart`, `arm`, `wheel 1 20 2`, then 2, 3, 4. Each wheel must turn
**forward** (robot would move forward). For every wheel that turns backwards, set its bit in `wheel_invert`
(wheel 1 = 1, 2 = 2, 3 = 4, 4 = 8; e.g. right side mirrored = 10), `param save`, repeat. With the emulator:
`param set wheel_invert 10` then `drive 300 0 2` gives setpoints +, -, +, - (check with `status`); set it back to 0.

- [ ] All four wheels turn forward for a positive command.

Result:

### L5-13 Test mode with fewer drivers

Lift the wheels off the ground if real drivers are connected. Emulator: `emu 0 off`, `emu 1 on`, `emu 2 on`.

1. Flash 0.5.1 over 0.5.0. `param list`: your saved values are still there, `drv_fitted` is 15, no PARAM_INVALID.
2. With only drivers 1 and 2 connected: `status` shows `DRV3_OFFLINE DRV4_OFFLINE`, FAULT.
3. `drvset 1 2` → `saved`, `fitted: 1 2`, the TEST MODE warning and the hint to type `clear`. `clear` → DISARMED.
   LED_3 no longer shows 1-1.
4. `ctl uart`, `arm` → `ARMED` plus the warning. `drive 200 0 3`: drivers 1 and 2 turn.
   Afterwards `drv` twice: `tx-cmd` rises only for 1 and 2.
5. `wheels 30 -30 0 0 3`: driver 1 forward, driver 2 backward. `wheels 30 30 30 0 3` and `wheel 3 30` → refused.
6. `drvset all` → refused while ARMED. `disarm`.
7. `drvset 1`, `arm`, `drive 200 0` → refused (no right wheel). `wheel 1 30 2` works. `disarm`.
8. `drvset 1 2`, `reboot`: the TEST MODE warning prints above the prompt and there is no DRVn_OFFLINE.
9. `ctl uart`, `arm`, `wheel 1 30 10`, then disconnect driver 2: FAULT, driver 1 brakes. Reconnect, `clear`.
10. `drvset 2`: `status` still shows the bus voltage. With all four drivers back: `drvset all`, `clear`, no warning left.

`drvspeed` and `drvduty` on one driver leave the others without commands, so another fitted driver goes OFFLINE
meanwhile: type `clear` before `arm`.

- [ ] Two drivers arm and drive, the setting survives a reboot, and a lost fitted driver still stops the others.

Result:

### L5-14 Protection limits

With the emulator (24 V, driver 35 °C, no motor sensor, small made-up current).

1. `protect`: uvlo 20, ovp 30, ocp / otp_drv / otp_mot `off`, live voltage, current and driver temperature.
2. `param set uvlo 35` → refused, uvlo must be below ovp. `param set ovp 15` → the same. `param set ovp 99` → out of range.
3. `param set uvlo 25`, `status`: `VBUS_LOW`, FAULT. `param set uvlo 20`, `clear` → DISARMED.
4. `param set otp_drv 30` → `DRV_OVERTEMP` after 0.5 s. `param set otp_drv 0`, `clear`.
5. `param set ocp 0.3`, `ctl uart`, `arm`, `drive 500 0 3` → `OVERCURRENT`, FAULT, brake (the emulator reports about
   0.6 A at 64 rpm). `param set ocp 0`, `clear`.
6. Pi: `elena_link.py set uvlo 35` → `CONFLICT`, value unchanged.
7. Set the real limits for your battery, motors and drivers, `param save`, `reboot`, `protect`: they are still there.

- [ ] Each limit trips, clears, and survives a reboot.

Result:
