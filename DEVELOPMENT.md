# Development notes

For whoever continues this project: layout, build, the protocol rules all sketches share, and the
hardware/platform details that are easy to break. The user-facing overview is `README.md` (Vietnamese).

## What this is

UWB indoor positioning. A tag (custom STM32F103RCT6 board + DWM3000) runs single-sided
TWR against several anchors (DWM3000 or DWM1000) in a fixed 25 ms frame, compensates (`scale·d − bias`)
median-5 + IIR + 2 cm dead band filters each range on the tag, and prints `DIST <id> <filtered m> m raw <raw m> t <ms> rf <m>` (USB only; t = millis() of that range, same clock as IMU;
raw uses a low-passed SS-TWR clock offset per anchor since v3.6, rf the per-reply offset as before, for comparison).
An MPU6050 on the tag (I2C1 PB6/PB7) is read at 100 Hz between exchanges: `IMU <t_ms> ax ay az gx gy gz` (g, deg/s).
`Tools/uwb_tracker/uwb_tracker.py` (Python, the only tracker) reads those lines and draws a 2D map from a UWB + IMU EKF:
quaternion attitude -> gravity removal -> 8-state EKF `[x, y, vx, vy, d_yaw, b_ax, b_ay, b_gz]` predict, raw ranges
compensated on the PC, NLOS weighting, ZUPT, yaw auto-alignment; no IMU lines -> UWB-only CV fallback. It runs on the
tag clock. `imu_check.py` checks the IMU offline first.

Layout:
- `Libraries/Dw3000` — Arduino library `DW3000`: Decawave DW3000 C0 driver (API 04.00.00) + platform layer.
  Examples: `uwb_tag`, `uwb_anchor_dw3000`, `debug_board_test`, `debug_radio_link`, `debug_imu`.
- `Libraries/Dw1000` — Arduino library `DW1000`: low-level part of thotro/arduino-dw1000 + STM32 bit-bang SPI.
  Example: `uwb_anchor_dw1000`.
- `Tools/uwb_tracker` — `uwb_tracker.py` (app: sources, config, map), `uwb_imu_ekf.py` (EKF + `FusionTracker`),
  `attitude_filter.py`, `imu_check.py` (still/move tests of the IMU), `anchors.json` (anchor positions by ID; filter
  settings default to `DEFAULTS` in `uwb_tracker.py`), `evaluate.py` / `report_figures.py` (log vs. true path, thesis figures),
  `calibrate.py` (bias/scale per tag-anchor pair from static logs at taped distances, leave-one-out;
  `--validate` checks a config at known 2D points).
- `install_libraries.bat` — junctions both libraries into `Documents\Arduino\libraries`.

## Build and flash

No build system or tests. Check a change by compiling every affected example:

```
arduino-cli compile --fqbn STMicroelectronics:stm32:GenF1:pnum=GENERIC_F103RCTX,usb=CDCgen Libraries/Dw3000/examples/uwb_tag
arduino-cli compile --fqbn esp32:esp32:esp32   Libraries/Dw3000/examples/uwb_anchor_dw3000
arduino-cli compile --fqbn esp32:esp32:esp32c3 Libraries/Dw1000/examples/uwb_anchor_dw1000
```

arduino-cli ships with the IDE at `E:\Arduino IDE\resources\app\lib\backend\resources\arduino-cli.exe`.
The libraries resolve through the junctions in `Documents\Arduino\libraries`; if a build behaves like
old code, check that those are still junctions to this repo. Custom boards upload over SWD (ST-Link,
`upload -p COMx` works, the port is only used to find the board); ESP32 boards over their COM port.
Custom boards log on their own USB CDC port; open it with DTR set or the sketch waits/loses the banner.

## Protocol invariants (tag and both anchor sketches must agree)

- Radio: channel 5, PLEN 128, PAC8, code 9, **SFD 0 (IEEE 8-symbol)** so the DWM1000 decodes it, 6.8 Mb/s, STS off.
- Poll (12 B incl. CRC): `41 88 seq CA DE dst src E0`. Resp (20 B incl. CRC): `41 88 seq CA DE dst src E1 poll_rx_ts(4) resp_tx_ts(4)`.
  Addresses 16-bit LE; anchors 1.., tag 100. The anchor copies seq; the tag checks seq, dst, src and func.
- Anchors reply exactly `REPLY_DELAY_US` = 3000 after the poll RX timestamp. The custom board needs 1.9 ms
  of prep with `DW3000_STM32_BB_LOOPS` 2 (DW1000 anchor: DX_TIME = poll RX ts + delay, not `setDelay()`, which counts
  from now). Tag: RX opens 2000 uus after TX, timeout 4000 uus; a miss is retried at once (`max_tries`, cmd `r`).
- The DW3000 response buffer is 20 bytes: 19 clips the TX timestamp. The DW1000 library's
  `getDataLength()` excludes the 2 CRC bytes (poll = 10).
- TX power adapts (tag v2.5 / DW3000 anchor v2.2): the tag steps each anchor through `PWR_LADDER` {0x48, 0x80, 0xC0, 0xFD}
  (up on a miss, wrapping to the bottom; down after 20 replies above -75 dBm), start 0x48 for DWM3000, 0xC0 for DWM1000.
  `0xC0` saturates a nearby DWM3000 so it never decodes. The DW3000 anchor replies at 0xFD when the poll is below
  -85 dBm, else at its low `TX_POWER` (0x48 STM32, 0x80 WROOM). RX level = DW3000 manual 4.7.2 (IP_DIAG_1/12, DGC 0x30060).
- Antenna delay: DW3000 16385, DW1000 16436 (not calibrated per module yet; `bias_m` in `anchors.json` covers it).

## Platform details that are easy to break

- **DW3000 pins are compiled into the library** (`src/dw3000_board_config.h`); a sketch `#define` does not reach the `.cpp`.
- **STM32 uses bit-banged SPI** in both libraries. STM32 hardware SPI read the DEV_ID but corrupted every other
  command byte. DW3000: `DW3000_STM32_BB_LOOPS` (2 on the custom board, error-free tested).
  DW1000: MISO is sampled before the rising edge; GPIO registers are written directly and the wait drops to
  `DW1000_STM32_BB_FAST_LOOPS` 0 after PLL lock, else the reply prep (now ~2.1 ms) misses the 3 ms delay.
- Bit-banged SPI sometimes returns glitch reads: read `SYS_STATUS` twice and drop reads with the top bits set or
  the `0xCA03` pattern (`read_status()` in the DW3000 sketches). Keep that filter.
- STM32 F103xE: `SystemClock_Config` in `dw3000_port.cpp` runs from the 8 MHz crystal (72 MHz, USB 48 MHz) and
  falls back to HSI. `dw3000_clock_from_hse` reports which.
- Console: `test_run_info()`. STM32: USART1 PA9/PA10, mirrored to USB CDC. ESP32: Serial, or `printf` when USB CDC
  On Boot is off (ESP32-C3).
- RSTn is open-drain: drive low, release to `INPUT_PULLUP`, never drive high.
- The DW1000 anchor must re-arm RX after an RX error (`attachReceiveFailedHandler` + watchdog); without it one bad
  frame from other UWB traffic stops the receiver for good. Also attach the timeout handler (an SFD timeout stops RX too)
  and keep the watchdog at 10 ms: at 50 ms its ~0.7 silent RX stops/s cost ~3% of the polls.
  Never call `DW1000.handleInterrupt()` on a timer without a pending event: it reads SYS_STATUS once and then
  clears every bit, so a frame finishing in between is wiped and RX stays idle (v2.4 lost ~9% of the polls this
  way; v2.5 checks the status first, `rearm` went 1005 -> 0, anchor 2 replies 99.8%).
- ESP32-WROOM GPIO 6–11 are flash pins.
- IMU on the tag: the board-B MPU6050 reads +0.46 g on Z at rest, so `IMU_ACC_OFF/SCALE` in `uwb_tag` are
  per module (6-face run with `debug_imu` `a`). The Wire library waits 100 ms per transfer on a stuck bus,
  so the tag stops the IMU after one slow failure; an IMU read (~0.53 ms) is in the retry budget.
- Arduino puts its generated prototypes above the first function: a struct used in a function signature
  must be declared before every function, or the build fails with "cannot be used as a function".
- With 3 anchors a 25 ms frame has no room for a retry (a miss costs ~6.5 ms); `retries skipped` counts them.

## Hardware history (for debugging)

- A module that runs "sometimes" was every time a supply problem: the open GND pin of header J7/J8
  on board A (module GND floated 1–2 V), contact resistance on board C, or a wiring mistake on the test stations.
  Measure module GND vs. board GND and the module's 3V3 before blaming code.
- DWM3000 VDD readings from the chip (~4.65 V) are an OTP reference error, not the real supply.
- The range bias of a tag-anchor pair moved ~10 cm between days (2026-12-01 vs. 12-03, tag v3.6):
  run `calibrate.py` in the same session as an evaluation run.

## Conventions

- Sketches: `#define APP_NAME "… vX.Y"`, bump the version when you change a sketch. Fatal errors go to `halt("…")`.
  Init order: `UART_init` → `spiBegin` → `spiSelect` → poll IDLE_RC/DEV_ID → `dwt_initialise` → `dwt_configure` →
  `dwt_configuretxrf` → `spiSetFastRate`.
- Comments are short and say why (often a hardware quirk). Keep platform code in `dw3000_port.cpp`,
  `dw3000_uart.cpp`, `dw3000_mutex.cpp`, `dw3000_board_config.h`, behind `#if defined(ARDUINO_ARCH_*)`.
- The vendor files (`dw3000_device_api.*`, `dw3000_regs.h`, `dw3000_vals.h`) stay unmodified unless a fix belongs there.
