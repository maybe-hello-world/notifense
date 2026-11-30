# Repository Guidelines

## Project Overview & Hardware

Notifense is a battery-powered iOS haptic notification wearable built on a **Seeed Studio XIAO nRF52840 Sense**, a **DRV2605L** I2C haptic driver (`0x5A`, SDA pin `4`, SCL pin `5`), an **LRA** motor, and a **100 mAh 1-cell LiPo** battery. The firmware pairs directly with an iPhone over BLE using **Apple Notification Center Service (ANCS)** (no companion app required), plays per-app/category/default haptic patterns, exposes the **BLE Battery Service**, and minimizes idle draw on the 100 mAh cell.

## Project Structure & Module Organization

The deployable firmware lives under `src/` as focused header/implementation module pairs:

- `src/main.cpp` — Entry point (`setup()` / `loop()`), line-buffered serial command dispatch, and the `ENABLE_OPTIONAL_LED_FEEDBACK` toggle.
- `src/ble_manager.{h,cpp}` — Adafruit Bluefruit peripheral setup, Apple-compliant low-power GAP & advertising parameters, Just Works bonded pairing, ANCS discovery/subscription with reconnect cleanup recovery (`CleanupAwareBLEAncs`), and BLE Battery Service (`0x180F`, Level `0x2A19`, Status `0x2BED`).
- `src/notification_processor.{h,cpp}` — ANCS attribute loading/logging and notification-to-haptic policy. Editable rules (`APP_HAPTIC_RULES`, `CATEGORY_HAPTIC_RULES`, `decideNotificationAction`) are kept at the top of `notification_processor.cpp`, separated from internal parsing/logging below.
- `src/haptic_manager.{h,cpp}` — Thread-safe 32-item DRV2605L LRA playback queue and `Standby` / `Playing` / `AwaitingStandby` state machine with timeout recovery.
- `src/battery_manager.{h,cpp}` — BQ25101 50 mA charger setup, VBAT ADC sampling, and piecewise-linear LiPo SoC estimation.
- `src/power_manager.{h,cpp}` — Powers down unused XIAO Sense peripherals at boot (LSM6DS3TR-C IMU, PDM microphone, and GD25Q16C external QSPI flash deep power-down).
- `src/voltage_history.{h,cpp}` — In-RAM battery-only discharge ring buffer (576 samples, 15-minute interval) that resets on USB disconnect and freezes on USB reconnect, dumping CSV via serial command `V`.
- `src/crash_log.{h,cpp}` + `noinit.ld` — Retained `.noinit` RAM flight recorder (160 events + phase breadcrumbs + stack high-water marks), 30 s hardware watchdog (`NRF_WDT`), Cortex-M4 fault/WDT ISR register capture (`PC`/`LR`/`CFSR`), and `InternalFS` persistence (`/crash/0.bin`..`3.bin`, written only after abnormal resets).
- `src/diagnostics.{h,cpp}` — Active-low RGB status LED control (`LedFeedback::Essential` vs `LedFeedback::Optional`), hex formatting, and `fatalError()` (resets cleanly if triggered after `setup()` so `crash_log` persists the fault).

`examples/` holds standalone diagnostic and legacy prototype sketches (`ble_main.cpp`, `check_0x5A.cpp`, `drv2605_test.cpp`, `full_android_v1.cpp`, `full_initial.cpp`). They are reference sketches, not part of the normal build; note that several older sketches target the legacy `ArduinoBLE` stack rather than Bluefruit.

`platformio.ini` defines the single environment `xiaoblesense_arduinocore_mbed`. Despite the legacy environment name, it targets `board = xiaoblesense_adafruit` on `maxgerhardt/platform-nordicnrf52` (Adafruit nRF52 Arduino core + Bluefruit + Nordic S140 SoftDevice + FreeRTOS) and pins `lewisxhe/SensorLib` and `adafruit/Adafruit SPIFlash`. Treat `.pio/` and generated `.vscode/` metadata as local artifacts; do not commit them.

## Architecture & Hardware Constraints

- **Concurrency**: SoftDevice/BLE/ANCS callbacks and `loop()` run on different FreeRTOS tasks. Cross-task state must remain synchronized (`std::atomic` connection generation state in `ble_manager.cpp`; FreeRTOS mutex `hapticMutex` in `haptic_manager.cpp`).
- **Startup order in `setup()`**: `crashLog::earlyInit()` runs first (reads raw `NRF_POWER->RESETREAS` and snapshots retained `.noinit` RAM before SoftDevice/modules start). `bleManager::begin()` (which initializes Bluefruit / S140 SoftDevice and mounts `InternalFS`) must run before `crashLog::begin()` and `voltageHistory::begin()`. `diagnostics::turnLedsOff()` runs after third-party library init, followed by `crashLog::markRunningAndStartWatchdog()`.
- **Battery & charger safety**: Leave `CHARGING_CURRENT_PIN` (pin `22` / P0.13 `HICHG`) as `INPUT` to keep 50 mA charging for the 100 mAh cell. Keep `VBAT_ENABLE` driven `LOW` (Seeed warns against driving it high while charging).
- **Power management**: DRV2605L must return to `HapticMode::STANDBY` after playback; optional LED feedback stays off by default (`ENABLE_OPTIONAL_LED_FEEDBACK = false`), leaving only essential LEDs (searching, errors, low battery).
- **Apple BLE constraints**: GAP connection interval, slave latency, and supervision timeout in `ble_manager.cpp` are checked with `static_assert` against Apple's accessory guidelines; keep those assertions satisfied when tuning power/latency.

## Build, Upload, and Development Commands

Run commands from the repository root with PlatformIO Core installed:

- `pio run -e xiaoblesense_arduinocore_mbed` compiles the firmware.
- `pio run -e xiaoblesense_arduinocore_mbed -t upload` builds and flashes a connected XIAO nRF52840 Sense.
- `pio device monitor` opens the serial console (`platformio.ini` defaults to 9600 baud, local echo, and `send_on_enter`).
- `pio run -t clean` removes generated build output.

Interactive serial commands (require Enter): `B` (battery status), `V` (voltage history CSV), `L` (live flight recorder & stack watermarks), `D` (dump saved crash/freeze reports from flash), `X` (clear saved crash reports), `C` (clear BLE bonds while disconnected), `R` (clean ANCS/BLE reconnect retry), `P[1-123]` (play DRV2605 effect, default `1`), `H` (help).

The recommended VS Code extension is PlatformIO IDE. Keep board, framework, monitor, and dependency changes in `platformio.ini`, not generated editor files.

## Coding Style & Naming Conventions

- Use four-space indentation for C++ and match brace placement in the file you touch (Allman style for functions, K&R for control flow).
- Naming: `snake_case` filenames (`ble_manager.{h,cpp}`), `lowerCamelCase` module namespaces, functions, and variables (`hapticManager::playEffect`, `activeConnectionState`), `PascalCase` types and enums (`AncsSetupState`, `AppHapticRule`), and `UPPER_SNAKE_CASE` constants and hardware identifiers (`SENSOR_SDA_PIN`, `ENABLE_OPTIONAL_LED_FEEDBACK`).
- Keep file-local state and helpers inside an anonymous `namespace { ... }` and prefer `F(...)` flash strings for serial logs.
- Keep `setup()` and `loop()` concise by delegating to module `begin()`/`update()` helpers. Comments should explain hardware constraints or protocol behavior, not restate code. No formatter or linter is configured, so avoid unrelated reformatting.

## Testing Guidelines

There is no automated test suite or coverage threshold. Every change must compile with `pio run -e xiaoblesense_arduinocore_mbed` and be verified on the target board. Exercise affected flows as applicable: iOS BLE pairing/bonding and ANCS reconnect recovery, notification-to-haptic rule matching, BLE Battery Service updates (`0x180F`/`0x2A19`/`0x2BED`), DRV2605L LRA playback/standby transitions, peripheral power-down, and serial commands (`B`, `V`, `C`, `R`, `P[1-123]`, `H`). Use `examples/` for isolated hardware checks and note build plus on-device validation in pull requests.

## Commit & Pull Request Guidelines

Recent history uses concise conventional commits (`feat:`, `fix:`, `refactor:`, `docs:`) with lowercase subjects (e.g., `fix: improve BLE connection handling and logging`). Keep commits focused. Pull requests should explain the motivation, summarize behavior changes, link relevant issues, and list build plus on-device validation (including serial logs or hardware photos when helpful).
