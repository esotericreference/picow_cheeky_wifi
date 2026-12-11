# picow_cheeky_wifi

A Rotating Broadcast of Silly SSIDs that Appear and Disappear — engineered for **ultra-low-power multi-month battery runtime** on the **Raspberry Pi Pico W** (`RP2040` + Infineon `CYW43439`).

---

## What It Does

`picow_cheeky_wifi` turns a stock Raspberry Pi Pico W into a self-contained, battery-friendly "ghost" Wi-Fi beacon. In its default operational mode, the board wakes up every **75–105 minutes** (fuzzed around a 90-minute mean), spins up a realistic WPA2-AES 2.4 GHz Wi-Fi Access Point for **30 seconds**, and vanishes back into sub-milliamp silicon deep sleep (`~0.56 mA` sleep / `~0.79 mA` operational average — over **100 days** on a thin `2,000 mAh` cell).

Every single wake looks like a completely different access point:

- **32-SSID Non-Repeating Shuffled Deck:** Fisher-Yates shuffle across 32 cheeky SSIDs (`"The LAN Before Time"`, `"FBI Surveillance Van #42"`, `"Get Off My LAN"`, `"Tyrell Corp Voight-Kampff"`, `"New England Clam Router"`, etc.), with boundary de-duplication so back-to-back deck reshuffles never repeat the same name twice.
- **Randomized BSSID on Every Wake:** Built with `CYW43_USE_OTP_MAC=0` and a wrapped `cyw43_hal_get_mac()`, the firmware generates a fresh hardware-entropy-seeded random 48-bit **Locally Administered Unicast MAC** (`byte[0] = (rand & 0xFC) | 0x02` via `pico_rand`) on every wake, preventing Wi-Fi scanners from correlating consecutive wakes to one hardware MAC.
- **Shuffled 2.4 GHz Center Channel (`1–11`):** Fisher-Yates channel deck across all 11 legal US 2.4 GHz channels (`2412–2462 MHz`), guaranteeing consecutive broadcasts never share the same channel.
- **Per-Wake Random 20-Character WPA2-AES Passphrase:** Advertises genuine `WPA2-AES-PSK` RSN beacons without letting curious devices associate, while linking against `pico_cyw43_arch_none` (zero `lwIP` TCP/IP or DHCP overhead).

---

## Runtime Mode Switching via Onboard `BOOTSEL` Button

No external buttons or jumpers are needed. The onboard **`BOOTSEL` button** (wired to `QSPI_SS`) acts as a live runtime mode switch — capable of waking the RP2040 **instantaneously** even out of the middle of a 90-minute deep sleep or a `0 Hz` zero-clock `DORMANT` state.

After waiting for button release (so your finger is off the button and not covering the adjacent LED), the onboard green LED plays a clean mode signature and then stays **off** to conserve power:

| Order | Mode | LED Signature | Radio & RP2040 Behavior |
| :---: | :--- | :--- | :--- |
| **1** *(Default)* | **`OPERATIONAL`** | **1 blink** (`150 ms` on / `150 ms` off) | `30 s` broadcast / **`75–105 min` fuzzed** `XOSC`-off `0.90 V` deep sleep (`~0.79 mA` avg) |
| **2** | **`ALWAYS_ON`** | **2 blinks** (`150 ms` on / `150 ms` off) | Holds **one** randomly selected SSID + BSSID + channel continuously (USB CDC stays online when `VBUS=1`; RP2040 freezes in `0 Hz` `DORMANT` on battery while `CYW43439` beacons) |
| **3** | **`TEST_30_30`** | **3 blinks** (`150 ms` on / `150 ms` off) | `30 s` broadcast / **`30 s`** `XOSC`-off `0.90 V` deep sleep, rotating SSID + BSSID + channel every cycle |
| **4** | **`WIFI_OFF`** | **4 fast chirps** (`45 ms` on / `55 ms` off) | `CYW43439` hard-off (`WL_REG_ON=0`) + RP2040 **`0 Hz` zero-clock `DORMANT`** until `BOOTSEL` wraps back to `OPERATIONAL` |

### How `BOOTSEL` (`QSPI_SS`) Sharing Works Safely with XIP Flash

Because `BOOTSEL` pulls the flash chip-select line (`QSPI_SS`) low through a `1 kΩ` resistor against Pico W's external `10 kΩ` pull-up (`R1`), touching `QSPI_SS` from flash-resident code would crash XIP instruction fetches. `low_power.c` handles all three power states safely from non-striped **`SRAM0`**:

1. **Awake / USB Service Window (`sample_bootsel_sram`):** Masks interrupts for `~4.2 µs` at `125 MHz`, overrides `QSPI_SS` output enable to `DISABLE` (`io_qspi_hw->io[1].ctrl`), reads bit `1` of `sio_hw->gpio_hi_in`, and restores `OEOVER = NORMAL` before returning to XIP flash.
2. **Timed `90 min` RTC Deep Sleep (`deep_sleep_wfi_sram`):** While XIP cache is powered down and no flash fetches can occur, floats `QSPI_SS` onto its `10 kΩ` pull-up (keeping the W25Q16JV flash deselected at `3.3 V`) and arms combinational `IO_QSPI_PROC0_INTE_GPIO_QSPI_SS_LEVEL_LOW_BITS` (`IO_IRQ_QSPI`, IRQ #14) alongside `RTC_IRQ` so pressing `BOOTSEL` wakes `__wfi()` immediately.
3. **Zero-Clock `0 Hz` `DORMANT` (`dormant_until_bootsel_sram`):** Arms asynchronous `IO_QSPI_DORMANT_WAKE` on `QSPI_SS` level-low and writes `ROSC_DORMANT`, stopping every clock on the chip until `BOOTSEL` pulls `QSPI_SS` low.

---

## Deep-Sleep Silicon Architecture (`low_power.c`)

Standard RP2040 `sleep_ms()` idling draws `~15–25 mA`. To push average battery draw below `0.8 mA` without external hardware timers, `low_power.c` executes a bare-metal sleep sequence entirely out of **`SRAM0`** and captures a pre-`__wfi()` hardware register audit on every cycle:

1. **`CYW43439` Hard Off & Board Leakage Shutdown (`low_power_cyw43_hard_off`):**
   - Deinitializes the driver and drives `WL_REG_ON` (`GP23`), `GP24`, `WL_CS` (`GP25`), and `GP29` low with pulls disabled.
   - `GP23 = 0` cuts `CYW43439` draw to `~15 µA` and releases `WL_GPIO1`, letting Pico W's onboard **Richtek RT6154A** buck-boost SMPS automatically enter **PFM power-save mode** (`~40 µA` quiescent).
   - `GP25 = 0` eliminates `3.3 V` back-feeding into `gSPI_CS` *and* turns off Pico W's `Q1` FET, disconnecting the `300 kΩ` `VSYS` ADC divider.
2. **`228 KB` Memory Power-Down (`212 KB` Hard Power-Gated + `16 KB` XIP Cache Powered Down):**
   - Built with `PICO_USE_BLOCKED_RAM=1` (`pico_set_binary_type(... blocked_ram)`), packing all `~13 KB` of `.data`/`.bss`/heap into `SRAM0` (`0x21000000`) and dedicating the `4 KB` `SRAM5` (`SCRATCH_Y`) bank to Core 0's stack with a hardware Cortex-M0+ MPU stack guard (`PICO_USE_STACK_GUARDS=1`).
   - During sleep, `212 KB` (`SRAM1..4` `196 KB` + `BootROM` `16 KB`) are hard power-gated (`SYSCFG_MEMPOWERDOWN = 0x9e`) while the `16 KB` `XIP` cache SRAM is placed in state-retaining power-down (`XIP_CTRL_POWER_DOWN = 1`).
3. **Both PLLs Off (`PLL_SYS` & `PLL_USB`):**
   - `VCO`, `PD`, and `POSTDIV` powered down (`pwr = 0x2d`).
4. **Core Undervolting (`1.10 V → 0.90 V`) with `BOD` Coordination:**
   - Lowers the RP2040 Brown-Out Detector threshold from `0x9` (`0.860 V`) to `0x6` (`0.731 V`) before dropping `VREG` to `0.90 V`, waiting `~5 ms` (at `1 MHz` `clk_sys`) plus `VREG_ROK` for Pico W's `1.1 µF` `DVDD` capacitor to discharge cleanly to steady-state `0.90 V`.
5. **External `12 MHz` Crystal (`XOSC`) Off via `FC0`-Calibrated `ROSC → RTC`:**
   - Because `ROSC` frequency varies with voltage and temperature, `deep_sleep_wfi_sram()` uses RP2040's internal hardware frequency counter (`CLOCKS_FC0`) against `4,000 kHz` (`XOSC / 3`) *after* `DVDD` settles at `0.90 V` to measure the 8-stage `LOW`-drive `ROSC / 32` (`~1.36 MHz`).
   - Computes the `24.8` fractional `CLOCKS_CLK_RTC_DIV` (`16,384 Hz`) using pure shift arithmetic (`(fc_res * 125 + 128) >> 8` — zero BootROM division calls while ROM is off), switches `clk_rtc` and `clk_ref` onto `ROSC`, and powers down `XOSC` (`XOSC_CTRL_ENABLE = DISABLE`).
6. **Clock Gating, USB PHY Shutdown & GPIO Pad Isolation:**
   - Gates `46 / 47` peripheral clock domains (`SLEEP_EN0 = CLK_RTC_RTC` only, `SLEEP_EN1 = 0`).
   - Powers down the `3.3 V` USB differential transceiver (`TRANSCEIVER_PD = 1`, `PULLUP_EN = 0`).
   - Disables all `30` Bank0 GPIO Schmitt/input buffers (`PADS_BANK0_IE = 0`) and holds unused digital blocks (`ADC`, `SPI0/1`, `UART0/1`, `I2C0/1`, `PWM`) permanently in `RESETS`.
7. **RP2040 Deep Sleep *During* the 30-Second On-Air Broadcast:**
   - Once `CYW43439` starts transmitting 802.11 beacons, its internal ARM Cortex-M3 runs autonomously. On battery (`VBUS=0`), the RP2040 immediately enters the exact same `XOSC`-off `0.90 V` deep sleep for the entire 30-second broadcast window (clearing `GP24` `PDE=0` so `WL_HOST_WAKE` doesn't leak through a pull-down), shaving another `~6%` off total energy consumption.
   - When plugged into USB (`VBUS=1`), USB CDC stays online for the first `10 s` of the `30 s` broadcast window so serial logs and hands-free `picotool load -f` work effortlessly, then deep-sleeps the RP2040 for the remaining `20 s`.

### Power Budget (`OPERATIONAL` Mode: `30 s` On / `90 min` Mean Sleep)

| Phase | Duration | Typical Current @ `3.7 V VSYS` | Contribution to Average |
| :--- | :--- | :--- | :--- |
| **Off-Air Deep Sleep** (`CYW43` off, `XOSC` off, `PLLs` off, `0.90 V`, `212 KB` gated + `16 KB` XIP PD) | `~5,400 s` (`99.45%`) | `~0.56 mA` | `0.557 mA` |
| **On-Air Broadcast** (`CYW43` AP beaconing + RP2040 `XOSC`-off `0.90 V` deep sleep) | `30 s` (`0.55%`) | `~42 mA` | `0.232 mA` |
| **Total Operational Average** | **`90.5 min` cycle** | — | **`~0.79 mA`** |

*(In **`WIFI_OFF`** mode, stopping `ROSC` into `0 Hz` `DORMANT` drops standby draw to `~0.23–0.28 mA`.)*

---

## Battery Recommendations (`VSYS` Direct — Avoid 5V USB Power Banks)

Feed **`VSYS` (Pin 39, `1.8 V–5.5 V`)** directly rather than using a 5V USB power bank (consumer 5V banks auto-shutoff below `30–80 mA`, and "always-on" 5V banks burn `3–10 mA` in their own boost converters).

| Low-Profile Cell Option | Size ($L \times W \times T$) | Stack Thickness w/ Pico W | Capacity | Est. Operational Runtime |
| :--- | :--- | :---: | :---: | :---: |
| **`502050` / `602050` Protected 1S LiPo Pouch** | `50 × 20 × 5–6 mm` | `~9–10 mm` | `500–600 mAh` | **~26–31 days** |
| **`503450` Protected 1S LiPo** *(e.g. Adafruit 1200 mAh)* | `50 × 34 × 5.2 mm` | `~9.5 mm` | `1,000–1,200 mAh` | **~52–63 days** |
| **`405080` Flat Credit-Card 1S LiPo** *(e.g. Adafruit 2500 mAh)* | `80 × 50 × 4.5 mm` | `~8.5 mm` | `2,000–2,500 mAh` | **~105–130 days** |
| **`2× AAA` Flat Holder + Energizer Ultimate Lithium (`L92`)** | `53 × 25 × 12 mm` | `~16 mm` | `~1,250 mAh` | **~65 days** *(zero LiPo swell risk)* |

> **USB-Safe `VSYS` Wiring Tip:** Place a low-drop **Schottky diode** (such as `1N5817` or `MBR120`, or a `DMG2305UX` P-MOSFET ideal diode per Pico W Datasheet §4.5) inline between Battery `+` and `VSYS` (Pin 39) so plugging in a USB cable never back-feeds the battery. If using a **Pimoroni LiPo SHIM for Pico (`PIM557`)**, remove its surface-mount white power LED so it doesn't add `1–2 mA` of continuous LED drain.

---

## Building & Flashing

### Prerequisites
- [Raspberry Pi Pico SDK](https://github.com/raspberrypi/pico-sdk) (`2.0.0+`, tested with `2.2.0`)
- `arm-none-eabi-gcc` (`14.2`), `cmake` (`3.13+`), `ninja` (or `make`), and `picotool`

### Build

```bash
cmake -G Ninja -DPICO_BOARD=pico_w -S . -B build
cmake --build build -j4
```

This produces `build/picow_cheeky_wifi.uf2`.

### Flash

Hold `BOOTSEL` while plugging in the Pico W (or run while the board is awake on USB) and load with `picotool`:

```bash
picotool load -f -v -x build/picow_cheeky_wifi.uf2
```

*(Alternatively, copy `build/picow_cheeky_wifi.uf2` directly onto the `RPI-RP2` USB mass-storage volume.)*

### Inspecting the Live Silicon Audit Over USB Serial

Connect a serial monitor to `/dev/ttyACM0` (e.g. `minicom -D /dev/ttyACM0` or `tio /dev/ttyACM0`) and tap `BOOTSEL` into **`TEST_30_30`** (3 blinks). On each wake, the firmware prints the active SSID/BSSID/channel along with the hardware register snapshot captured inside `SRAM0` on the cycle's preceding sleep entry (`PLL_SYS`, `PLL_USB`, `XOSC`, `FC0`-calibrated `0.90 V` `ROSC` frequency, `VREG`/`BOD`, `SLEEP_EN0/1`, `USB_PHY`, `SYSCFG_MEMPOWERDOWN`, `XIP_CACHE`, `PADS_IE`, and `ON_AIR_LP`).

---

## License

Licensed under the [Apache License, Version 2.0](LICENSE.md).
