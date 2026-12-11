#ifndef PICOW_CHEEKY_WIFI_LOW_POWER_H
#define PICOW_CHEEKY_WIFI_LOW_POWER_H

#include <stdbool.h>
#include <stdint.h>

/**
 * Hardware register snapshot captured inside the SRAM deep-sleep kernel at the
 * exact instant right before executing Cortex-M0+ SLEEPDEEP __wfi().
 */
typedef struct {
    bool     valid;
    bool     was_dormant;
    uint32_t pll_sys_cs;
    uint32_t pll_sys_pwr;
    uint32_t pll_usb_cs;
    uint32_t pll_usb_pwr;
    uint32_t xosc_status;
    uint32_t rosc_status;
    uint32_t rosc_div;
    uint32_t rosc_sleep_hz;
    uint32_t rtc_clk_div;
    uint32_t vreg_ctrl;
    uint32_t bod_ctrl;
    uint32_t sleep_en0;
    uint32_t sleep_en1;
    uint32_t clk_ref_div;
    uint32_t clk_sys_div;
    uint32_t usb_sie_ctrl;
    uint32_t mempowerdown;
    uint32_t xip_ctrl;
    uint32_t resets_reset;
    uint32_t pads_ie_mask;
    uint32_t sio_gpio_out;
    uint32_t sio_gpio_oe;
    uintptr_t heap_break;
} low_power_audit_t;

/**
 * Initialize RP2040 RTC clock divider (16,384 Hz) and hold unused digital
 * peripheral blocks (ADC, SPI0/1, UART0/1, I2C0/1, PWM) in hardware reset.
 */
void low_power_init_rtc_on_xosc(void);

/**
 * Cleanly tear down AP mode (if active), deinitialize the CYW43 driver (if
 * initialized, driving WL_REG_ON / GP23 low, cutting CYW43439 power to ~15 uA
 * and letting Pico W's RT6154A SMPS drop into PFM mode), and pull all gSPI
 * lines (GP24, GP25 WL_CS, GP29) low. Safe and idempotent even if
 * cyw43_arch_init_with_country() failed.
 */
void low_power_cyw43_hard_off(void);

/**
 * Safely sample the onboard BOOTSEL button (wired to QSPI_SS_N) from SRAM with
 * interrupts briefly masked (~4.2 us @ 125 MHz). Returns true if currently pressed.
 */
bool low_power_bootsel_pressed(void);

/**
 * Wait until the BOOTSEL button has been continuously released for `stable_ms`
 * milliseconds so button release bounce cannot trigger multiple mode transitions.
 */
void low_power_wait_bootsel_released(uint32_t stable_ms);

/**
 * Idle in light WFI for up to `duration_ms` while polling BOOTSEL every 25 ms.
 * Returns true immediately (after a 15 ms debounce check) if BOOTSEL is pressed,
 * or false if the full `duration_ms` elapsed undisturbed.
 */
bool low_power_sleep_ms_or_bootsel(uint32_t duration_ms);

/**
 * Enter RP2040 RTC-timed deep sleep (`XOSC` off, `PLLs` off, `0.90V` core,
 * `212 KB` hard power-gated + `16 KB` XIP cache powered down = `228 KB` total)
 * for up to `total_seconds`, while also arming QSPI_SS (`BOOTSEL`) via
 * IO_IRQ_QSPI for instant wake on button press.
 *
 * Returns true if woken early by a BOOTSEL button press, or false if the full
 * RTC sleep duration completed normally.
 */
bool low_power_deep_sleep_ex(uint32_t total_seconds, bool reconnect_usb_on_wake);

/**
 * Convenience wrapper: deep-sleep for up to `total_seconds` and restore USB PHY.
 */
bool low_power_deep_sleep_seconds(uint32_t total_seconds);

/**
 * Enter true zero-clock RP2040 DORMANT mode (`PLLs` off, `XOSC` off, AND `ROSC`
 * paused at 0 Hz, `0.90V` core, `212 KB` hard power-gated + `16 KB` XIP cache
 * powered down = `228 KB` total) until the onboard BOOTSEL button (`QSPI_SS`
 * level-low dormant wake) is pressed!
 */
void low_power_dormant_until_bootsel(bool reconnect_usb_on_wake);

/**
 * Clear captured pre-sleep register snapshots so subsequent cycles only report
 * sleep / dormant states that actually occurred since the previous cycle.
 */
void low_power_clear_audit(void);

/**
 * Clear only the on-air deep-sleep / dormant register snapshot (e.g. before
 * entering an off-air WIFI_OFF dormant period).
 */
void low_power_clear_on_air_audit(void);

/**
 * Print a human-readable verification report of the hardware registers captured
 * immediately prior to the most recent deep-sleep / dormant entry.
 */
void low_power_print_last_audit(void);

#endif // PICOW_CHEEKY_WIFI_LOW_POWER_H
