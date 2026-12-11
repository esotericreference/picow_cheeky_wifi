/**
 * picow_cheeky_wifi.c
 *
 * Ultra-low-power Raspberry Pi Pico W cheeky Wi-Fi AP broadcaster with live
 * runtime mode switching via the onboard BOOTSEL button (wired to QSPI_SS):
 *
 *   1. OPERATIONAL (Boot Default) : 30s broadcast / 75-105m fuzzed XOSC-off sleep (1 blink)
 *   2. ALWAYS_ON (Steady State)   : Continuous single random SSID/BSSID/channel  (2 blinks)
 *   3. TEST_30_30                 : 30s broadcast / 30s XOSC-off sleep           (3 blinks)
 *   4. WIFI_OFF                   : Radio hard-off + 0 Hz zero-clock DORMANT     (4 fast chirps)
 */

#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "pico/rand.h"
#include "hardware/clocks.h"

#include "low_power.h"

// ============================================================================
// Timing Constants
// ============================================================================
#define BROADCAST_DURATION_SEC      30u

#define TEST_SLEEP_SEC              30u
#define OPERATIONAL_SLEEP_MIN_SEC   (75u * 60u)
#define OPERATIONAL_SLEEP_MAX_SEC   (105u * 60u)

// Brief wait on wake when VBUS=1 so an attached USB serial monitor can catch
// the banner right after USB re-enumeration (skipped completely on battery!).
#define USB_RECONNECT_WAIT_MS       1200u

// When plugged into USB (VBUS=1) in timed modes, keep USB CDC alive for the
// first 10s of the 30s broadcast window so serial logs and hands-free
// `picotool load -f` work easily, then deep-sleep RP2040 for the remaining 20s
// while CYW43439 broadcasts autonomously. On battery (VBUS=0), RP2040
// deep-sleeps for the entire 30s broadcast window!
#define USB_SERVICE_WINDOW_SEC      10u

// ============================================================================
// Runtime Modes (cycled via onboard BOOTSEL button)
// Order: OPERATIONAL (default) -> ALWAYS_ON -> TEST_30_30 -> WIFI_OFF -> repeat
// ============================================================================
typedef enum {
    MODE_OPERATIONAL = 0,
    MODE_ALWAYS_ON   = 1,
    MODE_TEST_30_30  = 2,
    MODE_WIFI_OFF    = 3,
    MODE_COUNT       = 4
} app_mode_t;

static app_mode_t next_mode(app_mode_t m) {
    return (app_mode_t)(((uint32_t)m + 1u) % (uint32_t)MODE_COUNT);
}

static const char *mode_name(app_mode_t m) {
    switch (m) {
        case MODE_OPERATIONAL: return "OPERATIONAL (30s on / 75-105m fuzzed sleep)";
        case MODE_ALWAYS_ON:   return "ALWAYS_ON (continuous steady-state AP)";
        case MODE_TEST_30_30:  return "TEST_30_30 (30s on / 30s sleep)";
        case MODE_WIFI_OFF:    return "WIFI_OFF (radio off + 0 Hz zero-clock DORMANT)";
        default:               return "UNKNOWN";
    }
}

// ============================================================================
// Cheeky SSID Rotation (32 entries, IEEE 802.11 max SSID length is 32 bytes)
// ============================================================================
static const char *const kCheekySsids[] = {
    "Pretty Fly for a Wi-Fi",
    "FBI Surveillance Van #42",
    "Tell My Wi-Fi Love Her",
    "404 Network Unavailable",
    "Wu-Tang LAN",
    "The LAN Before Time",
    "Abraham Linksys",
    "Bill Wi the Science Fi",
    "Nacho Wi-Fi",
    "8Hz WAN IP",
    "It Hurts When IP",
    "Silence of the LANs",
    "Obi-WAN Kenobi",
    "Lord of the Pings",
    "New England Clam Router",
    "Drop It Like It's Hotspot",
    "The Promised LAN",
    "LAN Solo",
    "Martin Router King",
    "Winternet Is Coming",
    "Tyrell Corp Voight-Kampff",
    "Hide Yo Kids Hide Yo Wi-Fi",
    "No More Mister Wi-Fi",
    "I Believe Wi Can Fi",
    "Troy and Abed in the Modem",
    "Router? I Hardly Know Her",
    "Get Off My LAN",
    "Every Day I'm Buffering",
    "Area 51 Visitor Center",
    "Skynet Defense Grid",
    "The Ping in the North",
    "Thou Shalt Not Covet Wi-Fi",
};

#define NUM_SSIDS (sizeof(kCheekySsids) / sizeof(kCheekySsids[0]))

// All 11 legal US 2.4 GHz channels (2412 MHz - 2462 MHz in 5 MHz steps),
// shuffled without back-to-back repeats so consecutive wakes never share a channel.
static const uint8_t kChannels2G4[] = { 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11 };
#define NUM_CHANNELS (sizeof(kChannels2G4) / sizeof(kChannels2G4[0]))

// ============================================================================
// Beacon-only AP stubs for pico_cyw43_arch_none (!CYW43_LWIP) + BSSID hook
// ============================================================================
#if !defined(CYW43_LWIP) || !CYW43_LWIP
void cyw43_cb_tcpip_set_link_up(cyw43_t *self, int itf) {
    (void)self;
    (void)itf;
}

void cyw43_cb_tcpip_set_link_down(cyw43_t *self, int itf) {
    (void)self;
    (void)itf;
}

void cyw43_cb_process_ethernet(void *cb_data, int itf, size_t len, const uint8_t *buf) {
    (void)cb_data;
    (void)itf;
    (void)len;
    (void)buf;
}
#endif

// Per-wake locally administered unicast BSSID supplied to cyw43_ensure_up() via
// linker --wrap=cyw43_hal_get_mac (avoids pico_cyw43_driver's overlapping
// memcpy(cyw43_state.mac, cyw43_state.mac, 6) when CYW43_USE_OTP_MAC=0).
static uint8_t g_active_bssid[6];

void __wrap_cyw43_hal_get_mac(int idx, uint8_t buf[6]) {
    (void)idx;
    if (buf != g_active_bssid) {
        memcpy(buf, g_active_bssid, sizeof(g_active_bssid));
    }
}

static void generate_random_laa_bssid(uint8_t mac[6]) {
    uint32_t r0 = get_rand_32();
    uint32_t r1 = get_rand_32();
    mac[0] = (uint8_t)(((r0 >> 0) & 0xFCu) | 0x02u);
    mac[1] = (uint8_t)(r0 >> 8);
    mac[2] = (uint8_t)(r0 >> 16);
    mac[3] = (uint8_t)(r0 >> 24);
    mac[4] = (uint8_t)(r1 >> 0);
    mac[5] = (uint8_t)(r1 >> 8);
}

static void generate_random_wpa2_psk(char out_psk[21]) {
    static const char kCharset[] =
        "abcdefghijkmnopqrstuvwxyzABCDEFGHJKLMNPQRSTUVWXYZ23456789!@#$%&*";
    const uint32_t charset_len = (uint32_t)(sizeof(kCharset) - 1u);

    for (size_t i = 0; i < 20u; ++i) {
        out_psk[i] = kCharset[get_rand_32() % charset_len];
    }
    out_psk[20] = '\0';
}

static void shuffle_index_deck(uint8_t *deck, size_t count, uint8_t avoid_first) {
    for (size_t i = 0; i < count; ++i) {
        deck[i] = (uint8_t)i;
    }
    for (size_t i = count - 1u; i > 0u; --i) {
        size_t j = (size_t)(get_rand_32() % (uint32_t)(i + 1u));
        uint8_t tmp = deck[i];
        deck[i] = deck[j];
        deck[j] = tmp;
    }
    if (count > 1u && deck[0] == avoid_first) {
        uint8_t tmp = deck[0];
        deck[0] = deck[count - 1u];
        deck[count - 1u] = tmp;
    }
}

static uint32_t choose_sleep_seconds_for_mode(app_mode_t mode) {
    if (mode == MODE_TEST_30_30) {
        return TEST_SLEEP_SEC;
    }
    uint32_t span = OPERATIONAL_SLEEP_MAX_SEC - OPERATIONAL_SLEEP_MIN_SEC + 1u;
    return OPERATIONAL_SLEEP_MIN_SEC + (get_rand_32() % span);
}

static void led_pulse(uint count, uint32_t on_ms, uint32_t off_ms) {
    for (uint i = 0; i < count; ++i) {
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 1);
        sleep_ms(on_ms);
        cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, 0);
        if (i + 1u < count) {
            sleep_ms(off_ms);
        }
    }
}

// Uniform blink cadence for Modes 1..3; fast 4-chirp cadence for Mode 4 (OFF)
#define MODE_BLINK_ON_MS            150u
#define MODE_BLINK_OFF_MS           150u
#define OFF_CHIRP_ON_MS             45u
#define OFF_CHIRP_OFF_MS            55u

/**
 * Wait until BOOTSEL is released (so a finger on BOOTSEL isn't covering the
 * adjacent LED), pause briefly, and play the mode's LED blink signature:
 *   - Mode 1: OPERATIONAL : 1 blink       (150 ms on / 150 ms off)
 *   - Mode 2: ALWAYS_ON   : 2 blinks      (150 ms on / 150 ms off)
 *   - Mode 3: TEST_30_30  : 3 blinks      (150 ms on / 150 ms off)
 *   - Mode 4: WIFI_OFF    : 4 fast chirps (45 ms on / 55 ms off)
 */
static void led_announce_mode(app_mode_t mode) {
    low_power_wait_bootsel_released(45);
    sleep_ms(80);

    switch (mode) {
        case MODE_OPERATIONAL:
            led_pulse(1, MODE_BLINK_ON_MS, MODE_BLINK_OFF_MS);
            break;
        case MODE_ALWAYS_ON:
            led_pulse(2, MODE_BLINK_ON_MS, MODE_BLINK_OFF_MS);
            break;
        case MODE_TEST_30_30:
            led_pulse(3, MODE_BLINK_ON_MS, MODE_BLINK_OFF_MS);
            break;
        case MODE_WIFI_OFF:
            led_pulse(4, OFF_CHIRP_ON_MS, OFF_CHIRP_OFF_MS);
            break;
        default:
            break;
    }
}

static bool wait_briefly_for_usb_console_or_bootsel(uint32_t max_wait_ms) {
    absolute_time_t deadline = make_timeout_time_ms(max_wait_ms);
    while (!stdio_usb_connected() && !time_reached(deadline)) {
        if (low_power_sleep_ms_or_bootsel(20)) {
            return true;
        }
    }
    if (stdio_usb_connected()) {
        if (low_power_sleep_ms_or_bootsel(50)) {
            return true;
        }
    }
    return false;
}

int main(void) {
    stdio_init_all();
    low_power_init_rtc_on_xosc();

    uint8_t ssid_deck[NUM_SSIDS];
    size_t ssid_deck_pos = NUM_SSIDS;
    uint8_t last_ssid_idx = 0xFFu;

    uint8_t chan_deck[NUM_CHANNELS];
    size_t chan_deck_pos = NUM_CHANNELS;
    uint8_t last_chan_idx = 0xFFu;

    app_mode_t mode = MODE_OPERATIONAL; // Default on power-up
    bool announce_mode = true;
    uint32_t cycle = 0;

    while (true) {
        // ====================================================================
        // Mode 4: WIFI_OFF (Radio Hard-Off + RP2040 Zero-Clock 0 Hz DORMANT)
        // ====================================================================
        if (mode == MODE_WIFI_OFF) {
            generate_random_laa_bssid(g_active_bssid);
            if (cyw43_arch_init_with_country(CYW43_COUNTRY_USA) == 0) {
                bool on_usb_vbus = cyw43_arch_gpio_get(CYW43_WL_GPIO_VBUS_PIN);
                if (announce_mode) {
                    led_announce_mode(MODE_WIFI_OFF);
                    announce_mode = false;
                }
                if (on_usb_vbus) {
                    if (wait_briefly_for_usb_console_or_bootsel(USB_RECONNECT_WAIT_MS)) {
                        low_power_cyw43_hard_off();
                        mode = next_mode(mode);
                        announce_mode = true;
                        continue;
                    }
                    printf("\n=== [Mode: %s] ===\n", mode_name(mode));
                    printf("  Shutting down CYW43439 & freezing RP2040 in 0 Hz DORMANT until BOOTSEL is pressed...\n");
                }
            } else {
                low_power_wait_bootsel_released(45);
                announce_mode = false;
            }

            low_power_cyw43_hard_off();
            low_power_clear_on_air_audit();
            low_power_dormant_until_bootsel(true);

            // Woke exclusively from BOOTSEL button press -> wrap to MODE_OPERATIONAL!
            mode = next_mode(mode);
            announce_mode = true;
            continue;
        }

        // ====================================================================
        // Modes 1..3: OPERATIONAL, ALWAYS_ON, TEST_30_30
        // ====================================================================
        ++cycle;

        if (ssid_deck_pos >= NUM_SSIDS) {
            shuffle_index_deck(ssid_deck, NUM_SSIDS, last_ssid_idx);
            ssid_deck_pos = 0;
        }
        uint8_t ssid_idx = ssid_deck[ssid_deck_pos++];
        last_ssid_idx = ssid_idx;

        if (chan_deck_pos >= NUM_CHANNELS) {
            shuffle_index_deck(chan_deck, NUM_CHANNELS, last_chan_idx);
            chan_deck_pos = 0;
        }
        uint8_t chan_idx = chan_deck[chan_deck_pos++];
        last_chan_idx = chan_idx;

        const char *ssid = kCheekySsids[ssid_idx];
        uint8_t channel = kChannels2G4[chan_idx];
        uint32_t center_freq_mhz = 2412u + 5u * ((uint32_t)channel - 1u);

        char wpa2_psk[21];
        generate_random_wpa2_psk(wpa2_psk);

        // Assign a fresh locally administered BSSID before any CYW43 init /
        // bus bring-up queries __wrap_cyw43_hal_get_mac().
        generate_random_laa_bssid(g_active_bssid);

        if (cyw43_arch_init_with_country(CYW43_COUNTRY_USA) != 0) {
            low_power_cyw43_hard_off();
            if (wait_briefly_for_usb_console_or_bootsel(USB_RECONNECT_WAIT_MS)) {
                mode = next_mode(mode);
                announce_mode = true;
                continue;
            }
            printf("  [!] cyw43_arch_init failed; sleeping before retry...\n");
            if (low_power_deep_sleep_seconds(10)) {
                mode = next_mode(mode);
                announce_mode = true;
            }
            continue;
        }

        bool on_usb_vbus = cyw43_arch_gpio_get(CYW43_WL_GPIO_VBUS_PIN);

        cyw43_wifi_ap_set_channel(&cyw43_state, channel);
        cyw43_arch_enable_ap_mode(ssid, wpa2_psk, CYW43_AUTH_WPA2_AES_PSK);

        if (announce_mode) {
            led_announce_mode(mode);
            announce_mode = false;
        }

        if (on_usb_vbus) {
            if (wait_briefly_for_usb_console_or_bootsel(USB_RECONNECT_WAIT_MS)) {
                low_power_cyw43_hard_off();
                mode = next_mode(mode);
                announce_mode = true;
                continue;
            }

            printf("\n=== [Cycle #%lu | Mode: %s] ===\n",
                   (unsigned long)cycle, mode_name(mode));
            printf("  BOOTSEL ring: 1:OPERATIONAL (1 blink) -> 2:ALWAYS_ON (2 blinks) -> 3:TEST_30_30 (3 blinks) -> 4:WIFI_OFF (4 fast chirps)\n");
            printf("  clk_sys: %lu MHz | clk_rtc: %lu Hz (XOSC awake / FC0-calibrated ROSC sleep)\n",
                   (unsigned long)(clock_get_hz(clk_sys) / MHZ),
                   (unsigned long)clock_get_hz(clk_rtc));
            low_power_print_last_audit();
            printf("  Broadcasting SSID : \"%s\" (BSSID %02X:%02X:%02X:%02X:%02X:%02X, ch %u / %lu MHz, WPA2-AES, power: VBUS)\n",
                   ssid,
                   g_active_bssid[0], g_active_bssid[1], g_active_bssid[2],
                   g_active_bssid[3], g_active_bssid[4], g_active_bssid[5],
                   (unsigned)channel,
                   (unsigned long)center_freq_mhz);
        }

        // Reset audit flags after reporting so future wakes only display sleep
        // or dormant snapshots that actually occurred during this cycle.
        low_power_clear_audit();

        // --------------------------------------------------------------------
        // Sub-case A: MODE_ALWAYS_ON (hold single AP continuously until BOOTSEL)
        // --------------------------------------------------------------------
        if (mode == MODE_ALWAYS_ON) {
            if (on_usb_vbus) {
                printf("  On-air window     : CONTINUOUS (USB CDC online; press BOOTSEL for TEST_30_30)\n");
                while (!low_power_sleep_ms_or_bootsel(250)) {
                }
            } else {
                // On battery: freeze RP2040 in 0 Hz DORMANT while CYW43439
                // broadcasts continuously until BOOTSEL wakes RP2040!
                low_power_dormant_until_bootsel(true);
            }

            low_power_cyw43_hard_off();
            mode = next_mode(mode);
            announce_mode = true;
            continue;
        }

        // --------------------------------------------------------------------
        // Sub-case B: MODE_OPERATIONAL or MODE_TEST_30_30
        // --------------------------------------------------------------------
        bool button_switched = false;
        if (on_usb_vbus) {
            // RTC deep-sleep chunks require >= 2 s; if < 2 s would remain after
            // USB_SERVICE_WINDOW_SEC, keep USB CDC awake for the full window.
            uint32_t usb_awake_sec =
                (BROADCAST_DURATION_SEC >= USB_SERVICE_WINDOW_SEC + 2u)
                    ? USB_SERVICE_WINDOW_SEC
                    : BROADCAST_DURATION_SEC;
            uint32_t rp2040_on_air_sleep_sec = BROADCAST_DURATION_SEC - usb_awake_sec;

            printf("  On-air window     : %u s total (%lu s USB service window + %lu s RP2040 XOSC-off 0.90V deep sleep)\n",
                   (unsigned)BROADCAST_DURATION_SEC,
                   (unsigned long)usb_awake_sec,
                   (unsigned long)rp2040_on_air_sleep_sec);

            if (low_power_sleep_ms_or_bootsel(usb_awake_sec * 1000u)) {
                button_switched = true;
            } else if (rp2040_on_air_sleep_sec >= 2u) {
                printf("    ... RP2040 entering XOSC-off 0.90V deep sleep for %lu s while \"%s\" stays on-air (BOOTSEL wake armed)!\n",
                       (unsigned long)rp2040_on_air_sleep_sec, ssid);
                if (low_power_deep_sleep_ex(rp2040_on_air_sleep_sec, false)) {
                    button_switched = true;
                }
            }
        } else {
            if (low_power_deep_sleep_ex(BROADCAST_DURATION_SEC, false)) {
                button_switched = true;
            }
        }

        low_power_cyw43_hard_off();

        if (button_switched) {
            mode = next_mode(mode);
            announce_mode = true;
            continue;
        }

        uint32_t sleep_sec = choose_sleep_seconds_for_mode(mode);
        if (low_power_deep_sleep_ex(sleep_sec, true)) {
            mode = next_mode(mode);
            announce_mode = true;
            continue;
        }
    }

    return 0;
}
