#include "low_power.h"

#include <stdio.h>

#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "hardware/pll.h"
#include "hardware/resets.h"
#include "hardware/rtc.h"
#include "hardware/sync.h"
#include "hardware/ticks.h"
#include "hardware/vreg.h"
#include "hardware/xosc.h"

#include "hardware/regs/m0plus.h"
#include "hardware/structs/clocks.h"
#include "hardware/structs/io_qspi.h"
#include "hardware/structs/pads_bank0.h"
#include "hardware/structs/pll.h"
#include "hardware/structs/resets.h"
#include "hardware/structs/rosc.h"
#include "hardware/structs/rtc.h"
#include "hardware/structs/scb.h"
#include "hardware/structs/sio.h"
#include "hardware/structs/syscfg.h"
#include "hardware/structs/usb.h"
#include "hardware/structs/vreg_and_chip_reset.h"
#include "hardware/structs/xip_ctrl.h"
#include "hardware/structs/xosc.h"

#if defined(LIB_PICO_STDIO_USB) && LIB_PICO_STDIO_USB
#include "tusb.h"
#include "device/dcd.h"
#endif

// Target RTC counter clock = 16,384 Hz (2^14 Hz -> clkdiv_m1 = 16383).
// Choosing a power-of-two target lets the SRAM sleep kernel compute the 24.8
// fractional CLOCKS_CLK_RTC_DIV directly from FC0's fixed-point result using
// pure bit-shifts ((fc_res * 125 + 128) >> 8) with zero BootROM division calls!
#define RTC_TARGET_HZ 16384u

// Sleep in chunks of up to 12 hours so arbitrary multi-hour or multi-day
// durations work without any calendar month/year rollover math.
#define MAX_RTC_SLEEP_CHUNK_SEC (12u * 3600u)

// Unused RP2040 peripheral blocks kept permanently in hardware reset
#define UNUSED_PERIPHERALS_RESET_MASK ( \
    RESETS_RESET_ADC_BITS   |           \
    RESETS_RESET_SPI0_BITS  |           \
    RESETS_RESET_SPI1_BITS  |           \
    RESETS_RESET_UART0_BITS |           \
    RESETS_RESET_UART1_BITS |           \
    RESETS_RESET_I2C0_BITS  |           \
    RESETS_RESET_I2C1_BITS  |           \
    RESETS_RESET_PWM_BITS               \
)

// Non-striped SRAM0 occupies 0x21000000 .. 0x21010000 (64 KB)
#define NON_STRIPED_SRAM0_BASE  0x21000000u
#define NON_STRIPED_SRAM0_LIMIT 0x21010000u

// Full 212 KB power-down mask when running blocked_ram (SRAM0 data + SRAM5 stack)
#define FULL_BLOCKED_MEM_PD_MASK (    \
    SYSCFG_MEMPOWERDOWN_ROM_BITS   |  \
    SYSCFG_MEMPOWERDOWN_SRAM4_BITS |  \
    SYSCFG_MEMPOWERDOWN_SRAM3_BITS |  \
    SYSCFG_MEMPOWERDOWN_SRAM2_BITS |  \
    SYSCFG_MEMPOWERDOWN_SRAM1_BITS    \
)

// Lower BOD from 0x9 (0.860V default) to 0x6 (0.731V) while VREG sleeps at 0.90V
#define SLEEP_BOD_VSEL 0x6u

// QSPI_SS (wired to the onboard BOOTSEL button via 1 kOhm) is index 1 in
// io_qspi_hw->io[] and bit 1 in sio_hw->gpio_hi_in (0:SCLK, 1:SSn, 2..5:SD0..3).
#define QSPI_SS_IO_IDX     1u
#define QSPI_SS_SIO_HI_BIT (1u << 1)

extern void *_sbrk(int incr);

static low_power_audit_t g_last_audit;
static low_power_audit_t g_last_on_air_audit;

static bool g_usb_suspended_for_sleep = false;
static bool g_saved_usb_irq_en        = false;
static bool g_saved_usb_pullup_en     = false;

void low_power_init_rtc_on_xosc(void) {
    reset_block_mask(UNUSED_PERIPHERALS_RESET_MASK);

    clock_configure(
        clk_rtc,
        0,
        CLOCKS_CLK_RTC_CTRL_AUXSRC_VALUE_XOSC_CLKSRC,
        XOSC_HZ,
        RTC_TARGET_HZ
    );
    rtc_init();
}

void low_power_cyw43_hard_off(void) {
    if (cyw43_arch_async_context() != NULL) {
        if (cyw43_is_initialized(&cyw43_state) &&
            (cyw43_state.itf_state & (1 << CYW43_ITF_AP)) != 0) {
            cyw43_arch_disable_ap_mode();
        }
        cyw43_arch_deinit();
    }

    // Drive WL_REG_ON (GP23) and gSPI pins (GP24 DATA/IRQ, GP25 CS, GP29 CLK)
    // low with pulls disabled:
    //  - GP23=0 shuts down CYW43439 internal regulators (~15 uA) and releases
    //    WL_GPIO1 so Pico W's RT6154A SMPS enters PFM power-save mode.
    //  - GP25=0 prevents 3.3V back-feeding into CYW43439 gSPI_CS AND turns off
    //    Pico W's Q1 FET, disconnecting the 300 kOhm VSYS ADC voltage divider.
    const uint wl_pins[] = {
        CYW43_DEFAULT_PIN_WL_REG_ON,
        CYW43_DEFAULT_PIN_WL_DATA_OUT,
        CYW43_DEFAULT_PIN_WL_CS,
        CYW43_DEFAULT_PIN_WL_CLOCK,
    };

    for (size_t i = 0; i < sizeof(wl_pins) / sizeof(wl_pins[0]); ++i) {
        gpio_init(wl_pins[i]);
        gpio_disable_pulls(wl_pins[i]);
        gpio_set_dir(wl_pins[i], GPIO_OUT);
        gpio_put(wl_pins[i], 0);
    }
}

/**
 * SRAM-resident BOOTSEL button sampler (~4.2 us @ 125 MHz with interrupts masked).
 */
static bool __no_inline_not_in_flash_func(sample_bootsel_sram)(void) {
    uint32_t irq_state = save_and_disable_interrupts();

    uint32_t saved_ss_ctrl = io_qspi_hw->io[QSPI_SS_IO_IDX].ctrl;
    io_qspi_hw->io[QSPI_SS_IO_IDX].ctrl =
        (saved_ss_ctrl & ~IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_BITS) |
        (IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_VALUE_DISABLE << IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_LSB);

    for (volatile uint32_t d = 0; d < 40u; ++d) {
    }

    bool pressed = (sio_hw->gpio_hi_in & QSPI_SS_SIO_HI_BIT) == 0u;

    io_qspi_hw->io[QSPI_SS_IO_IDX].ctrl = saved_ss_ctrl;
    for (volatile uint32_t d = 0; d < 10u; ++d) {
    }
    __dsb();
    __isb();

    restore_interrupts(irq_state);
    return pressed;
}

bool low_power_bootsel_pressed(void) {
    return sample_bootsel_sram();
}

void low_power_wait_bootsel_released(uint32_t stable_ms) {
    uint32_t quiet_ms = 0u;
    while (quiet_ms < stable_ms) {
        sleep_ms(5);
        if (low_power_bootsel_pressed()) {
            quiet_ms = 0u;
        } else {
            quiet_ms += 5u;
        }
    }
}

bool low_power_sleep_ms_or_bootsel(uint32_t duration_ms) {
    uint32_t remaining = duration_ms;
    while (remaining > 0u) {
        if (low_power_bootsel_pressed()) {
            sleep_ms(15);
            if (low_power_bootsel_pressed()) {
                return true;
            }
        }
        uint32_t step = (remaining > 25u) ? 25u : remaining;
        sleep_ms(step);
        remaining -= step;
    }
    if (low_power_bootsel_pressed()) {
        sleep_ms(15);
        if (low_power_bootsel_pressed()) {
            return true;
        }
    }
    return false;
}

/**
 * SRAM-resident RTC-timed deep-sleep kernel (`XOSC` off, `PLLs` off, `0.90V`
 * core, `212 KB` hard power-gated + `16 KB` XIP cache powered down = `228 KB`
 * total) that ALSO arms `QSPI_SS` (`BOOTSEL`) via combinational `IO_QSPI`
 * `LEVEL_LOW` -> `IO_IRQ_QSPI` so pressing `BOOTSEL` wakes the RP2040
 * instantaneously from the middle of a 90-minute sleep!
 *
 * Caller must enter with interrupts masked (`PRIMASK=1`) and keep them masked
 * until full-speed clocks, RTC alarm state, GPIO pads, and NVIC masks are restored.
 */
static bool __no_inline_not_in_flash_func(deep_sleep_wfi_sram)(
    uint32_t mem_pd_mask,
    uintptr_t heap_break,
    low_power_audit_t *audit
) {
    // 1. Power down the 16 KB XIP flash cache SRAM (retains state)
    uint32_t saved_xip_ctrl = xip_ctrl_hw->ctrl;
    xip_ctrl_hw->ctrl = saved_xip_ctrl | XIP_CTRL_POWER_DOWN_BITS;

    // 2. Hard power-gate unused memories (ROM + SRAM4 + SRAM1..3 when in SRAM0)
    syscfg_hw->mempowerdown = mem_pd_mask;

    // 3. Lower Brown-Out Detector threshold from 0.860V (0x9) to 0.731V (0x6)
    uint32_t saved_bod = vreg_and_chip_reset_hw->bod;
    vreg_and_chip_reset_hw->bod =
        (saved_bod & ~VREG_AND_CHIP_RESET_BOD_VSEL_BITS) |
        (SLEEP_BOD_VSEL << VREG_AND_CHIP_RESET_BOD_VSEL_LSB);
    for (volatile uint32_t d = 0; d < 16u; ++d) {
    }

    // 4. Drop core voltage from 1.10V down to 0.90V and wait ~5 ms at 1 MHz so
    //    Pico W's 1.1 uF DVDD capacitor discharges to steady-state 0.90V first.
    uint32_t saved_vreg = vreg_and_chip_reset_hw->vreg;
    vreg_and_chip_reset_hw->vreg =
        (saved_vreg & ~VREG_AND_CHIP_RESET_VREG_VSEL_BITS) |
        ((uint32_t)VREG_VOLTAGE_0_90 << VREG_AND_CHIP_RESET_VREG_VSEL_LSB);
    for (volatile uint32_t d = 0; d < 500u; ++d) {
    }
    while (!(vreg_and_chip_reset_hw->vreg & VREG_AND_CHIP_RESET_VREG_ROK_BITS)) {
    }

    // 5. Measure ROSC/32 at true 0.90V against clk_ref = 4,000 kHz (XOSC / 3)
    fc_hw_t *fc = &clocks_hw->fc0;
    while (fc->status & CLOCKS_FC0_STATUS_RUNNING_BITS) {
    }
    fc->ref_khz  = 4000u;
    fc->interval = 10u;
    fc->min_khz  = 0u;
    fc->max_khz  = 0x1ffffffu;
    fc->src      = CLOCKS_FC0_SRC_VALUE_ROSC_CLKSRC_PH;
    while (!(fc->status & CLOCKS_FC0_STATUS_DONE_BITS)) {
    }
    uint32_t fc_res = fc->result;
    fc->src = CLOCKS_FC0_SRC_VALUE_NULL;

    uint32_t rosc_sleep_hz = (fc_res * 125u) >> 2;
    uint32_t rtc_div_24_8  = (fc_res * 125u + 128u) >> 8;
    if (rtc_div_24_8 < (2u << CLOCKS_CLK_RTC_DIV_INT_LSB)) {
        rtc_div_24_8 = (2u << CLOCKS_CLK_RTC_DIV_INT_LSB);
    }

    // 6. Switch clk_rtc from XOSC onto calibrated 0.90V ROSC/32 -> 16,384 Hz
    clocks_hw->clk[clk_rtc].ctrl &= ~CLOCKS_CLK_RTC_CTRL_ENABLE_BITS;
    for (volatile uint32_t d = 0; d < 80u; ++d) {
    }
    clocks_hw->clk[clk_rtc].div = rtc_div_24_8;
    clocks_hw->clk[clk_rtc].ctrl =
        (clocks_hw->clk[clk_rtc].ctrl & ~CLOCKS_CLK_RTC_CTRL_AUXSRC_BITS) |
        (CLOCKS_CLK_RTC_CTRL_AUXSRC_VALUE_ROSC_CLKSRC_PH << CLOCKS_CLK_RTC_CTRL_AUXSRC_LSB);
    clocks_hw->clk[clk_rtc].ctrl |= CLOCKS_CLK_RTC_CTRL_ENABLE_BITS;

    // 7. Hand clk_ref glitchlessly from XOSC to ROSC_CLKSRC_PH, then stop XOSC!
    clocks_hw->clk[clk_ref].ctrl =
        (clocks_hw->clk[clk_ref].ctrl & ~CLOCKS_CLK_REF_CTRL_SRC_BITS) |
        (CLOCKS_CLK_REF_CTRL_SRC_VALUE_ROSC_CLKSRC_PH << CLOCKS_CLK_REF_CTRL_SRC_LSB);
    while (!(clocks_hw->clk[clk_ref].selected &
             (1u << CLOCKS_CLK_REF_CTRL_SRC_VALUE_ROSC_CLKSRC_PH))) {
    }

    xosc_hw->ctrl = (xosc_hw->ctrl & ~XOSC_CTRL_ENABLE_BITS) |
                    (XOSC_CTRL_ENABLE_VALUE_DISABLE << XOSC_CTRL_ENABLE_LSB);
    while (xosc_hw->status & XOSC_STATUS_STABLE_BITS) {
    }

    // 8. Float QSPI_SS onto its external 10 kOhm pull-up (flash stays deselected
    //    at 3.3V) and arm combinational LEVEL_LOW interrupt for BOOTSEL wake!
    uint32_t saved_ss_ctrl = io_qspi_hw->io[QSPI_SS_IO_IDX].ctrl;
    io_qspi_hw->io[QSPI_SS_IO_IDX].ctrl =
        (saved_ss_ctrl & ~IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_BITS) |
        (IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_VALUE_DISABLE << IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_LSB);
    for (volatile uint32_t d = 0; d < 32u; ++d) {
    }
    io_qspi_hw->proc0_irq_ctrl.inte |= IO_QSPI_PROC0_INTE_GPIO_QSPI_SS_LEVEL_LOW_BITS;

    // 9. Gate every peripheral clock during WFI except the 16.384 kHz RTC counter
    uint32_t saved_sleep_en0 = clocks_hw->sleep_en0;
    uint32_t saved_sleep_en1 = clocks_hw->sleep_en1;
    clocks_hw->sleep_en0 = CLOCKS_SLEEP_EN0_CLK_RTC_RTC_BITS;
    clocks_hw->sleep_en1 = 0u;
    scb_hw->scr |= M0PLUS_SCR_SLEEPDEEP_BITS;

    // 10. Snapshot live silicon registers right before entering __wfi()
    uint32_t ie_mask = 0u;
    for (uint pin = 0; pin < 30u; ++pin) {
        if (pads_bank0_hw->io[pin] & PADS_BANK0_GPIO0_IE_BITS) {
            ie_mask |= (1u << pin);
        }
    }
    audit->valid         = true;
    audit->was_dormant   = false;
    audit->pll_sys_cs    = pll_sys_hw->cs;
    audit->pll_sys_pwr   = pll_sys_hw->pwr;
    audit->pll_usb_cs    = pll_usb_hw->cs;
    audit->pll_usb_pwr   = pll_usb_hw->pwr;
    audit->xosc_status   = xosc_hw->status;
    audit->rosc_status   = rosc_hw->status;
    audit->rosc_div      = rosc_hw->div;
    audit->rosc_sleep_hz = rosc_sleep_hz;
    audit->rtc_clk_div   = clocks_hw->clk[clk_rtc].div;
    audit->vreg_ctrl     = vreg_and_chip_reset_hw->vreg;
    audit->bod_ctrl      = vreg_and_chip_reset_hw->bod;
    audit->sleep_en0     = clocks_hw->sleep_en0;
    audit->sleep_en1     = clocks_hw->sleep_en1;
    audit->clk_ref_div   = clocks_hw->clk[clk_ref].div;
    audit->clk_sys_div   = clocks_hw->clk[clk_sys].div;
    audit->usb_sie_ctrl  = usb_hw->sie_ctrl;
    audit->mempowerdown  = syscfg_hw->mempowerdown;
    audit->xip_ctrl      = xip_ctrl_hw->ctrl;
    audit->resets_reset  = resets_hw->reset;
    audit->pads_ie_mask  = ie_mask;
    audit->sio_gpio_out  = sio_hw->gpio_out;
    audit->sio_gpio_oe   = sio_hw->gpio_oe;
    audit->heap_break    = heap_break;

    // 11. Sleep in SLEEPDEEP until either RTC_IRQ or BOOTSEL (QSPI_SS LOW) fires
    io_rw_32 *const nvic_icpr = (io_rw_32 *)(PPB_BASE + M0PLUS_NVIC_ICPR_OFFSET);
    bool woke_by_button = false;
    while (!(rtc_hw->ints & RTC_INTS_RTC_BITS)) {
        if (io_qspi_hw->proc0_irq_ctrl.ints & IO_QSPI_PROC0_INTS_GPIO_QSPI_SS_LEVEL_LOW_BITS) {
            woke_by_button = true;
            break;
        }
        // Clear any latched IO_IRQ_QSPI pending bit from a brief spike/bounce
        // that returned high before sampling `ints`, so __wfi() genuinely sleeps.
        *nvic_icpr = (1u << IO_IRQ_QSPI);
        __dsb();
        __isb();
        __wfi();
    }

    // 12. Disarm QSPI_SS IRQ, re-enable normal QSPI_SS output driver, and clear
    //     any pending IO_IRQ_QSPI bit in NVIC.
    io_qspi_hw->proc0_irq_ctrl.inte &= ~IO_QSPI_PROC0_INTE_GPIO_QSPI_SS_LEVEL_LOW_BITS;
    io_qspi_hw->io[QSPI_SS_IO_IDX].ctrl = saved_ss_ctrl;
    *nvic_icpr = (1u << IO_IRQ_QSPI);

    // 13. Disengage SLEEPDEEP, pause clk_rtc before raising VREG / ROSC speed,
    //     restore sleep clock masks, and un-divide clk_sys/clk_ref.
    scb_hw->scr &= ~M0PLUS_SCR_SLEEPDEEP_BITS;
    clocks_hw->clk[clk_rtc].ctrl &= ~CLOCKS_CLK_RTC_CTRL_ENABLE_BITS;
    clocks_hw->sleep_en0 = saved_sleep_en0;
    clocks_hw->sleep_en1 = saved_sleep_en1;
    clocks_hw->clk[clk_sys].div = 1u << CLOCKS_CLK_SYS_DIV_INT_LSB;
    clocks_hw->clk[clk_ref].div = 1u << CLOCKS_CLK_REF_DIV_INT_LSB;

    // 14. Restore VREG to 1.10V, wait ~3-6.5 ms + VREG_ROK, then restore BOD
    vreg_and_chip_reset_hw->vreg = saved_vreg;
    for (volatile uint32_t d = 0; d < 900u; ++d) {
    }
    while (!(vreg_and_chip_reset_hw->vreg & VREG_AND_CHIP_RESET_VREG_ROK_BITS)) {
    }
    vreg_and_chip_reset_hw->bod = saved_bod;

    // 15. Restart external 12 MHz XOSC crystal and hand clk_ref back to XOSC
    xosc_hw->ctrl = (xosc_hw->ctrl & ~XOSC_CTRL_ENABLE_BITS) |
                    (XOSC_CTRL_ENABLE_VALUE_ENABLE << XOSC_CTRL_ENABLE_LSB);
    while (!(xosc_hw->status & XOSC_STATUS_STABLE_BITS)) {
    }
    clocks_hw->clk[clk_ref].ctrl =
        (clocks_hw->clk[clk_ref].ctrl & ~CLOCKS_CLK_REF_CTRL_SRC_BITS) |
        (CLOCKS_CLK_REF_CTRL_SRC_VALUE_XOSC_CLKSRC << CLOCKS_CLK_REF_CTRL_SRC_LSB);
    while (!(clocks_hw->clk[clk_ref].selected &
             (1u << CLOCKS_CLK_REF_CTRL_SRC_VALUE_XOSC_CLKSRC))) {
    }
    rosc_hw->div = ROSC_DIV_VALUE_PASS + 16u;

    // 16. Power back up SRAM1..4 + ROM and 16 KB XIP cache before returning to flash
    syscfg_hw->mempowerdown = 0u;
    xip_ctrl_hw->ctrl = saved_xip_ctrl & ~(XIP_CTRL_POWER_DOWN_BITS | XIP_CTRL_EN_BITS);
    for (volatile uint32_t d = 0; d < 16u; ++d) {
    }
    xip_ctrl_hw->ctrl = saved_xip_ctrl & ~XIP_CTRL_POWER_DOWN_BITS;
    __dsb();
    __isb();

    return woke_by_button;
}

/**
 * SRAM-resident true zero-clock DORMANT kernel (`PLLs` off, `XOSC` off, AND
 * `ROSC` paused at 0 Hz, `0.90V` core, `212 KB` hard power-gated + `16 KB` XIP
 * cache powered down = `228 KB` total). Wakes exclusively when `BOOTSEL` pulls
 * `QSPI_SS` low (`IO_QSPI_DORMANT_WAKE`).
 *
 * Caller must enter with interrupts masked (`PRIMASK=1`) and keep them masked
 * until full-speed clocks, GPIO pads, and NVIC masks are restored.
 */
static void __no_inline_not_in_flash_func(dormant_until_bootsel_sram)(
    uint32_t mem_pd_mask,
    uintptr_t heap_break,
    low_power_audit_t *audit
) {
    uint32_t saved_xip_ctrl = xip_ctrl_hw->ctrl;
    xip_ctrl_hw->ctrl = saved_xip_ctrl | XIP_CTRL_POWER_DOWN_BITS;
    syscfg_hw->mempowerdown = mem_pd_mask;

    uint32_t saved_bod = vreg_and_chip_reset_hw->bod;
    vreg_and_chip_reset_hw->bod =
        (saved_bod & ~VREG_AND_CHIP_RESET_BOD_VSEL_BITS) |
        (SLEEP_BOD_VSEL << VREG_AND_CHIP_RESET_BOD_VSEL_LSB);
    for (volatile uint32_t d = 0; d < 16u; ++d) {
    }

    uint32_t saved_vreg = vreg_and_chip_reset_hw->vreg;
    vreg_and_chip_reset_hw->vreg =
        (saved_vreg & ~VREG_AND_CHIP_RESET_VREG_VSEL_BITS) |
        ((uint32_t)VREG_VOLTAGE_0_90 << VREG_AND_CHIP_RESET_VREG_VSEL_LSB);
    for (volatile uint32_t d = 0; d < 500u; ++d) {
    }
    while (!(vreg_and_chip_reset_hw->vreg & VREG_AND_CHIP_RESET_VREG_ROK_BITS)) {
    }

    // Stop clk_rtc, hand clk_ref from XOSC to ROSC, and power down 12 MHz XOSC
    clocks_hw->clk[clk_rtc].ctrl &= ~CLOCKS_CLK_RTC_CTRL_ENABLE_BITS;
    clocks_hw->clk[clk_ref].ctrl =
        (clocks_hw->clk[clk_ref].ctrl & ~CLOCKS_CLK_REF_CTRL_SRC_BITS) |
        (CLOCKS_CLK_REF_CTRL_SRC_VALUE_ROSC_CLKSRC_PH << CLOCKS_CLK_REF_CTRL_SRC_LSB);
    while (!(clocks_hw->clk[clk_ref].selected &
             (1u << CLOCKS_CLK_REF_CTRL_SRC_VALUE_ROSC_CLKSRC_PH))) {
    }
    xosc_hw->ctrl = (xosc_hw->ctrl & ~XOSC_CTRL_ENABLE_BITS) |
                    (XOSC_CTRL_ENABLE_VALUE_DISABLE << XOSC_CTRL_ENABLE_LSB);
    while (xosc_hw->status & XOSC_STATUS_STABLE_BITS) {
    }

    // Float QSPI_SS onto its 10 kOhm pull-up so BOOTSEL can pull it low
    uint32_t saved_ss_ctrl = io_qspi_hw->io[QSPI_SS_IO_IDX].ctrl;
    io_qspi_hw->io[QSPI_SS_IO_IDX].ctrl =
        (saved_ss_ctrl & ~IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_BITS) |
        (IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_VALUE_DISABLE << IO_QSPI_GPIO_QSPI_SS_CTRL_OEOVER_LSB);
    for (volatile uint32_t d = 0; d < 32u; ++d) {
    }

    uint32_t ie_mask = 0u;
    for (uint pin = 0; pin < 30u; ++pin) {
        if (pads_bank0_hw->io[pin] & PADS_BANK0_GPIO0_IE_BITS) {
            ie_mask |= (1u << pin);
        }
    }
    audit->valid         = true;
    audit->was_dormant   = true;
    audit->pll_sys_cs    = pll_sys_hw->cs;
    audit->pll_sys_pwr   = pll_sys_hw->pwr;
    audit->pll_usb_cs    = pll_usb_hw->cs;
    audit->pll_usb_pwr   = pll_usb_hw->pwr;
    audit->xosc_status   = xosc_hw->status;
    audit->rosc_status   = 0u;
    audit->rosc_div      = rosc_hw->div;
    audit->rosc_sleep_hz = 0u;
    audit->rtc_clk_div   = 0u;
    audit->vreg_ctrl     = vreg_and_chip_reset_hw->vreg;
    audit->bod_ctrl      = vreg_and_chip_reset_hw->bod;
    audit->sleep_en0     = 0u;
    audit->sleep_en1     = 0u;
    audit->clk_ref_div   = clocks_hw->clk[clk_ref].div;
    audit->clk_sys_div   = clocks_hw->clk[clk_sys].div;
    audit->usb_sie_ctrl  = usb_hw->sie_ctrl;
    audit->mempowerdown  = syscfg_hw->mempowerdown;
    audit->xip_ctrl      = xip_ctrl_hw->ctrl;
    audit->resets_reset  = resets_hw->reset;
    audit->pads_ie_mask  = ie_mask;
    audit->sio_gpio_out  = sio_hw->gpio_out;
    audit->sio_gpio_oe   = sio_hw->gpio_oe;
    audit->heap_break    = heap_break;

    // Arm asynchronous DORMANT_WAKE on QSPI_SS LEVEL_LOW and freeze ROSC (0 Hz!)
    if (!(io_qspi_hw->intr & IO_QSPI_INTR_GPIO_QSPI_SS_LEVEL_LOW_BITS)) {
        io_qspi_hw->dormant_wake_irq_ctrl.inte =
            IO_QSPI_DORMANT_WAKE_INTE_GPIO_QSPI_SS_LEVEL_LOW_BITS;
        __dsb();
        __isb();
        rosc_hw->dormant = ROSC_DORMANT_VALUE_DORMANT;
        while (!(rosc_hw->status & ROSC_STATUS_STABLE_BITS)) {
        }
        io_qspi_hw->dormant_wake_irq_ctrl.inte = 0u;
    }

    io_qspi_hw->io[QSPI_SS_IO_IDX].ctrl = saved_ss_ctrl;

    clocks_hw->clk[clk_sys].div = 1u << CLOCKS_CLK_SYS_DIV_INT_LSB;
    clocks_hw->clk[clk_ref].div = 1u << CLOCKS_CLK_REF_DIV_INT_LSB;

    vreg_and_chip_reset_hw->vreg = saved_vreg;
    for (volatile uint32_t d = 0; d < 900u; ++d) {
    }
    while (!(vreg_and_chip_reset_hw->vreg & VREG_AND_CHIP_RESET_VREG_ROK_BITS)) {
    }
    vreg_and_chip_reset_hw->bod = saved_bod;

    xosc_hw->ctrl = (xosc_hw->ctrl & ~XOSC_CTRL_ENABLE_BITS) |
                    (XOSC_CTRL_ENABLE_VALUE_ENABLE << XOSC_CTRL_ENABLE_LSB);
    while (!(xosc_hw->status & XOSC_STATUS_STABLE_BITS)) {
    }
    clocks_hw->clk[clk_ref].ctrl =
        (clocks_hw->clk[clk_ref].ctrl & ~CLOCKS_CLK_REF_CTRL_SRC_BITS) |
        (CLOCKS_CLK_REF_CTRL_SRC_VALUE_XOSC_CLKSRC << CLOCKS_CLK_REF_CTRL_SRC_LSB);
    while (!(clocks_hw->clk[clk_ref].selected &
             (1u << CLOCKS_CLK_REF_CTRL_SRC_VALUE_XOSC_CLKSRC))) {
    }
    rosc_hw->div = ROSC_DIV_VALUE_PASS + 16u;

    syscfg_hw->mempowerdown = 0u;
    xip_ctrl_hw->ctrl = saved_xip_ctrl & ~(XIP_CTRL_POWER_DOWN_BITS | XIP_CTRL_EN_BITS);
    for (volatile uint32_t d = 0; d < 16u; ++d) {
    }
    xip_ctrl_hw->ctrl = saved_xip_ctrl & ~XIP_CTRL_POWER_DOWN_BITS;
    __dsb();
    __isb();
}

static void enter_low_power_clocks(void) {
    clock_configure_int_divider(
        clk_ref,
        CLOCKS_CLK_REF_CTRL_SRC_VALUE_XOSC_CLKSRC,
        0,
        XOSC_HZ,
        3u
    );
    clock_configure_int_divider(
        clk_sys,
        CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLK_REF,
        0,
        XOSC_HZ / 3u,
        4u
    );

    clock_stop(clk_usb);
    clock_stop(clk_adc);
    clock_stop(clk_peri);
    tick_stop(TICK_WATCHDOG);

    pll_deinit(pll_sys);
    pll_deinit(pll_usb);

    rosc_hw->freqa = (ROSC_FREQA_PASSWD_VALUE_PASS << ROSC_FREQA_PASSWD_LSB);
    rosc_hw->freqb = (ROSC_FREQB_PASSWD_VALUE_PASS << ROSC_FREQB_PASSWD_LSB);
    rosc_hw->div   = ROSC_DIV_VALUE_PASS + 0u; // 0 => divide by 32
    rosc_hw->ctrl  = (ROSC_CTRL_ENABLE_VALUE_ENABLE << ROSC_CTRL_ENABLE_LSB) |
                     (ROSC_CTRL_FREQ_RANGE_VALUE_LOW << ROSC_CTRL_FREQ_RANGE_LSB);
    while (!(rosc_hw->status & ROSC_STATUS_STABLE_BITS)) {
        tight_loop_contents();
    }
}

static void restore_full_speed_clocks(void) {
    clock_configure_undivided(
        clk_ref,
        CLOCKS_CLK_REF_CTRL_SRC_VALUE_XOSC_CLKSRC,
        0,
        XOSC_HZ
    );
    clock_configure_undivided(
        clk_sys,
        CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLK_REF,
        0,
        XOSC_HZ
    );
    clock_configure(
        clk_rtc,
        0,
        CLOCKS_CLK_RTC_CTRL_AUXSRC_VALUE_XOSC_CLKSRC,
        XOSC_HZ,
        RTC_TARGET_HZ
    );

    while (!(rosc_hw->status & ROSC_STATUS_STABLE_BITS)) {
        tight_loop_contents();
    }

    pll_init(pll_sys, PLL_SYS_REFDIV, PLL_SYS_VCO_FREQ_HZ, PLL_SYS_POSTDIV1, PLL_SYS_POSTDIV2);
    pll_init(pll_usb, PLL_USB_REFDIV, PLL_USB_VCO_FREQ_HZ, PLL_USB_POSTDIV1, PLL_USB_POSTDIV2);

    clock_configure_undivided(
        clk_sys,
        CLOCKS_CLK_SYS_CTRL_SRC_VALUE_CLKSRC_CLK_SYS_AUX,
        CLOCKS_CLK_SYS_CTRL_AUXSRC_VALUE_CLKSRC_PLL_SYS,
        SYS_CLK_HZ
    );
    clock_configure_undivided(
        clk_usb,
        0,
        CLOCKS_CLK_USB_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,
        USB_CLK_HZ
    );
    clock_configure_undivided(
        clk_adc,
        0,
        CLOCKS_CLK_ADC_CTRL_AUXSRC_VALUE_CLKSRC_PLL_USB,
        USB_CLK_HZ
    );
    clock_configure_undivided(
        clk_peri,
        0,
        CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLK_SYS,
        SYS_CLK_HZ
    );

    tick_start(TICK_WATCHDOG, XOSC_HZ / MHZ);
}

static void suspend_usb_for_sleep(void) {
    if (!g_usb_suspended_for_sleep) {
        stdio_flush();
        sleep_ms(30);

        g_saved_usb_irq_en = irq_is_enabled(USBCTRL_IRQ);
        if (g_saved_usb_irq_en) {
            irq_set_enabled(USBCTRL_IRQ, false);
        }
        g_saved_usb_pullup_en = (usb_hw->sie_ctrl & USB_SIE_CTRL_PULLUP_EN_BITS) != 0u;
        if (g_saved_usb_pullup_en) {
            hw_clear_bits(&usb_hw->sie_ctrl, USB_SIE_CTRL_PULLUP_EN_BITS);
        }
        hw_set_bits(&usb_hw->sie_ctrl, USB_SIE_CTRL_TRANSCEIVER_PD_BITS);

#if defined(LIB_PICO_STDIO_USB) && LIB_PICO_STDIO_USB
        // Clear TinyUSB's mounted / CDC DTR line_state before sleeping so
        // stdio_usb_connected() does not return stale `true` on wake prior to
        // the USB host's BUS_RESET and fresh CDC enumeration.
        if (tud_inited()) {
            dcd_event_bus_signal(0, DCD_EVENT_UNPLUGGED, false);
            stdio_flush();
        }
#endif

        g_usb_suspended_for_sleep = true;
    }
}

static void resume_usb_after_sleep(void) {
    if (g_usb_suspended_for_sleep) {
        hw_clear_bits(&usb_hw->sie_ctrl, USB_SIE_CTRL_TRANSCEIVER_PD_BITS);
        busy_wait_us_32(10);
        if (g_saved_usb_irq_en) {
            irq_set_enabled(USBCTRL_IRQ, true);
        }
        if (g_saved_usb_pullup_en) {
            hw_set_bits(&usb_hw->sie_ctrl, USB_SIE_CTRL_PULLUP_EN_BITS);
        }
        g_usb_suspended_for_sleep = false;
    }
}

static uint32_t compute_mem_pd_mask(uintptr_t *out_heap_break) {
    uintptr_t heap_break = (uintptr_t)_sbrk(0);
    *out_heap_break = heap_break;
    uint32_t mask = SYSCFG_MEMPOWERDOWN_ROM_BITS | SYSCFG_MEMPOWERDOWN_SRAM4_BITS;
    if (heap_break >= NON_STRIPED_SRAM0_BASE && heap_break <= NON_STRIPED_SRAM0_LIMIT) {
        mask |= SYSCFG_MEMPOWERDOWN_SRAM1_BITS |
                SYSCFG_MEMPOWERDOWN_SRAM2_BITS |
                SYSCFG_MEMPOWERDOWN_SRAM3_BITS;
    }
    return mask;
}

static bool sleep_rtc_chunk_seconds(uint32_t chunk_sec) {
    if (chunk_sec < 2u) {
        chunk_sec = 2u;
    }

    const datetime_t base_dt = {
        .year  = 2026,
        .month = 1,
        .day   = 1,
        .dotw  = 4,
        .hour  = 0,
        .min   = 0,
        .sec   = 0,
    };
    rtc_set_datetime(&base_dt);
    busy_wait_us_32(100);

    const datetime_t alarm_dt = {
        .year  = 2026,
        .month = 1,
        .day   = 1,
        .dotw  = 4,
        .hour  = (int8_t)(chunk_sec / 3600u),
        .min   = (int8_t)((chunk_sec % 3600u) / 60u),
        .sec   = (int8_t)(chunk_sec % 60u),
    };

    rtc_set_alarm(&alarm_dt, NULL);

    bool cyw43_stays_on =
        (sio_hw->gpio_out & (1u << CYW43_DEFAULT_PIN_WL_REG_ON)) != 0u;
    low_power_audit_t *target_audit =
        cyw43_stays_on ? &g_last_on_air_audit : &g_last_audit;

    uintptr_t heap_break = 0u;
    uint32_t mem_pd_mask = compute_mem_pd_mask(&heap_break);

    // Mask interrupts across the entire pad/clock teardown -> SRAM sleep ->
    // full-speed clock/RTC/pad/NVIC restoration sequence so wake ISRs never
    // preempt at 12 MHz with TICK_WATCHDOG stopped or GPIO pads isolated.
    uint32_t irq_state = save_and_disable_interrupts();

    // Enable ONLY RTC_IRQ + IO_IRQ_QSPI (for BOOTSEL wake) in NVIC during sleep
    io_rw_32 *const nvic_iser = (io_rw_32 *)(PPB_BASE + M0PLUS_NVIC_ISER_OFFSET);
    io_rw_32 *const nvic_icer = (io_rw_32 *)(PPB_BASE + M0PLUS_NVIC_ICER_OFFSET);
    io_rw_32 *const nvic_icpr = (io_rw_32 *)(PPB_BASE + M0PLUS_NVIC_ICPR_OFFSET);
    uint32_t saved_nvic_iser  = *nvic_iser;
    const uint32_t wake_irqs  = (1u << RTC_IRQ) | (1u << IO_IRQ_QSPI);
    *nvic_icer = saved_nvic_iser & ~wake_irqs;
    *nvic_iser = wake_irqs;

    uint32_t saved_pads[30];
    for (uint pin = 0; pin < 30u; ++pin) {
        saved_pads[pin] = pads_bank0_hw->io[pin];
        uint32_t clear_mask = PADS_BANK0_GPIO0_IE_BITS;
        if (cyw43_stays_on && pin == CYW43_DEFAULT_PIN_WL_DATA_IN) {
            clear_mask |= PADS_BANK0_GPIO0_PDE_BITS;
        }
        hw_clear_bits(&pads_bank0_hw->io[pin], clear_mask);
    }

    enter_low_power_clocks();
    bool woke_by_button = deep_sleep_wfi_sram(mem_pd_mask, heap_break, target_audit);
    restore_full_speed_clocks();

    // Cleanly disarm the RTC alarm while clk_rtc is back on 16,384 Hz XOSC and
    // clear any latched RTC_IRQ / IO_IRQ_QSPI pending bits before unmasking.
    rtc_disable_alarm();
    *nvic_icpr = wake_irqs;

    for (uint pin = 0; pin < 30u; ++pin) {
        pads_bank0_hw->io[pin] = saved_pads[pin];
    }
    *nvic_icer = wake_irqs & ~saved_nvic_iser;
    *nvic_iser = saved_nvic_iser;

    restore_interrupts(irq_state);

    return woke_by_button;
}

bool low_power_deep_sleep_ex(uint32_t total_seconds, bool reconnect_usb_on_wake) {
    if (total_seconds == 0u) {
        return false;
    }

    suspend_usb_for_sleep();

    bool woke_by_button = false;
    uint32_t remaining = total_seconds;
    while (remaining > 0u) {
        uint32_t chunk = (remaining > MAX_RTC_SLEEP_CHUNK_SEC)
                             ? MAX_RTC_SLEEP_CHUNK_SEC
                             : remaining;
        if (remaining > chunk && (remaining - chunk) == 1u) {
            chunk -= 1u;
        }
        if (sleep_rtc_chunk_seconds(chunk)) {
            woke_by_button = true;
            break;
        }
        remaining -= chunk;
    }

    if (reconnect_usb_on_wake || woke_by_button) {
        resume_usb_after_sleep();
    }
    return woke_by_button;
}

bool low_power_deep_sleep_seconds(uint32_t total_seconds) {
    return low_power_deep_sleep_ex(total_seconds, true);
}

void low_power_dormant_until_bootsel(bool reconnect_usb_on_wake) {
    suspend_usb_for_sleep();

    bool cyw43_stays_on =
        (sio_hw->gpio_out & (1u << CYW43_DEFAULT_PIN_WL_REG_ON)) != 0u;
    low_power_audit_t *target_audit =
        cyw43_stays_on ? &g_last_on_air_audit : &g_last_audit;

    uintptr_t heap_break = 0u;
    uint32_t mem_pd_mask = compute_mem_pd_mask(&heap_break);

    uint32_t irq_state = save_and_disable_interrupts();

    io_rw_32 *const nvic_iser = (io_rw_32 *)(PPB_BASE + M0PLUS_NVIC_ISER_OFFSET);
    io_rw_32 *const nvic_icer = (io_rw_32 *)(PPB_BASE + M0PLUS_NVIC_ICER_OFFSET);
    uint32_t saved_nvic_iser  = *nvic_iser;
    *nvic_icer = saved_nvic_iser;

    uint32_t saved_pads[30];
    for (uint pin = 0; pin < 30u; ++pin) {
        saved_pads[pin] = pads_bank0_hw->io[pin];
        uint32_t clear_mask = PADS_BANK0_GPIO0_IE_BITS;
        if (cyw43_stays_on && pin == CYW43_DEFAULT_PIN_WL_DATA_IN) {
            clear_mask |= PADS_BANK0_GPIO0_PDE_BITS;
        }
        hw_clear_bits(&pads_bank0_hw->io[pin], clear_mask);
    }

    enter_low_power_clocks();
    dormant_until_bootsel_sram(mem_pd_mask, heap_break, target_audit);
    restore_full_speed_clocks();

    for (uint pin = 0; pin < 30u; ++pin) {
        pads_bank0_hw->io[pin] = saved_pads[pin];
    }
    *nvic_iser = saved_nvic_iser;

    restore_interrupts(irq_state);

    if (reconnect_usb_on_wake) {
        resume_usb_after_sleep();
    }
}

void low_power_clear_audit(void) {
    g_last_audit.valid        = false;
    g_last_on_air_audit.valid = false;
}

void low_power_clear_on_air_audit(void) {
    g_last_on_air_audit.valid = false;
}

void low_power_print_last_audit(void) {
    if (!g_last_audit.valid && !g_last_on_air_audit.valid) {
        return;
    }

    printf("  --- Silicon Deep-Sleep Register Audit (captured pre-sleep) ---\n");

    if (g_last_audit.valid) {
        uint32_t vsel = (g_last_audit.vreg_ctrl & VREG_AND_CHIP_RESET_VREG_VSEL_BITS)
                        >> VREG_AND_CHIP_RESET_VREG_VSEL_LSB;
        uint32_t mv = (vsel >= 6u) ? (850u + (vsel - 6u) * 50u) : 800u;
        uint32_t bod_vsel = (g_last_audit.bod_ctrl & VREG_AND_CHIP_RESET_BOD_VSEL_BITS)
                            >> VREG_AND_CHIP_RESET_BOD_VSEL_LSB;
        uint32_t bod_mv = 473u + bod_vsel * 43u;
        uint32_t ref_div = (g_last_audit.clk_ref_div & CLOCKS_CLK_REF_DIV_INT_BITS)
                           >> CLOCKS_CLK_REF_DIV_INT_LSB;
        uint32_t sys_div = (g_last_audit.clk_sys_div & CLOCKS_CLK_SYS_DIV_INT_BITS)
                           >> CLOCKS_CLK_SYS_DIV_INT_LSB;
        uint32_t rtc_div_int = (g_last_audit.rtc_clk_div & CLOCKS_CLK_RTC_DIV_INT_BITS)
                               >> CLOCKS_CLK_RTC_DIV_INT_LSB;
        uint32_t rtc_div_frac = g_last_audit.rtc_clk_div & CLOCKS_CLK_RTC_DIV_FRAC_BITS;

        const uint32_t wl_mask = (1u << CYW43_DEFAULT_PIN_WL_REG_ON) |
                                 (1u << CYW43_DEFAULT_PIN_WL_DATA_OUT) |
                                 (1u << CYW43_DEFAULT_PIN_WL_CS) |
                                 (1u << CYW43_DEFAULT_PIN_WL_CLOCK);
        bool wl_oe_ok   = (g_last_audit.sio_gpio_oe & wl_mask) == wl_mask;
        bool wl_out_low = (g_last_audit.sio_gpio_out & wl_mask) == 0u;
        bool resets_ok  = (g_last_audit.resets_reset & UNUSED_PERIPHERALS_RESET_MASK) ==
                          UNUSED_PERIPHERALS_RESET_MASK;

        printf("    PLL_SYS  : pwr=0x%02lx cs=0x%08lx -> %s\n",
               (unsigned long)g_last_audit.pll_sys_pwr,
               (unsigned long)g_last_audit.pll_sys_cs,
               (g_last_audit.pll_sys_pwr == PLL_PWR_BITS && !(g_last_audit.pll_sys_cs & PLL_CS_LOCK_BITS))
                   ? "OFF (VCO+PD+POSTDIV powered down)" : "ACTIVE");
        printf("    PLL_USB  : pwr=0x%02lx cs=0x%08lx -> %s\n",
               (unsigned long)g_last_audit.pll_usb_pwr,
               (unsigned long)g_last_audit.pll_usb_cs,
               (g_last_audit.pll_usb_pwr == PLL_PWR_BITS && !(g_last_audit.pll_usb_cs & PLL_CS_LOCK_BITS))
                   ? "OFF (VCO+PD+POSTDIV powered down)" : "ACTIVE");
        printf("    XOSC     : status=0x%08lx      -> %s\n",
               (unsigned long)g_last_audit.xosc_status,
               !(g_last_audit.xosc_status & (XOSC_STATUS_ENABLED_BITS | XOSC_STATUS_STABLE_BITS))
                   ? "OFF (external 12 MHz crystal powered down!)" : "ACTIVE");
        if (g_last_audit.was_dormant) {
            printf("    ROSC_RTC : DORMANT (0.000 MHz)    -> ALL oscillators paused at 0 Hz (woke on BOOTSEL!)\n");
        } else {
            printf("    ROSC_RTC : status=0x%08lx div=0x%03lx -> LOW /32 @ 0.90V = %lu.%03lu MHz (RTC div=%lu+%lu/256 -> 16384 Hz)\n",
                   (unsigned long)g_last_audit.rosc_status,
                   (unsigned long)g_last_audit.rosc_div,
                   (unsigned long)(g_last_audit.rosc_sleep_hz / 1000000u),
                   (unsigned long)((g_last_audit.rosc_sleep_hz % 1000000u) / 1000u),
                   (unsigned long)rtc_div_int,
                   (unsigned long)rtc_div_frac);
        }
        printf("    VREG/BOD : vreg=0x%04lx bod=0x%02lx   -> %lu mV core (BOD=%lu mV)\n",
               (unsigned long)g_last_audit.vreg_ctrl,
               (unsigned long)g_last_audit.bod_ctrl,
               (unsigned long)mv,
               (unsigned long)bod_mv);
        if (!g_last_audit.was_dormant) {
            printf("    SLEEP_EN : en0=0x%08lx en1=0x%04lx -> %s\n",
                   (unsigned long)g_last_audit.sleep_en0,
                   (unsigned long)g_last_audit.sleep_en1,
                   (g_last_audit.sleep_en0 == CLOCKS_SLEEP_EN0_CLK_RTC_RTC_BITS && g_last_audit.sleep_en1 == 0u)
                       ? "46/47 clocks GATED (CLK_RTC_RTC only)" : "PARTIAL");
            printf("    CLK_DIV  : ref_div=%lu sys_div=%lu     -> ROSC/32 spine divided /%lu (gated in WFI)\n",
                   (unsigned long)ref_div,
                   (unsigned long)sys_div,
                   (unsigned long)(ref_div * sys_div));
        }
        printf("    USB_PHY  : sie_ctrl=0x%08lx    -> %s\n",
               (unsigned long)g_last_audit.usb_sie_ctrl,
               ((g_last_audit.usb_sie_ctrl & USB_SIE_CTRL_TRANSCEIVER_PD_BITS) &&
                !(g_last_audit.usb_sie_ctrl & USB_SIE_CTRL_PULLUP_EN_BITS))
                   ? "OFF (3.3V PHY transceiver PD=1, D+ pullup=0)" : "ACTIVE");
        printf("    MEM_PD   : syscfg_pd=0x%02lx         -> %s (heap_brk=0x%08lx)\n",
               (unsigned long)g_last_audit.mempowerdown,
               (g_last_audit.mempowerdown == FULL_BLOCKED_MEM_PD_MASK)
                   ? "212 KB OFF (SRAM1..4 + ROM hard power-gated)" : "PARTIAL",
               (unsigned long)g_last_audit.heap_break);
        printf("    XIP_CACHE: ctrl=0x%02lx              -> %s\n",
               (unsigned long)g_last_audit.xip_ctrl,
               (g_last_audit.xip_ctrl & XIP_CTRL_POWER_DOWN_BITS)
                   ? "OFF (16 KB XIP cache SRAM powered down)" : "ACTIVE");
        printf("    PADS_IE  : ie_mask=0x%08lx     -> %s\n",
               (unsigned long)g_last_audit.pads_ie_mask,
               (g_last_audit.pads_ie_mask == 0u) ? "0/30 GPIO input buffers active" : "SOME IE ON");
        printf("    CYW43_IO : oe_ok=%u out_low=%u      -> %s\n",
               wl_oe_ok ? 1u : 0u,
               wl_out_low ? 1u : 0u,
               (wl_oe_ok && wl_out_low)
                   ? "WL_REG_ON=0 (CYW43 off, SMPS PFM, VSYS Q1 off)"
                   : "ACTIVE / NOT CLAMPED LOW");
        printf("    RESETS   : reset=0x%08lx       -> %s\n",
               (unsigned long)g_last_audit.resets_reset,
               resets_ok
                   ? "ADC, SPI0/1, UART0/1, I2C0/1, PWM held in reset"
                   : "SOME UNUSED PERIPHERALS ACTIVE");
    }

    if (g_last_on_air_audit.valid) {
        bool wl_stayed_high =
            (g_last_on_air_audit.sio_gpio_out &
             ((1u << CYW43_DEFAULT_PIN_WL_REG_ON) | (1u << CYW43_DEFAULT_PIN_WL_CS))) ==
            ((1u << CYW43_DEFAULT_PIN_WL_REG_ON) | (1u << CYW43_DEFAULT_PIN_WL_CS));
        printf("    ON_AIR_LP: xosc=0x%08lx pd=0x%02lx -> RP2040 ALSO %s @ 900 mV while CYW43 broadcast (WL_ON+CS=%u)\n",
               (unsigned long)g_last_on_air_audit.xosc_status,
               (unsigned long)g_last_on_air_audit.mempowerdown,
               g_last_on_air_audit.was_dormant ? "DORMANT (0 Hz)" : "deep-slept",
               wl_stayed_high ? 1u : 0u);
    }
}
