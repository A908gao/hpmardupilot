#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#include "board.h"
#include "pinmux.h"
#include "hpm_uart_drv.h"
#include "hpm_clock_drv.h"
#include "hpm_gpio_drv.h"
#include "hpm_gptmr_drv.h"
#include "hpm_trgm_drv.h"
#include "hpm_romapi.h"
#include "hpm_l1c_drv.h"
#include "hpm_mchtmr_drv.h"
#include "hpm_csr_drv.h"
#include "hpm_interrupt.h"
#include "hpm_pmp_drv.h"
#include "usb_cdc.h"

#define BL_FLASH_BASE        0x80000000UL
#define BL_APP_OFFSET        0x00020000UL
#define BL_APP_BASE          (BL_FLASH_BASE + BL_APP_OFFSET)
#define BL_FLASH_SIZE        0x00400000UL
#define BL_FLASH_PAGE        256U
#define BL_FW_SIZE           (BL_FLASH_SIZE - BL_APP_OFFSET)
#define BL_APP_MAGIC         0x48504D41UL
#define BL_HOLD_ADDR         0x0117C100UL
#define BL_HOLD_MAGIC0       0xB00710ADUL
#define BL_HOLD_MAGIC1       0x48504D42UL
#define BL_BOARD_ID          60U
#define BL_BOARD_REV         0U
#define BL_PROTO_REV         5U

#define PROTO_INSYNC         0x12
#define PROTO_EOC            0x20
#define PROTO_OK             0x10
#define PROTO_FAILED         0x11
#define PROTO_INVALID        0x13
#define PROTO_GET_SYNC       0x21
#define PROTO_GET_DEVICE     0x22
#define PROTO_CHIP_ERASE     0x23
#define PROTO_PROG_MULTI     0x27
#define PROTO_READ_MULTI     0x28
#define PROTO_GET_CRC        0x29
#define PROTO_GET_OTP        0x2A
#define PROTO_GET_SN         0x2B
#define PROTO_GET_CHIP       0x2C
#define PROTO_SET_DELAY      0x2D
#define PROTO_GET_CHIP_DES   0x2E
#define PROTO_BOOT           0x30
#define PROTO_SET_BAUD       0x33
#define PROTO_CHIP_FULL_ERASE 0x40

/* Orange is full red plus this share of green, in percent. */
#define LED_ORANGE_GREEN     35U
/* Give up on an upload that has gone quiet and show the idle pattern again. */
#define FLASHING_TIMEOUT_MS  3000U

#define PORT_NONE 0
#define PORT_UART 1
#define PORT_USB  2

static xpi_nor_config_t s_nor_cfg;
static uint32_t s_sector_size = 4096;
static uint32_t s_prog_addr;
static uint32_t s_read_addr;
static int s_port;
static bool s_synced;
static bool s_flashing;
static uint64_t s_flashing_ms;
static uint8_t s_prog_buf[BL_FLASH_PAGE] __attribute__((aligned(4)));

static uint64_t now_ms(void)
{
    uint32_t freq = clock_get_frequency(clock_mchtmr0);
    if (freq == 0U) {
        freq = 24000000U;
    }
    return (mchtmr_get_count(HPM_MCHTMR) * 1000ULL) / freq;
}

static void led_red_set(bool on)
{
    gpio_write_pin(BOARD_R_GPIO_CTRL, BOARD_R_GPIO_INDEX, BOARD_R_GPIO_PIN,
                   on ? BOARD_LED_ON_LEVEL : BOARD_LED_OFF_LEVEL);
}

static void led_blue_set(bool on)
{
    gpio_write_pin(BOARD_B_GPIO_CTRL, BOARD_B_GPIO_INDEX, BOARD_B_GPIO_PIN,
                   on ? BOARD_LED_ON_LEVEL : BOARD_LED_OFF_LEVEL);
}

/* Dimmed in hardware, because the CPU is stalled while flash is erased. */
static void led_green_dim(bool on)
{
    static bool active;

    if (on == active) {
        return;
    }
    active = on;
#ifdef BOARD_G_PWM_TIMER
    if (on) {
        gptmr_channel_config_t cfg;
        trgm_output_t out = { false, trgm_output_same_as_input, BOARD_G_PWM_TRGM_IN };
        uint32_t period;

        clock_add_to_group(BOARD_G_PWM_TIMER_CLK, 0);
        period = clock_get_frequency(BOARD_G_PWM_TIMER_CLK) / 1000U;
        gptmr_channel_get_default_config(BOARD_G_PWM_TIMER, &cfg);
        cfg.debug_mode = false;
        cfg.reload = period;
        /* The LED is active low: high until cmp[0], then low until reload. */
        cfg.cmp_initial_polarity_high = true;
        cfg.cmp[0] = period / 100U * (100U - LED_ORANGE_GREEN);
        cfg.cmp[1] = period;
        gptmr_channel_config(BOARD_G_PWM_TIMER, BOARD_G_PWM_TIMER_CH, &cfg, true);
        trgm_output_config(BOARD_G_PWM_TRGM, BOARD_G_PWM_TRGM_OUT, &out);
        trgm_enable_io_output(BOARD_G_PWM_TRGM, 1UL << BOARD_G_PWM_TRGM_OUT);
        HPM_IOC->PAD[BOARD_G_PWM_PAD].FUNC_CTL = BOARD_G_PWM_PAD_FUNC;
        return;
    }
    HPM_IOC->PAD[BOARD_G_PWM_PAD].FUNC_CTL = BOARD_G_PWM_PAD_GPIO;
    trgm_disable_io_output(BOARD_G_PWM_TRGM, 1UL << BOARD_G_PWM_TRGM_OUT);
    gptmr_stop_counter(BOARD_G_PWM_TIMER, BOARD_G_PWM_TIMER_CH);
#endif
    gpio_write_pin(BOARD_G_GPIO_CTRL, BOARD_G_GPIO_INDEX, BOARD_G_GPIO_PIN,
                   on ? BOARD_LED_ON_LEVEL : BOARD_LED_OFF_LEVEL);
}

/* Idle: solid blue, blinking red. Writing firmware: solid orange. */
static void boot_leds_update(void)
{
    if (s_flashing && (now_ms() - s_flashing_ms) > FLASHING_TIMEOUT_MS) {
        s_flashing = false;
    }
    led_blue_set(!s_flashing);
    led_red_set(s_flashing || ((now_ms() / 100U) & 1U) != 0U);
    led_green_dim(s_flashing);
}

static void flashing_active(void)
{
    s_flashing = true;
    s_flashing_ms = now_ms();
    boot_leds_update();
}

static void bootloader_pma_init(void)
{
    pmp_entry_t entry[2];
    extern uint32_t __noncacheable_start__[];
    extern uint32_t __noncacheable_end__[];
    extern uint32_t __share_mem_start__[];
    extern uint32_t __share_mem_end__[];
    uint32_t start = (uint32_t)__noncacheable_start__;
    uint32_t length = (uint32_t)__noncacheable_end__ - start;

    /* USB DMA buffers live in noncacheable RAM. Do not lock ILM: the
     * application startup still has to copy its vector table there. */
    entry[0].pmp_addr = PMP_NAPOT_ADDR(start, length);
    entry[0].pmp_cfg.val = PMP_CFG(READ_EN, WRITE_EN, EXECUTE_EN, ADDR_MATCH_NAPOT, REG_UNLOCK);
    entry[0].pma_addr = PMA_NAPOT_ADDR(start, length);
    entry[0].pma_cfg.val = PMA_CFG(ADDR_MATCH_NAPOT, MEM_TYPE_MEM_NON_CACHE_BUF, AMO_EN);

    start = (uint32_t)__share_mem_start__;
    length = (uint32_t)__share_mem_end__ - start;
    entry[1].pmp_addr = PMP_NAPOT_ADDR(start, length);
    entry[1].pmp_cfg.val = PMP_CFG(READ_EN, WRITE_EN, EXECUTE_EN, ADDR_MATCH_NAPOT, REG_UNLOCK);
    entry[1].pma_addr = PMA_NAPOT_ADDR(start, length);
    entry[1].pma_cfg.val = PMA_CFG(ADDR_MATCH_NAPOT, MEM_TYPE_MEM_NON_CACHE_BUF, AMO_EN);
    pmp_config(entry, 2);
}

static void uart0_init(uint32_t baud)
{
    uart_config_t cfg;

    init_uart_pins(HPM_UART0);
    clock_add_to_group(clock_uart0, 0);
    uart_default_config(HPM_UART0, &cfg);
    cfg.baudrate = baud;
    cfg.src_freq_in_hz = clock_get_frequency(clock_uart0);
    uart_init(HPM_UART0, &cfg);
    {
        volatile uint32_t *trace = (volatile uint32_t *)0x0114F000u;
        trace[0] = 0x55415254u;
        trace[1] = HPM_PIOC->PAD[IOC_PAD_PY05].FUNC_CTL;
        trace[2] = HPM_PIOC->PAD[IOC_PAD_PY06].FUNC_CTL;
        trace[3] = HPM_PIOC->PAD[IOC_PAD_PY07].FUNC_CTL;
        trace[4] = HPM_IOC->PAD[IOC_PAD_PY06].FUNC_CTL;
        trace[5] = HPM_IOC->PAD[IOC_PAD_PY07].FUNC_CTL;
        trace[6] = HPM_GPIO0->DI[GPIO_DI_GPIOY].VALUE;
    }
}

static int port_read_raw(int port)
{
    if (port == PORT_UART) {
        if (uart_check_status(HPM_UART0, uart_stat_data_ready)) {
            return uart_read_byte(HPM_UART0);
        }
        return -1;
    }
    if (port == PORT_USB) {
        return bl_usb_read();
    }
    return -1;
}

static void port_write(int port, const uint8_t *data, uint32_t len)
{
    if (port == PORT_UART) {
        for (uint32_t i = 0; i < len; i++) {
            uart_send_byte(HPM_UART0, data[i]);
        }
        return;
    }
    if (port == PORT_USB) {
        bl_usb_write(data, len);
    }
}

static int cin(uint32_t timeout_ms)
{
    uint64_t deadline = now_ms() + timeout_ms;
    for (;;) {
        int c = port_read_raw(s_port);
        if (c >= 0) {
            ((volatile uint32_t *)0x0114F000u)[7]++;
            return c;
        }
        if (now_ms() >= deadline) {
            return -1;
        }
    }
}

static bool wait_eoc(uint32_t timeout_ms)
{
    return cin(timeout_ms) == PROTO_EOC;
}

static void reply(uint8_t status)
{
    uint8_t data[2] = { PROTO_INSYNC, status };
    port_write(s_port, data, 2);
}

static void cout_u32(uint32_t v)
{
    uint8_t data[4] = {
        (uint8_t)(v), (uint8_t)(v >> 8), (uint8_t)(v >> 16), (uint8_t)(v >> 24)
    };
    port_write(s_port, data, 4);
}

static bool flash_init(void)
{
    xpi_nor_config_option_t option;

    option.header.U = 0xfcf90002U;
    option.option0.U = 0x00000007U;
    option.option1.U = 0x00001000U;
    option.option2.U = 0U;
    if (rom_xpi_nor_auto_config(BOARD_APP_XPI_NOR_XPI_BASE, &s_nor_cfg, &option) != status_success) {
        return false;
    }
    rom_xpi_nor_get_property(BOARD_APP_XPI_NOR_XPI_BASE, &s_nor_cfg,
                             xpi_nor_property_sector_size, &s_sector_size);
    if (s_sector_size == 0U) {
        s_sector_size = 4096U;
    }
    return true;
}

static bool flash_read(uint32_t offset, uint8_t *dst, uint32_t len)
{
    const uint8_t *src;

    if ((offset + len) > BL_FLASH_SIZE) {
        return false;
    }
    l1c_dc_invalidate((uint32_t)(BL_FLASH_BASE + offset), len);
    src = (const uint8_t *)(BL_FLASH_BASE + offset);
    memcpy(dst, src, len);
    return true;
}

static bool flash_is_erased(uint32_t offset, uint32_t len)
{
    uint8_t buf[256];
    while (len > 0U) {
        uint32_t chunk = len > sizeof(buf) ? sizeof(buf) : len;
        if (!flash_read(offset, buf, chunk)) {
            return false;
        }
        for (uint32_t i = 0; i < chunk; i++) {
            if (buf[i] != 0xFFU) {
                return false;
            }
        }
        offset += chunk;
        len -= chunk;
    }
    return true;
}

static bool flash_erase_app(void)
{
    uint32_t block = 65536U;
    for (uint32_t off = BL_APP_OFFSET; off < BL_FLASH_SIZE; ) {
        uint32_t span = block;
        if ((off % block) != 0U || (BL_FLASH_SIZE - off) < block) {
            span = s_sector_size;
        }
        if (!flash_is_erased(off, span)) {
            if (off < BL_APP_OFFSET) {
                return false;
            }
            if (rom_xpi_nor_erase(BOARD_APP_XPI_NOR_XPI_BASE, xpi_xfer_channel_auto,
                                  &s_nor_cfg, off, span) != status_success) {
                return false;
            }
            l1c_dc_invalidate_all();
            fencei();
        }
        off += span;
    }
    return true;
}

static bool flash_program(uint32_t app_off, const uint8_t *src, uint32_t len)
{
    if ((app_off + len) > BL_FW_SIZE || (len & 3U) != 0U) {
        return false;
    }
    uint32_t flash_off = BL_APP_OFFSET + app_off;
    if (flash_off < BL_APP_OFFSET) {
        return false;
    }
    while (len > 0U) {
        /* A single program operation must not cross a flash page. */
        uint32_t chunk = BL_FLASH_PAGE - (flash_off % BL_FLASH_PAGE);
        if (chunk > len) {
            chunk = len;
        }
        memcpy(s_prog_buf, src, chunk);
        if (rom_xpi_nor_program(BOARD_APP_XPI_NOR_XPI_BASE, xpi_xfer_channel_auto, &s_nor_cfg,
                                (const uint32_t *)s_prog_buf, flash_off, chunk) != status_success) {
            return false;
        }
        flash_off += chunk;
        src += chunk;
        len -= chunk;
    }
    l1c_dc_invalidate_all();
    fencei();
    return true;
}

static uint32_t crc32_update(uint32_t crc, const uint8_t *buf, uint32_t size)
{
    while (size--) {
        crc ^= *buf++;
        for (uint8_t i = 0; i < 8; i++) {
            uint32_t mask = -(crc & 1U);
            crc >>= 1;
            crc ^= (0xEDB88320U & mask);
        }
    }
    return crc;
}

static bool app_valid(uint32_t *entry_out)
{
    uint32_t hdr[4];
    if (!flash_read(BL_APP_OFFSET, (uint8_t *)hdr, sizeof(hdr))) {
        return false;
    }
    if (hdr[0] != BL_APP_MAGIC) {
        return false;
    }
    if (hdr[1] < BL_APP_BASE || hdr[1] >= (BL_FLASH_BASE + BL_FLASH_SIZE)) {
        return false;
    }
    if (entry_out) {
        *entry_out = hdr[1];
    }
    return true;
}

static bool hold_requested(void)
{
    volatile uint32_t *hold = (volatile uint32_t *)BL_HOLD_ADDR;
    bool held = (hold[0] == BL_HOLD_MAGIC0) && (hold[1] == BL_HOLD_MAGIC1);
    hold[0] = 0;
    hold[1] = 0;
    return held;
}

static void jump_to_app(uint32_t entry)
{
    led_red_set(false);
    led_blue_set(false);
    led_green_dim(false);
    bl_usb_stop();
    clear_csr(CSR_MSTATUS, CSR_MSTATUS_MIE_MASK);
    fencei();
    ((void (*)(void))entry)();
}

static int poll_any_port(void)
{
    int c = port_read_raw(PORT_USB);
    if (c >= 0) {
        s_port = PORT_USB;
        return c;
    }
    c = port_read_raw(PORT_UART);
    if (c >= 0) {
        s_port = PORT_UART;
        return c;
    }
    return -1;
}

static bool handle_command(int cmd)
{
    switch (cmd) {
    case PROTO_GET_SYNC:
        if (!wait_eoc(20)) {
            reply(PROTO_INVALID);
            return false;
        }
        s_synced = true;
        reply(PROTO_OK);
        return true;

    case PROTO_GET_DEVICE: {
        int arg = cin(100);
        if (arg < 0 || !wait_eoc(20)) {
            reply(PROTO_INVALID);
            return false;
        }
        s_read_addr = 0;
        switch (arg) {
        case 1:
            cout_u32(BL_PROTO_REV);
            break;
        case 2:
            cout_u32(BL_BOARD_ID);
            break;
        case 3:
            cout_u32(BL_BOARD_REV);
            break;
        case 4:
            cout_u32(BL_FW_SIZE);
            break;
        case 5: {
            uint8_t vec[16];
            if (!flash_read(BL_APP_OFFSET + 7U * 4U, vec, sizeof(vec))) {
                reply(PROTO_FAILED);
                return false;
            }
            port_write(s_port, vec, sizeof(vec));
            break;
        }
        case 6:
            cout_u32(0);
            break;
        default:
            reply(PROTO_INVALID);
            return false;
        }
        reply(PROTO_OK);
        return true;
    }

    case PROTO_CHIP_ERASE:
    case PROTO_CHIP_FULL_ERASE:
        if (!s_synced || !wait_eoc(20)) {
            reply(PROTO_INVALID);
            return false;
        }
        flashing_active();
        if (!flash_erase_app()) {
            reply(PROTO_FAILED);
            return false;
        }
        flashing_active();
        s_prog_addr = 0;
        reply(PROTO_OK);
        return true;

    case PROTO_PROG_MULTI: {
        int arg = cin(200);
        if (!s_synced || arg < 0 || (arg & 3) || !((s_prog_addr + (uint32_t)arg) <= BL_FW_SIZE)) {
            reply(PROTO_INVALID);
            return false;
        }
        /* uploader.py and ground stations send up to 252 bytes at a time. */
        uint8_t buf[256];
        for (int i = 0; i < arg; i++) {
            int c = cin(1000);
            if (c < 0) {
                reply(PROTO_INVALID);
                return false;
            }
            buf[i] = (uint8_t)c;
        }
        if (!wait_eoc(200)) {
            reply(PROTO_INVALID);
            return false;
        }
        flashing_active();
        if (!flash_program(s_prog_addr, buf, (uint32_t)arg)) {
            reply(PROTO_FAILED);
            return false;
        }
        s_prog_addr += (uint32_t)arg;
        reply(PROTO_OK);
        return true;
    }

    case PROTO_READ_MULTI: {
        int arg = cin(50);
        if (arg < 0 || !wait_eoc(20) || (s_read_addr + (uint32_t)arg) > BL_FW_SIZE) {
            reply(PROTO_INVALID);
            return false;
        }
        uint8_t buf[256];
        if (!flash_read(BL_APP_OFFSET + s_read_addr, buf, (uint32_t)arg)) {
            reply(PROTO_FAILED);
            return false;
        }
        port_write(s_port, buf, (uint32_t)arg);
        s_read_addr += (uint32_t)arg;
        reply(PROTO_OK);
        return true;
    }

    case PROTO_GET_CRC: {
        if (!wait_eoc(20)) {
            reply(PROTO_INVALID);
            return false;
        }
        flashing_active();
        uint32_t crc = 0;
        uint8_t buf[256];
        for (uint32_t off = 0; off < BL_FW_SIZE; off += sizeof(buf)) {
            if (!flash_read(BL_APP_OFFSET + off, buf, sizeof(buf))) {
                reply(PROTO_FAILED);
                return false;
            }
            crc = crc32_update(crc, buf, sizeof(buf));
        }
        flashing_active();
        cout_u32(crc);
        reply(PROTO_OK);
        return true;
    }

    case PROTO_GET_OTP:
    case PROTO_GET_SN: {
        (void)cin(50);
        (void)cin(50);
        (void)cin(50);
        (void)cin(50);
        if (!wait_eoc(20)) {
            reply(PROTO_INVALID);
            return false;
        }
        cout_u32(0);
        reply(PROTO_OK);
        return true;
    }

    case PROTO_GET_CHIP:
        if (!wait_eoc(20)) {
            reply(PROTO_INVALID);
            return false;
        }
        cout_u32(0x6754);
        reply(PROTO_OK);
        return true;

    case PROTO_GET_CHIP_DES: {
        static const char des[] = "HPM6750,A";
        if (!wait_eoc(20)) {
            reply(PROTO_INVALID);
            return false;
        }
        cout_u32((uint32_t)(sizeof(des) - 1U));
        port_write(s_port, (const uint8_t *)des, sizeof(des) - 1U);
        reply(PROTO_OK);
        return true;
    }

    case PROTO_SET_DELAY:
        (void)cin(50);
        if (!wait_eoc(20)) {
            reply(PROTO_INVALID);
            return false;
        }
        reply(PROTO_OK);
        return true;

    case PROTO_SET_BAUD: {
        uint32_t baud = 0;
        for (int i = 0; i < 4; i++) {
            int c = cin(100);
            if (c < 0) {
                reply(PROTO_INVALID);
                return false;
            }
            baud |= ((uint32_t)c) << (8 * i);
        }
        if (!wait_eoc(20) || baud < 9600U) {
            reply(PROTO_INVALID);
            return false;
        }
        reply(PROTO_OK);
        if (s_port == PORT_UART) {
            board_delay_ms(5);
            uart0_init(baud);
        }
        return true;
    }

    case PROTO_BOOT: {
        uint32_t entry = 0;
        if (!wait_eoc(1000)) {
            reply(PROTO_INVALID);
            return false;
        }
        if (!app_valid(&entry)) {
            reply(PROTO_FAILED);
            return false;
        }
        reply(PROTO_OK);
        board_delay_ms(50);
        jump_to_app(entry);
        return true;
    }

    default:
        reply(PROTO_INVALID);
        return false;
    }
}

int main(void)
{
    uint32_t entry = 0;
    bool stay;
    uint64_t start;

    /* Do not call board_init(): it locks ILM read-only, and the application
     * startup must write the vector table into ILM before main(). */
    board_init_clock();
    bootloader_pma_init();
    board_init_led_pins();
    led_blue_set(true);
    led_red_set(false);
    uart0_init(115200);
    bl_usb_init();
    set_csr(CSR_MSTATUS, CSR_MSTATUS_MIE_MASK);

    if (!flash_init()) {
        for (;;) {
            boot_leds_update();
        }
    }

    stay = hold_requested() || !app_valid(&entry);
    start = now_ms();
    s_port = PORT_NONE;

    for (;;) {
        int c;
        if (s_port == PORT_NONE) {
            c = poll_any_port();
        } else {
            c = port_read_raw(s_port);
        }

        if (c >= 0) {
            stay = true;
            handle_command(c);
        }

        if (!stay && app_valid(&entry) && (now_ms() - start) > 1500U) {
            jump_to_app(entry);
        }

        boot_leds_update();
    }
}
