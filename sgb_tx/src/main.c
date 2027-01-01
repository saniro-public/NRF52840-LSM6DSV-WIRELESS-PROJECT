#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <zephyr/usb/usb_device.h>
#include <zephyr/usb/class/usb_hid.h>
#include <zephyr/sys/reboot.h>
#include <hal/nrf_gpio.h>
#include <hal/nrf_power.h>
#include <esb.h>
#include <stdio.h>
#include <string.h>
#include "sgb_rf_protocol.h"

/* LSM6DSV register map */
#define LSM_WHO_AM_I    0x0F
#define LSM_CTRL1       0x10
#define LSM_CTRL2       0x11
#define LSM_CTRL3       0x12
#define LSM_CTRL6       0x15
#define LSM_CTRL7       0x16
#define LSM_CTRL8       0x17
#define LSM_CTRL9       0x18
#define LSM_OUTX_L_G    0x22 /* 12 bytes: Gx, Gy, Gz, Ax, Ay, Az (int16 LE) */

static const struct spi_dt_spec lsm_spi = SPI_DT_SPEC_GET(
    DT_NODELABEL(imu_spi),
    SPI_OP_MODE_MASTER | SPI_WORD_SET(8) | SPI_TRANSFER_MSB |
    SPI_MODE_CPOL | SPI_MODE_CPHA,
    0);

static int lsm_write_reg(uint8_t reg, uint8_t val)
{
    uint8_t tx[2] = { (uint8_t)(reg & 0x7F), val };
    const struct spi_buf tx_buf = { .buf = tx, .len = sizeof(tx) };
    const struct spi_buf_set tx_set = { .buffers = &tx_buf, .count = 1 };
    return spi_write_dt(&lsm_spi, &tx_set);
}

static int lsm_read_regs(uint8_t reg, uint8_t *dst, size_t len)
{
    uint8_t tx[16] = {0};
    uint8_t rx[16] = {0};
    tx[0] = (uint8_t)(reg | 0x80);
    const struct spi_buf tx_buf = { .buf = tx, .len = len + 1 };
    const struct spi_buf rx_buf = { .buf = rx, .len = len + 1 };
    const struct spi_buf_set tx_set = { .buffers = &tx_buf, .count = 1 };
    const struct spi_buf_set rx_set = { .buffers = &rx_buf, .count = 1 };
    int err = spi_transceive_dt(&lsm_spi, &tx_set, &rx_set);
    if (err == 0) {
        memcpy(dst, &rx[1], len);
    }
    return err;
}

static void lsm_init_1920hz(void)
{
    /* Software reset */
    lsm_write_reg(LSM_CTRL3, 0x01);
    k_msleep(20);

    /* BDU = 1, IF_INC = 1 */
    lsm_write_reg(LSM_CTRL3, 0x44);

    /* Accel = 1920 Hz High-Performance (0x0A), ±4g (FS_XL=1 -> exact 8192 LSB/g DS4 scale)
     * + hardware LPF2_XL_EN (CTRL9=0x08) with HP_LPF2_XL_BW=3 (ODR/45 ≈ 43 Hz) in CTRL8=0x61
     */
    lsm_write_reg(LSM_CTRL1, 0x0A);
    lsm_write_reg(LSM_CTRL8, 0x61);
    lsm_write_reg(LSM_CTRL9, 0x08);

    /* Gyro = 1920 Hz High-Performance (0x0A), ±2000 dps (FS_G=4) + LPF1_G_BW=2 (~156 Hz) */
    lsm_write_reg(LSM_CTRL2, 0x0A);
    lsm_write_reg(LSM_CTRL6, 0x24);
    /* Enable LSM6DSV built-in hardware gyro LPF1 (CTRL7 bit 0 = LPF1_G_EN) */
    lsm_write_reg(LSM_CTRL7, 0x01);
}

static int clocks_start(void)
{
    int err;
    int res;
    struct onoff_manager *clk_mgr;
    struct onoff_client clk_cli;

    clk_mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
    if (!clk_mgr) {
        return -ENXIO;
    }
    sys_notify_init_spinwait(&clk_cli.notify);
    err = onoff_request(clk_mgr, &clk_cli);
    if (err < 0) {
        return err;
    }
    do {
        err = sys_notify_fetch_result(&clk_cli.notify, &res);
        if (!err && res) {
            return res;
        }
    } while (err);
    return 0;
}

static volatile int rf_init_err = 0;
static volatile int last_tx_err = 0;
static volatile uint32_t tx_ok_count = 0;
static volatile uint32_t tx_fail_count = 0;

static void sgb_esb_event_handler(struct esb_evt const *event)
{
    if (event->evt_id == ESB_EVENT_TX_SUCCESS) {
        tx_ok_count++;
    } else if (event->evt_id == ESB_EVENT_TX_FAILED) {
        tx_fail_count++;
    }
}

static int rf_init(void)
{
    uint8_t base_addr_0[4] = SGB_RF_BASE_ADDR_0;
    uint8_t base_addr_1[4] = SGB_RF_BASE_ADDR_1;
    uint8_t addr_prefix[8] = SGB_RF_PREFIXES;

    struct esb_config cfg = ESB_DEFAULT_CONFIG;
    cfg.protocol = ESB_PROTOCOL_ESB_DPL;
    cfg.bitrate = ESB_BITRATE_2MBPS;
    cfg.mode = ESB_MODE_PTX;
    cfg.event_handler = sgb_esb_event_handler;
    cfg.selective_auto_ack = true;
    cfg.tx_output_power = ESB_TX_POWER_8DBM;

    int err = esb_init(&cfg);
    if (err) {
        return err;
    }
    err = esb_set_rf_channel(SGB_RF_CHANNEL);
    if (err) {
        return err;
    }
    err = esb_set_base_address_0(base_addr_0);
    if (err) {
        return err;
    }
    err = esb_set_base_address_1(base_addr_1);
    if (err) {
        return err;
    }
    return esb_set_prefixes(addr_prefix, 8);
}

static inline int16_t clamp_i16(int32_t v)
{
    if (v > 32767) return 32767;
    if (v < -32768) return -32768;
    return (int16_t)v;
}

static volatile int16_t saadc_sample = 0;

static int32_t read_vddh_mv(void)
{
    saadc_sample = 0;

    NRF_SAADC->RESOLUTION = SAADC_RESOLUTION_VAL_12bit << SAADC_RESOLUTION_VAL_Pos;
    NRF_SAADC->OVERSAMPLE = 0;
    NRF_SAADC->SAMPLERATE = 0;
    NRF_SAADC->CH[0].PSELP = SAADC_CH_PSELP_PSELP_VDDHDIV5;
    NRF_SAADC->CH[0].PSELN = SAADC_CH_PSELN_PSELN_NC;
    NRF_SAADC->CH[0].CONFIG =
        (SAADC_CH_CONFIG_RESP_Bypass << SAADC_CH_CONFIG_RESP_Pos) |
        (SAADC_CH_CONFIG_RESN_Bypass << SAADC_CH_CONFIG_RESN_Pos) |
        (SAADC_CH_CONFIG_GAIN_Gain1_2 << SAADC_CH_CONFIG_GAIN_Pos) |
        (SAADC_CH_CONFIG_REFSEL_Internal << SAADC_CH_CONFIG_REFSEL_Pos) |
        (SAADC_CH_CONFIG_TACQ_10us << SAADC_CH_CONFIG_TACQ_Pos) |
        (SAADC_CH_CONFIG_MODE_SE << SAADC_CH_CONFIG_MODE_Pos);
    NRF_SAADC->RESULT.PTR = (uint32_t)&saadc_sample;
    NRF_SAADC->RESULT.MAXCNT = 1;
    NRF_SAADC->ENABLE = 1;

    NRF_SAADC->EVENTS_STARTED = 0;
    NRF_SAADC->TASKS_START = 1;
    while (!NRF_SAADC->EVENTS_STARTED) {
    }

    NRF_SAADC->EVENTS_END = 0;
    NRF_SAADC->TASKS_SAMPLE = 1;
    while (!NRF_SAADC->EVENTS_END) {
    }

    NRF_SAADC->EVENTS_STOPPED = 0;
    NRF_SAADC->TASKS_STOP = 1;
    while (!NRF_SAADC->EVENTS_STOPPED) {
    }

    NRF_SAADC->ENABLE = 0;

    int32_t raw = saadc_sample;
    if (raw < 0) {
        raw = 0;
    }
    /* 12-bit, Gain 1/2, Ref 0.6V -> 1.2V FS on VDDH/5 -> 6000mV FS across 4096 counts */
    return (raw * 6000) / 4096;
}

/* Piecewise 1S LiPo discharge curve under load (mV -> %) */
static int battery_mv_to_pct(int32_t mv)
{
    static const int16_t mv_tbl[]  = { 3400, 3500, 3600, 3680, 3750, 3820, 3920, 4020, 4150 };
    static const uint8_t pct_tbl[] = {    0,    5,   10,   20,   35,   50,   70,   85,  100 };
    const int n = (int)(sizeof(mv_tbl) / sizeof(mv_tbl[0]));

    if (mv <= mv_tbl[0]) {
        return 0;
    }
    if (mv >= mv_tbl[n - 1]) {
        return 100;
    }
    for (int i = 0; i < n - 1; i++) {
        if (mv <= mv_tbl[i + 1]) {
            int32_t dv = mv_tbl[i + 1] - mv_tbl[i];
            int32_t dp = pct_tbl[i + 1] - pct_tbl[i];
            return (int)(pct_tbl[i] + ((mv - mv_tbl[i]) * dp) / dv);
        }
    }
    return 100;
}

/* Exact 47-byte DS4 HID Report Descriptor (same as holyiot_rx / fix35) */
static const uint8_t ds4_report_desc[] = {
    0x05, 0x01,       /* Usage Page (Generic Desktop) */
    0x09, 0x05,       /* Usage (Game Pad) */
    0xA1, 0x01,       /* Collection (Application) */
    0x85, 0x01,       /*   Report ID (1) */
    0x06, 0x00, 0xFF, /*   Usage Page (Vendor Defined 0xFF00) */
    0x09, 0x01,       /*   Usage (0x01) */
    0x15, 0x00,       /*   Logical Minimum (0) */
    0x26, 0xFF, 0x00, /*   Logical Maximum (255) */
    0x75, 0x08,       /*   Report Size (8) */
    0x95, 0x3F,       /*   Report Count (63) */
    0x81, 0x02,       /*   Input (Data,Var,Abs) */
    0x85, 0x02,       /*   Report ID (2) */
    0x09, 0x02,       /*   Usage (0x02) */
    0x95, 0x2F,       /*   Report Count (47) */
    0x91, 0x02,       /*   Output (Data,Var,Abs) */
    0x85, 0x05,       /*   Report ID (5) */
    0x09, 0x03,       /*   Usage (0x03) */
    0x95, 0x29,       /*   Report Count (41) */
    0xB1, 0x02,       /*   Feature (Data,Var,Abs) */
    0x85, 0x09,       /*   Report ID (9) */
    0x09, 0x04,       /*   Usage (0x04) */
    0x95, 0x10,       /*   Report Count (16) */
    0xB1, 0x02,       /*   Feature (Data,Var,Abs) */
    0xC0              /* End Collection */
};

static struct k_spinlock imu_lock;
static struct sgb_rf_packet latest_pkt;
static const struct device *hid_dev = NULL;
static K_SEM_DEFINE(ep_ready_sem, 1, 1);

static volatile int32_t latest_bat_mv = 0;
static volatile uint32_t tx_pkt_count = 0;
static volatile uint32_t hid_tx_count = 0;
static volatile uint8_t lsm_who_am_i = 0;

static volatile bool hid_ready = false;
static volatile bool usb_active = false;
static volatile bool usb_configured = false;
static volatile uint32_t last_hid_tx_cyc = 0;

static void usb_status_cb(enum usb_dc_status_code status, const uint8_t *param)
{
    ARG_UNUSED(param);
    if (status == USB_DC_CONFIGURED) {
        usb_configured = true;
        k_sem_give(&ep_ready_sem);
    } else if (status == USB_DC_DISCONNECTED || status == USB_DC_SUSPEND || status == USB_DC_RESET) {
        usb_configured = false;
    }
}

static void hid_int_in_ready(const struct device *dev)
{
    ARG_UNUSED(dev);
    last_hid_tx_cyc = k_cycle_get_32();
    hid_tx_count++;
    k_sem_give(&ep_ready_sem);
}

static const struct hid_ops ds4_hid_ops = {
    .int_in_ready = hid_int_in_ready,
};

static inline bool is_usb_hid_streaming(void)
{
    if (!usb_active || !usb_configured || hid_tx_count == 0U) {
        return false;
    }
    if (!(NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk)) {
        return false;
    }
    return k_cyc_to_ms_floor32(k_cycle_get_32() - last_hid_tx_cyc) < 50U;
}

/* Standalone wired 1000 Hz DS4 USB HID output thread (runs when plugged into a PC) */
static void usb_hid_thread(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1); ARG_UNUSED(p2); ARG_UNUSED(p3);
    uint8_t report[64];
    uint8_t counter = 0;

    while (1) {
        if (!hid_ready || !hid_dev || !usb_active || !usb_configured ||
            !(NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk)) {
            k_msleep(20);
            continue;
        }

        k_sem_take(&ep_ready_sem, K_MSEC(5));

        struct sgb_rf_packet snap;
        k_spinlock_key_t key = k_spin_lock(&imu_lock);
        snap = latest_pkt;
        k_spin_unlock(&imu_lock, key);

        memset(report, 0, sizeof(report));
        report[0] = 0x01;       /* DS4 Input Report ID */
        report[1] = 0x80;       /* LX center */
        report[2] = 0x80;       /* LY center */
        report[3] = 0x80;       /* RX center */
        report[4] = 0x80;       /* RY center */
        report[5] = 0x08;       /* D-pad neutral, face buttons released */
        report[6] = 0x00;       /* Shoulder/Share/Options/Stick buttons released */
        report[7] = (uint8_t)((counter++ & 0x3F) << 2);

        uint64_t now_us = k_cyc_to_us_floor64(k_cycle_get_32());
        uint16_t ts = (uint16_t)(((now_us * 3ULL) / 16ULL) & 0xFFFFU);
        report[10] = (uint8_t)(ts & 0xFF);
        report[11] = (uint8_t)((ts >> 8) & 0xFF);

        report[13] = (uint8_t)(snap.gx & 0xFF);
        report[14] = (uint8_t)((snap.gx >> 8) & 0xFF);
        report[15] = (uint8_t)(snap.gy & 0xFF);
        report[16] = (uint8_t)((snap.gy >> 8) & 0xFF);
        report[17] = (uint8_t)(snap.gz & 0xFF);
        report[18] = (uint8_t)((snap.gz >> 8) & 0xFF);

        report[19] = (uint8_t)(snap.ax & 0xFF);
        report[20] = (uint8_t)((snap.ax >> 8) & 0xFF);
        report[21] = (uint8_t)(snap.ay & 0xFF);
        report[22] = (uint8_t)((snap.ay >> 8) & 0xFF);
        report[23] = (uint8_t)(snap.az & 0xFF);
        report[24] = (uint8_t)((snap.az >> 8) & 0xFF);

        unsigned int bat_pct = SGB_FLAGS_BAT_PCT(snap.flags);
        if (bat_pct > 100U) {
            bat_pct = 100U;
        }
        uint8_t ds4_bat = (uint8_t)((bat_pct + 5U) / 10U);
        report[30] = (bat_pct >= 98U) ? 0x1B : (uint8_t)(0x10U | ds4_bat);
        report[35] = 0x80;      /* Touchpad finger 1 inactive */
        report[39] = 0x80;      /* Touchpad finger 2 inactive */

        int err = hid_int_ep_write(hid_dev, report, sizeof(report), NULL);
        if (err != 0) {
            k_msleep(2);
            k_sem_give(&ep_ready_sem);
        }
    }
}

K_THREAD_DEFINE(usb_hid_tid, 1024, usb_hid_thread, NULL, NULL, NULL, 2, 0, 0);

/* Optional USB CDC 'dfu'/'status'/'bat' listener thread */
static void cdc_dfu_thread(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1); ARG_UNUSED(p2); ARG_UNUSED(p3);
    const struct device *uart = DEVICE_DT_GET(DT_NODELABEL(cdc_acm_uart0));
    if (!device_is_ready(uart)) {
        return;
    }
    char buf[16];
    int idx = 0;
    while (1) {
        if (!usb_active) {
            if (hid_ready && (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk)) {
                if (usb_enable(usb_status_cb) == 0) {
                    usb_active = true;
                }
            }
            k_msleep(200);
            continue;
        }
        unsigned char c;
        if (uart_poll_in(uart, &c) == 0) {
            uart_poll_out(uart, c);
            if (c == '\r' || c == '\n') {
                if (c == '\r') {
                    uart_poll_out(uart, '\n');
                }
                buf[idx] = '\0';
                if (strcmp(buf, "dfu") == 0) {
                    nrf_power_gpregret_set(NRF_POWER, 0, 0x57);
                    sys_reboot(SYS_REBOOT_COLD);
                } else if (strcmp(buf, "bat") == 0) {
                    int32_t bat_mv = latest_bat_mv;
                    int bat_pct = battery_mv_to_pct(bat_mv);
                    char msg[64];
                    int len = snprintf(msg, sizeof(msg),
                        "bat=%dmV (%d%%)\r\n",
                        (int)bat_mv, bat_pct);
                    for (int i = 0; i < len; i++) {
                        uart_poll_out(uart, (unsigned char)msg[i]);
                    }
                } else if (strcmp(buf, "status") == 0) {
                    int32_t bat_mv = latest_bat_mv;
                    int bat_pct = battery_mv_to_pct(bat_mv);
                    char msg[180];
                    int len = snprintf(msg, sizeof(msg),
                        "tx=%u hid=%u wired=%u ok=%u fail=%u rf=%d err=%d ch=%u who=0x%02x bat=%dmV(%d%%)\r\n",
                        (unsigned int)tx_pkt_count,
                        (unsigned int)hid_tx_count,
                        is_usb_hid_streaming() ? 1U : 0U,
                        (unsigned int)tx_ok_count,
                        (unsigned int)tx_fail_count,
                        (int)rf_init_err,
                        (int)last_tx_err,
                        (unsigned int)NRF_RADIO->FREQUENCY,
                        (unsigned int)lsm_who_am_i,
                        (int)bat_mv,
                        bat_pct);
                    for (int i = 0; i < len; i++) {
                        uart_poll_out(uart, (unsigned char)msg[i]);
                    }
                }
                idx = 0;
            } else if (idx < (int)sizeof(buf) - 1) {
                buf[idx++] = (char)c;
            }
        } else {
            k_msleep(20);
        }
    }
}

K_THREAD_DEFINE(cdc_dfu_tid, 1024, cdc_dfu_thread, NULL, NULL, NULL, 7, 0, 0);

int main(void)
{
    NRF_POWER->RESETREAS = 0xFFFFFFFFU;

    /* Turn on ProMicro/SuperMini blue LED (P0.15) immediately to show main() started */
    nrf_gpio_cfg_output(NRF_GPIO_PIN_MAP(0, 15));
    nrf_gpio_pin_set(NRF_GPIO_PIN_MAP(0, 15));

    clocks_start();

    hid_dev = device_get_binding("HID_0");
    if (hid_dev) {
        usb_hid_register_device(hid_dev, ds4_report_desc, sizeof(ds4_report_desc), &ds4_hid_ops);
        usb_hid_init(hid_dev);
    }
    hid_ready = true;

    if (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) {
        if (usb_enable(usb_status_cb) == 0) {
            usb_active = true;
        }
    }

    if (!spi_is_ready_dt(&lsm_spi)) {
        return -ENODEV;
    }

    /* promicro_uf2/board.c already powers on vcc-gpios (P0.17) and gnd-gpios (P0.20) in PRE_KERNEL_1 */
    k_msleep(50);

    lsm_init_1920hz();
    /* Wait for LSM6DSV gyro turn-on transient (~70 ms) to settle */
    k_msleep(100);
    uint8_t who = 0;
    if (lsm_read_regs(LSM_WHO_AM_I, &who, 1) == 0) {
        lsm_who_am_i = who;
    }
    rf_init_err = rf_init();

    uint8_t raw[12];
    int16_t zro[3] = {0, 0, 0};
    uint16_t cal_flag = 0;

    /* Startup-only ZRO calibration (250 ms = 500 samples @ 2000 Hz).
     * Never runs again after boot so steady aiming is never disturbed.
     */
    {
        int32_t cal_sum[3] = {0, 0, 0};
        int16_t cal_min[3] = {32767, 32767, 32767};
        int16_t cal_max[3] = {-32768, -32768, -32768};
        int valid = 0;
        for (int i = 0; i < 500; i++) {
            if (lsm_read_regs(LSM_OUTX_L_G, raw, 12) == 0) {
                int16_t rg0 = (int16_t)(raw[0] | (raw[1] << 8));
                int16_t rg1 = (int16_t)(raw[2] | (raw[3] << 8));
                int16_t rg2 = (int16_t)(raw[4] | (raw[5] << 8));
                if (rg0 < cal_min[0]) cal_min[0] = rg0;
                if (rg0 > cal_max[0]) cal_max[0] = rg0;
                if (rg1 < cal_min[1]) cal_min[1] = rg1;
                if (rg1 > cal_max[1]) cal_max[1] = rg1;
                if (rg2 < cal_min[2]) cal_min[2] = rg2;
                if (rg2 > cal_max[2]) cal_max[2] = rg2;
                cal_sum[0] += rg0;
                cal_sum[1] += rg1;
                cal_sum[2] += rg2;
                valid++;
            }
            k_usleep(500);
        }
        if (valid >= 450 &&
            (cal_max[0] - cal_min[0]) <= 80 &&
            (cal_max[1] - cal_min[1]) <= 80 &&
            (cal_max[2] - cal_min[2]) <= 80) {
            int32_t avg0 = cal_sum[0] / valid;
            int32_t avg1 = cal_sum[1] / valid;
            int32_t avg2 = cal_sum[2] / valid;
            if (avg0 > -150 && avg0 < 150 &&
                avg1 > -150 && avg1 < 150 &&
                avg2 > -150 && avg2 < 150) {
                zro[0] = (int16_t)avg0;
                zro[1] = (int16_t)avg1;
                zro[2] = (int16_t)avg2;
                cal_flag = 1;
            }
        }
    }

    struct esb_payload tx_payload = {
        .length = sizeof(struct sgb_rf_packet),
        .pipe = 0,
        .noack = true,
    };
    struct sgb_rf_packet pkt = {
        .magic = SGB_RF_MAGIC,
        .flags = cal_flag,
    };

    latest_bat_mv = read_vddh_mv();
    uint32_t bat_pct_cached = (uint32_t)battery_mv_to_pct(latest_bat_mv);

    const uint32_t period_cyc = k_us_to_cyc_near32(500);
    uint32_t next_cyc = k_cycle_get_32();
    uint8_t seq = 0;

    while (1) {
        if (lsm_read_regs(LSM_OUTX_L_G, raw, 12) == 0) {
            /* Raw LSM6DSV: Gyro ±2000 dps (70 mdps/LSB), Accel ±4g (0.122 mg/LSB) */
            int16_t rg0 = (int16_t)(raw[0] | (raw[1] << 8));
            int16_t rg1 = (int16_t)(raw[2] | (raw[3] << 8));
            int16_t rg2 = (int16_t)(raw[4] | (raw[5] << 8));

            int32_t g0 = (int32_t)rg0 - zro[0];
            int32_t g1 = (int32_t)rg1 - zro[1];
            int32_t g2 = (int32_t)rg2 - zro[2];

            int32_t a0 = (int16_t)(raw[6]  | (raw[7]  << 8));
            int32_t a1 = (int16_t)(raw[8]  | (raw[9]  << 8));
            int32_t a2 = (int16_t)(raw[10] | (raw[11] << 8));

            /* Exact DS4 scaling:
             * Gyro:  70 mdps/LSB * 16 LSB/(deg/s) = 1.120 -> * 1120 / 1000
             * Accel: ±4g = 0.122 mg/LSB = 8192 LSB/g -> 1:1 exact DS4 scale
             */
            int32_t gx = (g0 * 1120) / 1000;
            int32_t gy = (g1 * 1120) / 1000;
            int32_t gz = (g2 * 1120) / 1000;
            int32_t ax = a0;
            int32_t ay = a1;
            int32_t az = a2;

#if defined(SGB_ORIENT_INVERTED)
            pkt.gx = clamp_i16(-gy);
            pkt.gy = clamp_i16(-gz);
            pkt.gz = clamp_i16( gx);
            pkt.ax = clamp_i16(-ay);
            pkt.ay = clamp_i16(-az);
            pkt.az = clamp_i16( ax);
#elif defined(SGB_ORIENT_HANDHELD)
            pkt.gx = clamp_i16( gy);
            pkt.gy = clamp_i16( gx);
            pkt.gz = clamp_i16(-gz);
            pkt.ax = clamp_i16( ay);
            pkt.ay = clamp_i16( ax);
            pkt.az = clamp_i16(-az);
#else /* SGB_ORIENT_NORMAL */
            pkt.gx = clamp_i16( gy);
            pkt.gy = clamp_i16(-gz);
            pkt.gz = clamp_i16(-gx);
            pkt.ax = clamp_i16( ay);
            pkt.ay = clamp_i16(-az);
            pkt.az = clamp_i16(-ax);
#endif
            if ((tx_pkt_count & 0xFFFU) == 0U && tx_pkt_count > 0U) {
                int32_t sample_mv = read_vddh_mv();
                latest_bat_mv = (latest_bat_mv * 3 + sample_mv) / 4;
                bat_pct_cached = (uint32_t)battery_mv_to_pct(latest_bat_mv);
            }
            uint32_t up_s = (uint32_t)(k_uptime_get() / 1000LL);
            if (up_s > 127U) {
                up_s = 127U;
            }
            uint32_t usb_chg = (NRF_POWER->USBREGSTATUS & POWER_USBREGSTATUS_VBUSDETECT_Msk) ? 1U : 0U;
            pkt.flags = SGB_FLAGS_PACK(cal_flag, bat_pct_cached, usb_chg, up_s);
            pkt.seq = seq++;

            k_spinlock_key_t key = k_spin_lock(&imu_lock);
            latest_pkt = pkt;
            k_spin_unlock(&imu_lock, key);

            if (!is_usb_hid_streaming()) {
                memcpy(tx_payload.data, &pkt, sizeof(pkt));
                int tx_err = esb_write_payload(&tx_payload);
                if (tx_err != 0) {
                    esb_flush_tx();
                    tx_err = esb_write_payload(&tx_payload);
                }
                last_tx_err = tx_err;
            }
            tx_pkt_count++;
            if ((tx_pkt_count & 0xFF) == 0) {
                nrf_gpio_pin_toggle(NRF_GPIO_PIN_MAP(0, 15));
            }
        }

        /* Exact 1000 Hz (1000 us) transmit cadence */
        next_cyc += period_cyc;
        int32_t rem_cyc = (int32_t)(next_cyc - k_cycle_get_32());
        if (rem_cyc > 0) {
            k_usleep(k_cyc_to_us_floor32((uint32_t)rem_cyc));
        } else if (rem_cyc < -(int32_t)(period_cyc * 5)) {
            /* Resync if significantly delayed */
            next_cyc = k_cycle_get_32();
        }
    }
    return 0;
}
