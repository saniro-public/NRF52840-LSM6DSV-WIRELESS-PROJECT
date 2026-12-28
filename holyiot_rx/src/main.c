#include <zephyr/kernel.h>
#include <zephyr/device.h>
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

/* Exact 47-byte DS4 HID Report Descriptor from fix35 */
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
static uint32_t last_rx_cyc = 0;
static uint8_t last_rx_seq = 0;
static uint8_t last_tx_up_s = 0;
static volatile uint32_t rx_pkt_count = 0;
static volatile uint32_t rx_any_count = 0;
static volatile uint32_t rx_drop_count = 0;
static volatile uint32_t rx_gap_count = 0;
static volatile uint32_t rx_max_gap_ms = 0;
static volatile uint32_t tx_reboot_count = 0;
static volatile uint32_t gyro_sat_count = 0;
static volatile uint32_t hid_stale_count = 0;
static volatile int rf_init_err = 0;
static K_SEM_DEFINE(ep_ready_sem, 1, 1);

static void hid_int_in_ready(const struct device *dev)
{
    ARG_UNUSED(dev);
    k_sem_give(&ep_ready_sem);
}

static const struct hid_ops ds4_hid_ops = {
    .int_in_ready = hid_int_in_ready,
};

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

static void sgb_esb_event_handler(struct esb_evt const *event)
{
    struct esb_payload rx_payload;
    if (event->evt_id == ESB_EVENT_RX_RECEIVED) {
        while (esb_read_rx_payload(&rx_payload) == 0) {
            rx_any_count++;
            if (rx_payload.length == sizeof(struct sgb_rf_packet) &&
                rx_payload.data[0] == SGB_RF_MAGIC) {
                struct sgb_rf_packet incoming;
                memcpy(&incoming, rx_payload.data, sizeof(incoming));
                uint32_t now_cyc = k_cycle_get_32();
                uint8_t cur_up_s = SGB_FLAGS_UP_S(incoming.flags);

                k_spinlock_key_t key = k_spin_lock(&imu_lock);
                if (rx_pkt_count > 0) {
                    uint32_t gap_ms = k_cyc_to_ms_floor32(now_cyc - last_rx_cyc);
                    if (gap_ms > rx_max_gap_ms) {
                        rx_max_gap_ms = gap_ms;
                    }
                    if (gap_ms > 25U) {
                        rx_gap_count++;
                    }
                    uint8_t missed = (uint8_t)(incoming.seq - last_rx_seq - 1U);
                    rx_drop_count += missed;
                    if (cur_up_s < last_tx_up_s) {
                        tx_reboot_count++;
                    }
                }
                if (incoming.gx >= 32700 || incoming.gx <= -32700 ||
                    incoming.gy >= 32700 || incoming.gy <= -32700 ||
                    incoming.gz >= 32700 || incoming.gz <= -32700) {
                    gyro_sat_count++;
                }
                latest_pkt = incoming;
                last_rx_cyc = now_cyc;
                last_rx_seq = incoming.seq;
                last_tx_up_s = cur_up_s;
                rx_pkt_count++;
                k_spin_unlock(&imu_lock, key);

                if ((rx_pkt_count & 0x3F) == 0) {
                    nrf_gpio_pin_toggle(NRF_GPIO_PIN_MAP(0, 6));
                }
            }
        }
    }
}

static int rf_init_rx(void)
{
    uint8_t base_addr_0[4] = SGB_RF_BASE_ADDR_0;
    uint8_t base_addr_1[4] = SGB_RF_BASE_ADDR_1;
    uint8_t addr_prefix[8] = SGB_RF_PREFIXES;

    struct esb_config cfg = ESB_DEFAULT_CONFIG;
    cfg.protocol = ESB_PROTOCOL_ESB_DPL;
    cfg.bitrate = ESB_BITRATE_2MBPS;
    cfg.mode = ESB_MODE_PRX;
    cfg.event_handler = sgb_esb_event_handler;
    cfg.selective_auto_ack = true;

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
    err = esb_set_prefixes(addr_prefix, 8);
    if (err) {
        return err;
    }
    return esb_start_rx();
}

static void cdc_dfu_thread(void *p1, void *p2, void *p3)
{
    ARG_UNUSED(p1); ARG_UNUSED(p2); ARG_UNUSED(p3);
    const struct device *uart = DEVICE_DT_GET(DT_NODELABEL(cdc_acm_uart));
    if (!device_is_ready(uart)) {
        return;
    }
    char buf[16];
    int idx = 0;
    while (1) {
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
                } else if (strcmp(buf, "clear") == 0) {
                    k_spinlock_key_t key = k_spin_lock(&imu_lock);
                    rx_drop_count = 0;
                    rx_gap_count = 0;
                    rx_max_gap_ms = 0;
                    tx_reboot_count = 0;
                    gyro_sat_count = 0;
                    hid_stale_count = 0;
                    k_spin_unlock(&imu_lock, key);
                    const char *ok = "cleared\r\n";
                    for (int i = 0; ok[i] != '\0'; i++) {
                        uart_poll_out(uart, (unsigned char)ok[i]);
                    }
                } else if (strcmp(buf, "status") == 0) {
                    struct sgb_rf_packet snap;
                    uint32_t count, drops, gaps, maxgap, reboots, sat, stale;
                    k_spinlock_key_t key = k_spin_lock(&imu_lock);
                    snap = latest_pkt;
                    count = rx_pkt_count;
                    drops = rx_drop_count;
                    gaps = rx_gap_count;
                    maxgap = rx_max_gap_ms;
                    reboots = tx_reboot_count;
                    sat = gyro_sat_count;
                    stale = hid_stale_count;
                    k_spin_unlock(&imu_lock, key);
                    unsigned int cal = SGB_FLAGS_CAL(snap.flags);
                    unsigned int bat_pct = SGB_FLAGS_BAT_PCT(snap.flags);
                    unsigned int usb_chg = SGB_FLAGS_USB_CHG(snap.flags);
                    unsigned int up_s = SGB_FLAGS_UP_S(snap.flags);
                    char msg[220];
                    int len = snprintf(msg, sizeof(msg),
                        "rx=%u drop=%u gaps=%u maxgap=%ums stale=%u reboots=%u sat=%u bat=%u%% chg=%u up=%us cal=%u ch=%u g=(%d,%d,%d)\r\n",
                        (unsigned int)count,
                        (unsigned int)drops,
                        (unsigned int)gaps,
                        (unsigned int)maxgap,
                        (unsigned int)stale,
                        (unsigned int)reboots,
                        (unsigned int)sat,
                        bat_pct,
                        usb_chg,
                        up_s,
                        cal,
                        (unsigned int)NRF_RADIO->FREQUENCY,
                        snap.gx, snap.gy, snap.gz);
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
    clocks_start();

    const struct device *hid_dev = device_get_binding("HID_0");
    if (!hid_dev) {
        return -ENODEV;
    }
    usb_hid_register_device(hid_dev, ds4_report_desc, sizeof(ds4_report_desc), &ds4_hid_ops);
    usb_hid_init(hid_dev);
    usb_enable(NULL);

    /* Green LED (P0.06, active-low): OFF until packets arrive, toggles on RX */
    nrf_gpio_cfg_output(NRF_GPIO_PIN_MAP(0, 6));
    nrf_gpio_pin_set(NRF_GPIO_PIN_MAP(0, 6));

    rf_init_err = rf_init_rx();

    /* Drive Holyiot-21017 RFX2401C FEM in RX LNA mode (CRX=P0.22 HIGH, CTX=P0.24 LOW) after ESB init */
    nrf_gpio_cfg_output(NRF_GPIO_PIN_MAP(0, 24));
    nrf_gpio_pin_clear(NRF_GPIO_PIN_MAP(0, 24));
    nrf_gpio_cfg_output(NRF_GPIO_PIN_MAP(0, 22));
    nrf_gpio_pin_set(NRF_GPIO_PIN_MAP(0, 22));

    uint8_t report[64];
    uint8_t counter = 0;

    while (1) {
        /* Wait for USB IN endpoint completion (1000 Hz hardware SOF sync!) */
        k_sem_take(&ep_ready_sem, K_MSEC(5));

        struct sgb_rf_packet snap;
        uint32_t rx_cyc;
        uint32_t rx_cnt;
        k_spinlock_key_t key = k_spin_lock(&imu_lock);
        snap = latest_pkt;
        rx_cyc = last_rx_cyc;
        rx_cnt = rx_pkt_count;
        k_spin_unlock(&imu_lock, key);

        uint32_t now_cyc = k_cycle_get_32();
        if (rx_cnt == 0 || k_cyc_to_ms_floor32(now_cyc - rx_cyc) > 25U) {
            if (rx_cnt > 0) {
                hid_stale_count++;
            }
            snap.gx = 0;
            snap.gy = 0;
            snap.gz = 0;
        }

        memset(report, 0, sizeof(report));
        report[0] = 0x01;       /* DS4 Input Report ID */
        report[1] = 0x80;       /* LX center */
        report[2] = 0x80;       /* LY center */
        report[3] = 0x80;       /* RX center */
        report[4] = 0x80;       /* RY center */
        report[5] = 0x08;       /* D-pad neutral, face buttons released */
        report[6] = 0x00;       /* Shoulder/Share/Options/Stick buttons released */
        report[7] = (uint8_t)((counter++ & 0x3F) << 2); /* 6-bit counter in bits 7..2; PS(bit 0) & Touchpad(bit 1) = 0 */

        /* 16-bit DS4 timestamp (5.333 us ticks = us * 3 / 16) */
        uint64_t now_us = k_cyc_to_us_floor64(k_cycle_get_32());
        uint16_t ts = (uint16_t)(((now_us * 3ULL) / 16ULL) & 0xFFFFU);
        report[10] = (uint8_t)(ts & 0xFF);
        report[11] = (uint8_t)((ts >> 8) & 0xFF);

        /* DS4 Gyro: Pitch [13..14], Yaw [15..16], Roll [17..18] */
        report[13] = (uint8_t)(snap.gx & 0xFF);
        report[14] = (uint8_t)((snap.gx >> 8) & 0xFF);
        report[15] = (uint8_t)(snap.gy & 0xFF);
        report[16] = (uint8_t)((snap.gy >> 8) & 0xFF);
        report[17] = (uint8_t)(snap.gz & 0xFF);
        report[18] = (uint8_t)((snap.gz >> 8) & 0xFF);

        /* DS4 Accel: X [19..20], Y [21..22], Z [23..24] */
        report[19] = (uint8_t)(snap.ax & 0xFF);
        report[20] = (uint8_t)((snap.ax >> 8) & 0xFF);
        report[21] = (uint8_t)(snap.ay & 0xFF);
        report[22] = (uint8_t)((snap.ay >> 8) & 0xFF);
        report[23] = (uint8_t)(snap.az & 0xFF);
        report[24] = (uint8_t)((snap.az >> 8) & 0xFF);

        if (rx_cnt == 0) {
            report[30] = 0x00;  /* No TX connected yet -> 0% on battery */
        } else {
            unsigned int bat_pct = SGB_FLAGS_BAT_PCT(snap.flags);
            if (bat_pct > 100U) {
                bat_pct = 100U;
            }
            unsigned int usb_chg = SGB_FLAGS_USB_CHG(snap.flags);
            uint8_t ds4_bat = (uint8_t)((bat_pct + 5U) / 10U); /* 0..10 (0%..100%) */
            if (usb_chg) {
                report[30] = (bat_pct >= 98U) ? 0x1B : (uint8_t)(0x10U | ds4_bat);
            } else {
                report[30] = ds4_bat;
            }
        }
        report[35] = 0x80;      /* Touchpad finger 1 inactive */
        report[39] = 0x80;      /* Touchpad finger 2 inactive */

        int err = hid_int_ep_write(hid_dev, report, sizeof(report), NULL);
        if (err != 0) {
            k_msleep(1);
            k_sem_give(&ep_ready_sem);
        }
    }
    return 0;
}
