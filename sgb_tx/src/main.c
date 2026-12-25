#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <zephyr/usb/usb_device.h>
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
#define LSM_OUTX_L_G    0x22 /* 12 bytes: Gx, Gy, Gz, Ax, Ay, Az (int16 LE) */

static const struct spi_dt_spec lsm_spi = SPI_DT_SPEC_GET(
    DT_NODELABEL(lsm6dsv),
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

    /* Accel = 1920 Hz High-Performance (0x0A), ±16g (CTRL8 = 0x03) */
    lsm_write_reg(LSM_CTRL1, 0x0A);
    lsm_write_reg(LSM_CTRL8, 0x03);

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
    cfg.selective_auto_ack = false;
    cfg.retransmit_count = 1;
    cfg.retransmit_delay = 250;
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

static volatile uint32_t tx_pkt_count = 0;
static volatile uint8_t lsm_who_am_i = 0;

/* Optional USB CDC 'dfu'/'status' listener thread so tracker can enter UF2 or report status via PuTTY */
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
                } else if (strcmp(buf, "status") == 0) {
                    char msg[128];
                    int len = snprintf(msg, sizeof(msg),
                        "tx=%u ok=%u fail=%u rf=%d err=%d clk=0x%x ch=%u who=0x%02x\r\n",
                        (unsigned int)tx_pkt_count,
                        (unsigned int)tx_ok_count,
                        (unsigned int)tx_fail_count,
                        (int)rf_init_err,
                        (int)last_tx_err,
                        (unsigned int)NRF_CLOCK->HFCLKSTAT,
                        (unsigned int)NRF_RADIO->FREQUENCY,
                        (unsigned int)lsm_who_am_i);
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
    usb_enable(NULL);

    /* ProMicro nRF52840 blue LED (P0.15) toggles every 256 TX packets */
    nrf_gpio_cfg_output(NRF_GPIO_PIN_MAP(0, 15));
    nrf_gpio_pin_clear(NRF_GPIO_PIN_MAP(0, 15));

    if (!spi_is_ready_dt(&lsm_spi)) {
        return -ENODEV;
    }

    /* Power on ProMicro/SuperMini EXT_VCC (P0.13 HIGH) and StackedSPI LSM6DSV rails (VCC=P0.17 HIGH, GND=P0.20 LOW, high-drive) */
    nrf_gpio_cfg_output(NRF_GPIO_PIN_MAP(0, 13));
    nrf_gpio_pin_set(NRF_GPIO_PIN_MAP(0, 13));

    nrf_gpio_cfg(NRF_GPIO_PIN_MAP(0, 17),
                 NRF_GPIO_PIN_DIR_OUTPUT,
                 NRF_GPIO_PIN_INPUT_DISCONNECT,
                 NRF_GPIO_PIN_NOPULL,
                 NRF_GPIO_PIN_H0H1,
                 NRF_GPIO_PIN_NOSENSE);
    nrf_gpio_pin_set(NRF_GPIO_PIN_MAP(0, 17));

    nrf_gpio_cfg(NRF_GPIO_PIN_MAP(0, 20),
                 NRF_GPIO_PIN_DIR_OUTPUT,
                 NRF_GPIO_PIN_INPUT_DISCONNECT,
                 NRF_GPIO_PIN_NOPULL,
                 NRF_GPIO_PIN_H0H1,
                 NRF_GPIO_PIN_NOSENSE);
    nrf_gpio_pin_clear(NRF_GPIO_PIN_MAP(0, 20));

    k_msleep(50);

    lsm_init_1920hz();
    uint8_t who = 0;
    if (lsm_read_regs(LSM_WHO_AM_I, &who, 1) == 0) {
        lsm_who_am_i = who;
    }
    rf_init_err = rf_init();

    /* 400 ms stationary gyro ZRO auto-calibration at boot */
    int32_t zro_sum[3] = {0, 0, 0};
    uint8_t raw[12];
    for (int i = 0; i < 400; i++) {
        if (lsm_read_regs(LSM_OUTX_L_G, raw, 12) == 0) {
            int16_t rx = (int16_t)(raw[0] | (raw[1] << 8));
            int16_t ry = (int16_t)(raw[2] | (raw[3] << 8));
            int16_t rz = (int16_t)(raw[4] | (raw[5] << 8));
            zro_sum[0] += rx;
            zro_sum[1] += ry;
            zro_sum[2] += rz;
        }
        k_msleep(1);
    }
    int16_t zro[3] = {
        (int16_t)(zro_sum[0] / 400),
        (int16_t)(zro_sum[1] / 400),
        (int16_t)(zro_sum[2] / 400),
    };

    struct esb_payload tx_payload = {
        .length = sizeof(struct sgb_rf_packet),
        .pipe = 0,
        .noack = false,
    };
    struct sgb_rf_packet pkt = {
        .magic = SGB_RF_MAGIC,
        .flags = 1,
    };

    const uint32_t period_cyc = k_us_to_cyc_near32(1000);
    uint32_t next_cyc = k_cycle_get_32();
    uint8_t seq = 0;

    while (1) {
        if (lsm_read_regs(LSM_OUTX_L_G, raw, 12) == 0) {
            /* Raw LSM6DSV: Gyro ±2000 dps (70 mdps/LSB), Accel ±16g (1/2048 g/LSB) */
            int32_t g0 = (int16_t)(raw[0] | (raw[1] << 8)) - zro[0];
            int32_t g1 = (int16_t)(raw[2] | (raw[3] << 8)) - zro[1];
            int32_t g2 = (int16_t)(raw[4] | (raw[5] << 8)) - zro[2];

            int32_t a0 = (int16_t)(raw[6]  | (raw[7]  << 8));
            int32_t a1 = (int16_t)(raw[8]  | (raw[9]  << 8));
            int32_t a2 = (int16_t)(raw[10] | (raw[11] << 8));

            /* Scale to DS4 units:
             * Gyro:  70 mdps/LSB * 16 LSB/(deg/s) * (32767/32000) = * 1147 / 1000
             * Accel: (1/2048 g/LSB) * 8192 LSB/g = * 4
             */
            int32_t gx = (g0 * 1147) / 1000;
            int32_t gy = (g1 * 1147) / 1000;
            int32_t gz = (g2 * 1147) / 1000;
            int32_t ax = a0 * 4;
            int32_t ay = a1 * 4;
            int32_t az = a2 * 4;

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
            pkt.seq = seq++;
            memcpy(tx_payload.data, &pkt, sizeof(pkt));
            int tx_err = esb_write_payload(&tx_payload);
            if (tx_err == -ENOBUFS) {
                esb_flush_tx();
                tx_err = esb_write_payload(&tx_payload);
            }
            last_tx_err = tx_err;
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
