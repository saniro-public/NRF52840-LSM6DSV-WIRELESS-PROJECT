#ifndef SGB_RF_PROTOCOL_H
#define SGB_RF_PROTOCOL_H

#include <stdint.h>

#define SGB_RF_MAGIC        0x5A
#define SGB_RF_CHANNEL      82   /* 2482 MHz (above Wi-Fi ch 11 and BLE ch 39 for minimal interference) */

/* Standard 5-byte Nordic ESB pipe 0 address */
#define SGB_RF_BASE_ADDR_0  { 0xE7, 0xE7, 0xE7, 0xE7 }
#define SGB_RF_BASE_ADDR_1  { 0xC2, 0xC2, 0xC2, 0xC2 }
#define SGB_RF_PREFIXES     { 0xE7, 0xC2, 0xC3, 0xC4, 0xC5, 0xC6, 0xC7, 0xC8 }

/* Compact 16-byte RF payload (~120 us air time at 2 Mbps GFSK) */
struct __attribute__((packed)) sgb_rf_packet {
    uint8_t  magic;     /* SGB_RF_MAGIC */
    uint8_t  seq;       /* Rolling 8-bit sample counter */
    int16_t  gx;        /* DS4-scaled Pitch (16 LSB / deg/s) */
    int16_t  gy;        /* DS4-scaled Yaw   (16 LSB / deg/s) */
    int16_t  gz;        /* DS4-scaled Roll  (16 LSB / deg/s) */
    int16_t  ax;        /* DS4-scaled Accel X (8192 LSB / g) */
    int16_t  ay;        /* DS4-scaled Accel Y (8192 LSB / g) */
    int16_t  az;        /* DS4-scaled Accel Z (8192 LSB / g) */
    uint16_t flags;     /* Bit 0: calibrated */
};

#endif /* SGB_RF_PROTOCOL_H */
