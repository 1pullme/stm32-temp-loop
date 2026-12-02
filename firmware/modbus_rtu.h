/**
 * @file  modbus_rtu.h
 * @brief Minimal Modbus RTU slave (function codes 0x03 / 0x06 / 0x10).
 *
 * Hardware independent: the caller feeds received bytes together with a
 * millisecond timestamp, and polls for a finished frame. This keeps the
 * protocol layer testable on a PC (see tests/test_modbus.c).
 */
#ifndef MODBUS_RTU_H
#define MODBUS_RTU_H

#include <stdint.h>

#define MB_REG_COUNT     16
#define MB_MAX_FRAME     256
#define MB_FRAME_GAP_MS  5      /* 3.5 char times at 115200 is ~0.3 ms; 5 ms is safe */

/* Exception codes */
#define MB_EX_ILLEGAL_FUNCTION  0x01
#define MB_EX_ILLEGAL_ADDRESS   0x02
#define MB_EX_ILLEGAL_VALUE     0x03

typedef struct {
    uint8_t  addr;                  /* slave address, 1..247 */
    uint16_t regs[MB_REG_COUNT];    /* holding registers 0x0000.. */
    uint8_t  rx[MB_MAX_FRAME];
    uint16_t rx_len;
    uint32_t last_byte_ms;
    uint8_t  tx[MB_MAX_FRAME];
    uint16_t tx_len;
} mb_t;

void     mb_init(mb_t* mb, uint8_t addr);
void     mb_feed(mb_t* mb, uint8_t byte, uint32_t now_ms);
/* Returns the number of bytes in mb->tx when a response is ready, else 0. */
uint16_t mb_poll(mb_t* mb, uint32_t now_ms);
uint16_t mb_crc16(const uint8_t* data, uint16_t len);

#endif /* MODBUS_RTU_H */
