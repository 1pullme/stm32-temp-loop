#include "modbus_rtu.h"

/* ---------------------------------------------------------------- CRC16 */

uint16_t mb_crc16(const uint8_t* data, uint16_t len) {
    uint16_t crc = 0xFFFF;
    for (uint16_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; ++bit) {
            if (crc & 0x0001) {
                crc = (uint16_t)((crc >> 1) ^ 0xA001);
            } else {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/* ---------------------------------------------------------------- helpers */

static void put_u16(uint8_t* p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFF);
}

static uint16_t get_u16(const uint8_t* p) {
    return (uint16_t)((p[0] << 8) | p[1]);
}

static void append_crc(mb_t* mb) {
    uint16_t crc = mb_crc16(mb->tx, mb->tx_len);
    mb->tx[mb->tx_len++] = (uint8_t)(crc & 0xFF);
    mb->tx[mb->tx_len++] = (uint8_t)(crc >> 8);
}

static void build_exception(mb_t* mb, uint8_t func, uint8_t code) {
    mb->tx_len = 0;
    mb->tx[mb->tx_len++] = mb->addr;
    mb->tx[mb->tx_len++] = (uint8_t)(func | 0x80);
    mb->tx[mb->tx_len++] = code;
    append_crc(mb);
}

/* ---------------------------------------------------------------- protocol */

static uint16_t process_frame(mb_t* mb) {
    const uint8_t* f = mb->rx;
    const uint16_t len = mb->rx_len;

    if (len < 4) return 0;                       /* too short to be valid */

    /* CRC check (low byte first on the wire) */
    uint16_t crc_rx = (uint16_t)(f[len - 2] | (f[len - 1] << 8));
    if (crc_rx != mb_crc16(f, (uint16_t)(len - 2))) return 0;   /* drop silently */

    if (f[0] != mb->addr) return 0;              /* not for us */

    const uint8_t func = f[1];

    switch (func) {
    case 0x03: {                                 /* read holding registers */
        if (len != 8) return 0;
        uint16_t start = get_u16(&f[2]);
        uint16_t count = get_u16(&f[4]);
        if (count == 0 || count > 125) {
            build_exception(mb, func, MB_EX_ILLEGAL_VALUE);
            return mb->tx_len;
        }
        if ((uint32_t)start + count > MB_REG_COUNT) {
            build_exception(mb, func, MB_EX_ILLEGAL_ADDRESS);
            return mb->tx_len;
        }
        mb->tx_len = 0;
        mb->tx[mb->tx_len++] = mb->addr;
        mb->tx[mb->tx_len++] = func;
        mb->tx[mb->tx_len++] = (uint8_t)(count * 2);
        for (uint16_t i = 0; i < count; ++i) {
            put_u16(&mb->tx[mb->tx_len], mb->regs[start + i]);
            mb->tx_len += 2;
        }
        append_crc(mb);
        return mb->tx_len;
    }

    case 0x06: {                                 /* write single register */
        if (len != 8) return 0;
        uint16_t addr = get_u16(&f[2]);
        uint16_t value = get_u16(&f[4]);
        if (addr >= MB_REG_COUNT) {
            build_exception(mb, func, MB_EX_ILLEGAL_ADDRESS);
            return mb->tx_len;
        }
        mb->regs[addr] = value;
        /* normal response echoes the request */
        for (uint8_t i = 0; i < 6; ++i) mb->tx[i] = f[i];
        mb->tx_len = 6;
        append_crc(mb);
        return mb->tx_len;
    }

    case 0x10: {                                 /* write multiple registers */
        if (len < 9) return 0;
        uint16_t start = get_u16(&f[2]);
        uint16_t count = get_u16(&f[4]);
        uint8_t byte_count = f[6];
        if (count == 0 || count > 123 || byte_count != count * 2) {
            build_exception(mb, func, MB_EX_ILLEGAL_VALUE);
            return mb->tx_len;
        }
        if ((uint32_t)start + count > MB_REG_COUNT) {
            build_exception(mb, func, MB_EX_ILLEGAL_ADDRESS);
            return mb->tx_len;
        }
        if (len != (uint16_t)(9 + byte_count)) return 0;
        for (uint16_t i = 0; i < count; ++i) {
            mb->regs[start + i] = get_u16(&f[7 + i * 2]);
        }
        mb->tx_len = 0;
        mb->tx[mb->tx_len++] = mb->addr;
        mb->tx[mb->tx_len++] = func;
        put_u16(&mb->tx[mb->tx_len], start);
        mb->tx_len += 2;
        put_u16(&mb->tx[mb->tx_len], count);
        mb->tx_len += 2;
        append_crc(mb);
        return mb->tx_len;
    }

    default:
        build_exception(mb, func, MB_EX_ILLEGAL_FUNCTION);
        return mb->tx_len;
    }
}

/* ---------------------------------------------------------------- public */

void mb_init(mb_t* mb, uint8_t addr) {
    uint8_t* p = (uint8_t*)mb;
    for (uint16_t i = 0; i < sizeof(*mb); ++i) p[i] = 0;
    mb->addr = addr;
}

void mb_feed(mb_t* mb, uint8_t byte, uint32_t now_ms) {
    if (mb->rx_len >= MB_MAX_FRAME) mb->rx_len = 0;   /* overflow -> resync */
    mb->rx[mb->rx_len++] = byte;
    mb->last_byte_ms = now_ms;
}

uint16_t mb_poll(mb_t* mb, uint32_t now_ms) {
    if (mb->rx_len == 0) return 0;
    if ((uint32_t)(now_ms - mb->last_byte_ms) < MB_FRAME_GAP_MS) return 0;

    mb->tx_len = 0;
    uint16_t n = process_frame(mb);
    if (n == 0) {
        mb->tx_len = 0;
    }
    mb->rx_len = 0;
    return n;
}
