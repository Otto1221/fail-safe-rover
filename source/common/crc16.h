/* crc16.h - CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, no reflection, no final XOR.
 * Check value: crc16_ccitt_false("123456789", 9) == 0x29B1.
 * Same algorithm as crc16() in tools/protocol.py. Pure C (host tests use it too). */
#ifndef CRC16_H
#define CRC16_H

#include <stdint.h>

#define CRC16_INIT 0xFFFFu

uint16_t crc16_update(uint16_t crc, uint8_t byte);                 /* add one byte */
uint16_t crc16_ccitt_false(const uint8_t *data, uint16_t len);     /* whole buffer */

#endif /* CRC16_H */
