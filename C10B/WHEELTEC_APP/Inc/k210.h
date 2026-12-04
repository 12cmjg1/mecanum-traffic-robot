#ifndef __K210_H
#define __K210_H

#include "main.h"

/* UART3 RX, 115200 8N1. Packed 15-byte camera frame, little endian:
 * CC | width:u16 | height:u16 | line_x:u16 | line_y:u16 |
 * line_area:u16 | sign_id:u8 | light_id:u8 | XOR:u8 | DD.
 * XOR covers bytes 0..12. 0 means no sign / no traffic light.
 */
#define K210_HEAD 0xCC
#define K210_END  0xDD

#pragma pack(1)
typedef struct {
    uint8_t Head;
    uint16_t Cam_W;
    uint16_t Cam_H;
    uint16_t cx;
    uint16_t cy;
    uint16_t size;
    uint8_t sign_id;
    uint8_t light_id;
    uint8_t BCCcheck;
    uint8_t End;
} K210_Recvmsg;
#pragma pack()

extern K210_Recvmsg k210;
uint8_t k210_data_callback(uint8_t recv);
unsigned char calculateBCC(const unsigned char *data, uint16_t length);

#endif
