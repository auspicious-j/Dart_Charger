#ifndef _USER_RC_H_
#define _USER_RC_H_
#include "stdint.h"
#include "usart.h"
#include "main.h"
#include "stdbool.h"
#include <stdint.h>

/* FlySky FS-i6 SBUS/IBUS receiver data. Channels keep the original
 * 11-bit receiver values (typically about 172..1811). */
typedef struct
{
    /* 摇杆通道 */
    int16_t ch1;
    int16_t ch2;
    int16_t ch3;
    int16_t ch4;

    /* 旋钮通道 */
    int16_t ch5;
    int16_t ch6;

    /* 开关通道 */
    int16_t ch7;
    int16_t ch8;
    int16_t ch9;
    int16_t ch10;

    /* 原始通道数组 */
    int16_t ch[16];

    /* 接收状态 */
    uint8_t lost;
    uint8_t failsafe;
} FSi6_RC_t;

typedef enum
{
    SWITCH_UP = 1,
    SWITCH_MID = 3,
    SWITCH_DOWN = 2
} SwitchState;

void RC_Init(void);

extern uint8_t usart1RxBuf[25]; // ����5������
extern FSi6_RC_t rcInfo_FS_i6;

#endif
