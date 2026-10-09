#ifndef USER_B2B_H
#define USER_B2B_H

#include <stdint.h>

#define B2B_CMD_WRITE 0x01  /* 写入飞镖铁电参数。 */
#define B2B_CMD_READ  0x02  /* 读取飞镖铁电参数。 */
#define B2B_FRAME_SIZE 11  /* 帧头、命令、四个双字节参数、帧尾。 */

/* 固定协议：08 CMD Kp_L Kp_H Ki_L Ki_H Kd_L Kd_H AT_L AT_H 80。
 * 参数乘 100 后四舍五入，以无符号 16 位小端数发送，无 ADD、XOR。
 */
typedef struct {
    float Kp;
    float Ki;
    float Kd;
    float Accel_threshold;
} Dart_Para_t;

typedef enum {
    B2B_IDLE = 0,   /* 尚未读取。 */
    B2B_READING,    /* 等待读取结果。 */
    B2B_READY,      /* 读取成功，或写入后的回读校验成功。 */
    B2B_WRITING,    /* 等待写入应答。 */
    B2B_VERIFYING,  /* 写入后正在回读校验。 */
    B2B_ERROR      /* 超时、串口错误、无效帧或回读不一致。 */
} B2B_State;

/* OLED 读取状态；任务间复制和提交请求时使用短临界区。 */
typedef struct {
    B2B_State state;
    uint8_t dart_id;              /* 飞镖下标 0～3。 */
    uint8_t updated;              /* Darts 已更新，由 UI 取走后清零。 */
    uint8_t pending;              /* 待 B2B 任务处理的发送请求。 */
    volatile uint16_t rx_size;    /* 待解析帧长度，非零时回调不覆盖已保存的数据。 */
    volatile uint8_t rx_error;    /* 串口错误标志。 */
} B2B_Status;

extern B2B_Status B2B_Info;
extern Dart_Para_t Dart_Para;     /* 本次请求的参数快照，回读前不覆盖。 */

void B2B_Init(void);              /* 启动接收 DMA，调用前应已完成上一次接收。 */
void B2B_RxCallback(uint16_t size); /* 保存接收结果并重新启动 DMA。 */

/* 仅投递请求：返回 0 表示接受，1 表示忙或参数无效。读取时 params 传 NULL。 */
uint8_t B2B_Request(uint8_t dart_id, uint8_t command, const Dart_Para_t *params);
/* 比较四个参数的百分位，全部一致返回 1；不增加协议校验字节。 */
uint8_t B2B_CheckParams(const Dart_Para_t *expected, const Dart_Para_t *received);

#endif
