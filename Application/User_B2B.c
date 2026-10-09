#include "User_B2B.h"
#include "dart_charger.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "task.h"
#include "usart.h"
#include <string.h>
#include "bsp_can.h"

#define B2B_TIMEOUT_MS 500       /* 每次发送和等待应答的总超时。 */
#define B2B_ADDRESS_DELAY_MS 2   /* 切换 UART 片选后的稳定时间。 */
#define B2B_PARAM_MAX 20.0f      /* 四个参数允许的最大值，最小值为零。 */
#define B2B_PARAM_SCALE 100.0f  /* 协议精度为两位小数。 */

uint8_t usart3RxBuf[256];
static uint8_t usart3RxFrame[B2B_FRAME_SIZE]; /* 保存待解析帧，避免重启 DMA 后被覆盖。 */
uint8_t usart3TxBuf[B2B_FRAME_SIZE];
uint8_t Receive_CMD;
uint8_t Transmit_CMD;
Dart_Para_t Dart_Para = {0};     /* 待发送参数，只有确认回读后才写入 Darts。 */
B2B_Status B2B_Info = {0};      /* 通信任务和 OLED 使用的状态。 */

static uint8_t Dart_Para_IsValid(const Dart_Para_t *params)
{
    /* 范围比较也会拒绝 NaN 和 Inf，转换成整数前必须检查。 */
    return params != NULL &&
           params->Kp >= 0.0f && params->Kp <= B2B_PARAM_MAX &&
           params->Ki >= 0.0f && params->Ki <= B2B_PARAM_MAX &&
           params->Kd >= 0.0f && params->Kd <= B2B_PARAM_MAX &&
           params->Accel_threshold >= 0.0f &&
           params->Accel_threshold <= B2B_PARAM_MAX;
}

uint8_t B2B_CheckParams(const Dart_Para_t *expected, const Dart_Para_t *received)
{
    if (!Dart_Para_IsValid(expected) || !Dart_Para_IsValid(received)) return 0;
    /* 按实际发送的整数比较，避免浮点误差造成误判。 */
    return (uint16_t)(expected->Kp * B2B_PARAM_SCALE + 0.5f) ==
           (uint16_t)(received->Kp * B2B_PARAM_SCALE + 0.5f) &&
           (uint16_t)(expected->Ki * B2B_PARAM_SCALE + 0.5f) ==
           (uint16_t)(received->Ki * B2B_PARAM_SCALE + 0.5f) &&
           (uint16_t)(expected->Kd * B2B_PARAM_SCALE + 0.5f) ==
           (uint16_t)(received->Kd * B2B_PARAM_SCALE + 0.5f) &&
           (uint16_t)(expected->Accel_threshold * B2B_PARAM_SCALE + 0.5f) ==
           (uint16_t)(received->Accel_threshold * B2B_PARAM_SCALE + 0.5f);
}

uint8_t B2B_Request(uint8_t dart_id, uint8_t command, const Dart_Para_t *params)
{
    if (dart_id >= DART_COUNT ||
        (command != B2B_CMD_READ && command != B2B_CMD_WRITE) ||
        (command == B2B_CMD_WRITE && !Dart_Para_IsValid(params))) return 1;

    taskENTER_CRITICAL();
    if (B2B_Info.state == B2B_READING || B2B_Info.state == B2B_WRITING ||
        B2B_Info.state == B2B_VERIFYING) {
        taskEXIT_CRITICAL();
        return 1;
    }
    if (command == B2B_CMD_WRITE) Dart_Para = *params;
    Transmit_CMD = command;
    B2B_Info.dart_id = dart_id;
    B2B_Info.updated = 0;
    B2B_Info.state = command == B2B_CMD_READ ? B2B_READING : B2B_WRITING;
    B2B_Info.pending = 1;
    taskEXIT_CRITICAL();
    return 0;
}

/* 初始化时启动接收，每次接收完成后由回调再次调用。 */
void B2B_Init(void)
{
    HAL_GPIO_WritePin(USART_EN_GPIO_Port, USART_EN_Pin, GPIO_PIN_SET);
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart3, usart3RxBuf,
                                   sizeof(usart3RxBuf)) == HAL_OK) {
        __HAL_DMA_DISABLE_IT(huart3.hdmarx, DMA_IT_HT);
    } else {
        B2B_Info.rx_error = 1;
    }
}

/* 普通 DMA 模式下，空闲或接收完成时先保存数据，再重启接收。 */
void B2B_RxCallback(uint16_t size)
{
    if (HAL_UARTEx_GetRxEventType(&huart3) == HAL_UART_RXEVENT_HT) return;
    if (B2B_Info.rx_size == 0 && size != 0) {
        if (size == B2B_FRAME_SIZE) {
            memcpy(usart3RxFrame, usart3RxBuf, B2B_FRAME_SIZE);
        }
        B2B_Info.rx_size = size;
    }
    B2B_Init();
}

/* 仅由 B2B 任务发送；接收 DMA 持续工作，不在这里停止或重启。 */
static uint8_t B2B_Transmit(void)
{
    uint16_t values[4] = {0};

    if (Transmit_CMD == B2B_CMD_WRITE) {
        values[0] = (uint16_t)(Dart_Para.Kp * B2B_PARAM_SCALE + 0.5f);
        values[1] = (uint16_t)(Dart_Para.Ki * B2B_PARAM_SCALE + 0.5f);
        values[2] = (uint16_t)(Dart_Para.Kd * B2B_PARAM_SCALE + 0.5f);
        values[3] = (uint16_t)(Dart_Para.Accel_threshold * B2B_PARAM_SCALE + 0.5f);
    }
    usart3TxBuf[0] = 0x08;
    usart3TxBuf[1] = Transmit_CMD;
    for (uint8_t i = 0; i < 4; ++i) {
        usart3TxBuf[2 + i * 2] = (uint8_t)values[i];
        usart3TxBuf[3 + i * 2] = (uint8_t)(values[i] >> 8);
    }
    usart3TxBuf[10] = 0x80;
    /* 清除上一帧标志，新的应答保存到独立缓冲区。 */
    taskENTER_CRITICAL();
    B2B_Info.rx_size = 0;
    B2B_Info.rx_error = 0;
    taskEXIT_CRITICAL();
    if (huart3.RxState != HAL_UART_STATE_BUSY_RX) return 0;
    return HAL_UART_Transmit_DMA(&huart3, usart3TxBuf, sizeof(usart3TxBuf)) == HAL_OK;
}

/* 在任务中等待并解析一帧；中断中不解析参数，也不发送下一帧。 */
static uint8_t B2B_Receive(Dart_Para_t *params)
{
    uint32_t started = HAL_GetTick();

    while (B2B_Info.rx_size == 0 || huart3.gState != HAL_UART_STATE_READY) {
        if (B2B_Info.rx_error || HAL_GetTick() - started >= B2B_TIMEOUT_MS) return 0;
        osDelay(1);
    }
    if (B2B_Info.rx_error || B2B_Info.rx_size != B2B_FRAME_SIZE ||
        usart3RxFrame[0] != 0x08 || usart3RxFrame[10] != 0x80) return 0;
    Receive_CMD = usart3RxFrame[1];
    if (Receive_CMD != Transmit_CMD) return 0;
    /* 写入应答只确认命令，参数是否正确必须再次读取铁电验证。 */
    if (Receive_CMD == B2B_CMD_WRITE) return 1;

    params->Kp = ((uint16_t)usart3RxFrame[2] | ((uint16_t)usart3RxFrame[3] << 8)) / B2B_PARAM_SCALE;
    params->Ki = ((uint16_t)usart3RxFrame[4] | ((uint16_t)usart3RxFrame[5] << 8)) / B2B_PARAM_SCALE;
    params->Kd = ((uint16_t)usart3RxFrame[6] | ((uint16_t)usart3RxFrame[7] << 8)) / B2B_PARAM_SCALE;
    params->Accel_threshold = ((uint16_t)usart3RxFrame[8] | ((uint16_t)usart3RxFrame[9] << 8)) / B2B_PARAM_SCALE;
    return Dart_Para_IsValid(params);
}

/* 处理一次通信请求：发送、接收、回读校验，最后同步参数和 OLED 状态。
 * 仅由 B2B 任务调用，无请求时立即返回。
 */
static void B2B_Process(void)
{
    Dart_Para_t received;
    uint8_t pending;
    uint8_t success;
    uint8_t writing;

    /* 串口错误或重启失败时，由任务补启动接收，避免在错误中断里反复重试。 */
    if (huart3.RxState == HAL_UART_STATE_READY) B2B_Init();
    taskENTER_CRITICAL();
    pending = B2B_Info.pending;
    B2B_Info.pending = 0;
    taskEXIT_CRITICAL();
    if (!pending) return;

    writing = Transmit_CMD == B2B_CMD_WRITE;
    success = DartCharger_SelectUart(B2B_Info.dart_id) == 0;
    osDelay(B2B_ADDRESS_DELAY_MS);
    if (success) success = B2B_Transmit() && B2B_Receive(&received);
    if (success && writing) {
        /* 写入应答 → 重新读取 → 独立函数校验，期望值一直保留在 Dart_Para。 */
        B2B_Info.state = B2B_VERIFYING;
        Transmit_CMD = B2B_CMD_READ;
        success = B2B_Transmit() && B2B_Receive(&received);
        if (success) success = B2B_CheckParams(&Dart_Para, &received);
    }
    /* 只结束发送，接收 DMA 继续等待下一帧。 */
    (void)HAL_UART_AbortTransmit(&huart3);
    taskENTER_CRITICAL();
    if (success) {
        Dart *dart = &Darts[B2B_Info.dart_id];
        dart->pid_kp = received.Kp;
        dart->pid_ki = received.Ki;
        dart->pid_kd = received.Kd;
        dart->accel_threshold = received.Accel_threshold;
        Dart_Para = received;
        B2B_Info.updated = 1;
    }
    B2B_Info.state = success ? B2B_READY : B2B_ERROR;
    taskEXIT_CRITICAL();
}

int16_t teeeeeest = 12;

void OS_B2BCallback(void const *argument)
{
    (void)argument;
    B2B_Init();
    for (;;) {
        B2B_Process();
        CAN_cmd_gimbal(teeeeeest, teeeeeest, teeeeeest, teeeeeest);
        osDelay(1);
    }
}
