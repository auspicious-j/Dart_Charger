#include "USER_RC.h"
#include "usart.h"
#include "cmsis_os.h"


uint8_t usart1RxBuf[25];
FSi6_RC_t rcInfo_FS_i6 = {0};
int rc_true_flag;

extern DMA_HandleTypeDef hdma_usart1_rx;

void RC_Init()
{
	HAL_UARTEx_ReceiveToIdle_DMA(&huart1, usart1RxBuf, sizeof(usart1RxBuf));
	__HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
}

SwitchState SBUS_SwitchState(int16_t ch)
{
    if (ch > 1500)       return SWITCH_UP;
    else if (ch < 500) return SWITCH_DOWN;
    else                return SWITCH_MID;
}
float DeadZone(float x, float zone)
{
    if (x > -zone && x < zone)
        return 0.0f;
    return x;
}

void FSi6_ParseSBUS(uint8_t *buff, FSi6_RC_t *rc)
{
    if (buff == NULL || rc == NULL)
        return;
    if (buff[0] != 0x0F || buff[24] != 0x00)
        return;

    /* 解析 16 个 11 位通道 */
    rc->ch[0]  = ((buff[1]      | buff[2]  << 8) & 0x07FF);
    rc->ch[1]  = ((buff[2] >> 3 | buff[3]  << 5) & 0x07FF);
    rc->ch[2]  = ((buff[3] >> 6 | buff[4]  << 2 | buff[5] << 10) & 0x07FF);
    rc->ch[3]  = ((buff[5] >> 1 | buff[6]  << 7) & 0x07FF);
    rc->ch[4]  = ((buff[6] >> 4 | buff[7]  << 4) & 0x07FF);
    rc->ch[5]  = ((buff[7] >> 7 | buff[8]  << 1 | buff[9] << 9) & 0x07FF);
    rc->ch[6]  = ((buff[9] >> 2 | buff[10] << 6) & 0x07FF);
    rc->ch[7]  = ((buff[10] >> 5 | buff[11] << 3) & 0x07FF);

    rc->ch[8]  = ((buff[12]      | buff[13] << 8) & 0x07FF);
    rc->ch[9]  = ((buff[13] >> 3 | buff[14] << 5) & 0x07FF);
    rc->ch[10] = ((buff[14] >> 6 | buff[15] << 2 | buff[16] << 10) & 0x07FF);
    rc->ch[11] = ((buff[16] >> 1 | buff[17] << 7) & 0x07FF);
    rc->ch[12] = ((buff[17] >> 4 | buff[18] << 4) & 0x07FF);
    rc->ch[13] = ((buff[18] >> 7 | buff[19] << 1 | buff[20] << 9) & 0x07FF);
    rc->ch[14] = ((buff[20] >> 2 | buff[21] << 6) & 0x07FF);
    rc->ch[15] = ((buff[21] >> 5 | buff[22] << 3) & 0x07FF);

    /* 常用通道映射 */
    rc->ch1 = rc->ch[0];
    rc->ch2 = rc->ch[1];
    rc->ch3 = rc->ch[2];
    rc->ch4 = rc->ch[3];
    rc->ch5 = rc->ch[4];
    rc->ch6 = rc->ch[5];
    rc->ch7 = rc->ch[6];
    rc->ch8 = rc->ch[7];
    rc->ch9 = rc->ch[8];
    rc->ch10 = rc->ch[9];
    /* SBUS 状态标志 */
    rc->lost = (buff[23] & (1 << 2)) ? 1 : 0;
    rc->failsafe = (buff[23] & (1 << 3)) ? 1 : 0;
}

// 串口5空闲中断回调
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	if (huart == &huart1)
	{
		if (Size == sizeof(usart1RxBuf))
		{
			FSi6_ParseSBUS(usart1RxBuf, &rcInfo_FS_i6);
		}
		rc_true_flag = 0;
		HAL_UARTEx_ReceiveToIdle_DMA(&huart1, usart1RxBuf, sizeof(usart1RxBuf));
		__HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
	}
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != &huart1)
        return;

    HAL_UARTEx_ReceiveToIdle_DMA(
        &huart1,
        usart1RxBuf,
        sizeof(usart1RxBuf));

    __HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
}

// void Task_RC_Callback()
// {
// 	/**********锟斤拷锟斤拷锟斤拷锟斤拷锟斤拷锟?*********************/
// 	if (rcInfo_FS_i6.right == 2) 
// 	{
// 		STOPFLAG = 1;
// 		osThreadResume(ErrorTaskHandle); 
// 	}
// }

/************************freertos锟斤拷锟斤拷****************************/
void OS_RcCallback(void const *argument)
{

	for (;;)
	{
		rc_true_flag++;
		if (rc_true_flag >= 100)
		{
			HAL_UARTEx_ReceiveToIdle_DMA(&huart1, usart1RxBuf, sizeof(usart1RxBuf));
			__HAL_DMA_DISABLE_IT(&hdma_usart1_rx, DMA_IT_HT);
		}
		// Task_RC_Callback();
		osDelay(15);
	}
}
