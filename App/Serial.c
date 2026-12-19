#include "board_hal.h"
#include "disp/disp.h"
#include "uart_hal.h"
#include "wit_c_sdk.h"           // Device header

extern UART_HandleTypeDef huart1;

uint8_t Serial_TxPacket[9];      // 定义发送数据包数组，数据包格式：FF 01 02 03 04 05 06 07 08 09 FE
uint8_t Serial_RxPacket[9];      // 定义接收数据包数组,接受九个数据
uint8_t Serial_RxFlag;           // 定义接收数据包标志位
volatile uint32_t Serial_RxTick; // 最后一帧收完的时刻(HAL_GetTick 毫秒)
int code1[3] = {0, 0, 0};
int code2[3] = {0, 0, 0};

/**
 * 函    数：串口初始化
 * 参    数：无
 * 返 回 值：无
 */

void Serial_Init(void) {
    GPIO_InitTypeDef gpio = {0};
    /* 这里只做 Cube 的 MSP 没做对的两件事：PA10 上拉、开接收。*/
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin   = GPIO_PIN_9;
    gpio.Mode  = GPIO_MODE_AF_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    /* Original PA9 pull field was uninitialized. Make it deterministic. */
    gpio.Pull      = GPIO_NOPULL;
    gpio.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin  = GPIO_PIN_10;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &gpio);
    UART_HAL_ReceiveStart(&huart1);
}

/**
 * 函    数：串口发送一个字节
 * 参    数：Byte 要发送的一个字节
 * 返 回 值：无
 */
void Serial_SendByte(uint8_t Byte) {
    UART_HAL_WriteData(&huart1, Byte); // 将字节数据写入数据寄存器，写入后USART自动生成时序波形
    UART_HAL_WaitTxEmpty(&huart1);     // 等待发送完成
    /*下次写入数据寄存器会自动清除发送完成标志位，故此循环后，无需清除标志位*/
}

/**
 * 函    数：串口发送一个数组
 * 参    数：Array 要发送数组的首地址
 * 参    数：Length 要发送数组的长度
 * 返 回 值：无
 */
void Serial_SendArray(uint8_t* Array, uint16_t Length) {
    uint16_t i;
    for (i = 0; i < Length; i++)   // 遍历数组
    {
        Serial_SendByte(Array[i]); // 依次调用Serial_SendByte发送每个字节数据
    }
}

/**
 * 函    数：串口发送一个字符串
 * 参    数：String 要发送字符串的首地址
 * 返 回 值：无
 */
void Serial_SendString(char* String) {
    uint8_t i;
    for (i = 0; String[i] != '\0'; i++) // 遍历字符数组（字符串），遇到字符串结束标志位后停止
    {
        Serial_SendByte(String[i]);     // 依次调用Serial_SendByte发送每个字节数据
    }
}

/**
 * 函    数：串口发送数据包
 * 参    数：无
 * 返 回 值：无
 * 说    明：调用此函数后，Serial_TxPacket数组的内容将加上包头（FF）包尾（FE）后，作为数据包发送出去
 */
void Serial_SendPacket(void) {
    Serial_SendByte(0xFF);
    Serial_SendArray(Serial_TxPacket, 7);
    Serial_SendByte(0xFE);
}

/**
 * 函    数：获取串口接收数据包标志位
 * 参    数：无
 * 返 回 值：串口接收数据包标志位，范围：0~1，接收到数据包后，标志位置1，读取后标志位自动清零
 */
uint8_t Serial_GetRxFlag(void) {
    if (Serial_RxFlag == 1) // 如果标志位为1
    {
        Serial_RxFlag = 0;
        return 1;           // 则返回1，并自动清零标志位
    }
    return 0;               // 如果标志位为0，则返回0
}

static uint8_t RxState = 0; // 定义表示当前状态机状态的静态变量

void set_Rxstate(uint8_t i) { RxState = i; }

/**
 * 函    数：USART1中断函数
 * 参    数：无
 * 返 回 值：无
 * 注意事项：此函数为中断函数，无需调用，中断触发后自动执行
 *           函数名为预留的指定名称，可以从启动文件复制
 *           请确保函数名正确，不能有任何差异，否则中断函数将不能进入
 */

static void Serial_RxByte(uint8_t RxData) {
    static uint8_t pRxPacket = 0;
    /*使用状态机的思路，依次处理数据包的不同部分*/

    /*当前状态为0，接收数据包包头*/
    if (RxState == 0) {
        if (RxData == 0xFF) // 如果数据确实是包头
        {
            RxState   = 1;  // 置下一个状态
            pRxPacket = 0;  // 数据包的位置归零
        }
    }
    /*当前状态为1，接收数据包数据*/
    else if (RxState == 1) {
        Serial_RxPacket[pRxPacket] = RxData; // 将数据存入数据包数组的指定位置
        pRxPacket++;                         // 数据包的位置自增
        if (pRxPacket >= 9)                  // 如果收够9个数据
        {
            RxState = 2;                     // 置下一个状态
        }
    }
    /*当前状态为2，接收数据包包尾*/
    else if (RxState == 2) {
        if (RxData == 0xFE)    // 如果数据确实是包尾部
        {
            RxState       = 0; // 状态归0
            Serial_RxFlag = 1; // 接收数据包标志位置1，成功接收一个数据包
            Serial_RxTick = HAL_GetTick();
        }
    }
}

/* One receive buffer per peripheral; HAL alone reads the receive register. */
static uint8_t uart1_rx_byte, uart2_rx_byte;

void UART_HAL_Configure(UART_HandleTypeDef* huart, USART_TypeDef* instance, uint32_t baud) {
    if (huart->Instance != 0) {
        (void)HAL_UART_AbortReceive(huart);
    }
    huart->Instance          = instance;
    huart->Init.BaudRate     = baud;
    huart->Init.WordLength   = UART_WORDLENGTH_8B;
    huart->Init.StopBits     = UART_STOPBITS_1;
    huart->Init.Parity       = UART_PARITY_NONE;
    huart->Init.Mode         = UART_MODE_TX_RX;
    huart->Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart->Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(huart) != HAL_OK) {
        Error_Handler();
    }
}

void UART_HAL_ReceiveStart(UART_HandleTypeDef* huart) {
    uint8_t* buffer = 0;
    if (huart->Instance == USART1)
        buffer = &uart1_rx_byte;
    else if (huart->Instance == USART2)
        buffer = &uart2_rx_byte;
    if (buffer != 0 && huart->RxState == HAL_UART_STATE_READY) {
        if (HAL_UART_Receive_IT(huart, buffer, 1) != HAL_OK) {
            Error_Handler();
        }
    }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef* huart) {
    uint8_t byte;
    if (huart->Instance == USART1) {
        byte = uart1_rx_byte;
        UART_HAL_ReceiveStart(huart);
        Serial_RxByte(byte);
    } else if (huart->Instance == USART2) {
        byte = uart2_rx_byte;
        /* HAL 的单字节接收完成后会关闭 RXNE，必须逐字节重新挂接。 */
        UART_HAL_ReceiveStart(huart);
        WitSerialDataIn(byte);
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart) {
    if (huart->Instance == USART6) {
        disp_complete_uart_error(huart->ErrorCode);
        return;
    }
    /* 原实现靠 UART_HAL_IRQHandler 的收尾重开；改成回调里自己重开，
     * 否则一次 ORE 就永久停收。 */
    __HAL_UART_CLEAR_OREFLAG(huart);
    UART_HAL_ReceiveStart(huart);
}

void UART_HAL_IRQHandler(UART_HandleTypeDef* huart) {
    HAL_UART_IRQHandler(huart);
    UART_HAL_ReceiveStart(huart);
}
