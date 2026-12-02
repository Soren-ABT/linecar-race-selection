#ifdef LINECAR_MSPM0
#include "MspBoard.h"
#else
#include "stm32f10x.h"                  // Device header
#endif
#include "Serial.h"
#include <string.h>

/*====================== 接收环形缓冲 ======================*/
/*
 * 旧版是靠主循环轮询 USART_FLAG_RXNE 收字节的。
 * 但主循环发遥测时是忙等 TXE 的（一帧约 1.5ms），这期间进来的字节
 * 会因为在 USART 里只有 1 级缓冲而丢掉 —— 表现为"命令时灵时不灵"。
 * 改成 RXNE 中断 + 环形缓冲后，无论主循环在干什么都不会丢字节。
 */
#define RX_RING_SIZE	64						//必须是 2 的幂
static volatile uint8_t RxRing[RX_RING_SIZE];
static volatile uint8_t RxHead;				//中断里写
static volatile uint8_t RxTail;				//主循环里读

static char    LineBuf[40];					//拼行用
static uint8_t LineLen;
/*==========================================================*/

/**
  * 函    数：串口初始化
  * 参    数：无
  * 返 回 值：无
  * 说    明：USART1，PA9=TX，PA10=RX，115200-8-N-1
  *           注意：PA9 是单片机的 TX，要接 USB 转串口的 RX，交叉接
  */
void Serial_Init(void)
{
#ifdef LINECAR_MSPM0
    RxHead = RxTail = LineLen = 0u;
    MspSerial_Init();
#else
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	USART_InitTypeDef USART_InitStructure;
	USART_InitStructure.USART_BaudRate = 115200;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_Init(USART1, &USART_InitStructure);
	
	RxHead = 0;
	RxTail = 0;
	LineLen = 0;
	
	/*开接收中断：抢占优先级 0（最高），一个字节都不许丢*/
	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
	
	NVIC_InitTypeDef NVIC_InitStructure;
	NVIC_InitStructure.NVIC_IRQChannel = USART1_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);
	
	USART_Cmd(USART1, ENABLE);
#endif
}

/**
  * 函    数：USART1 中断服务函数
  * 说    明：只做一件事——把收到的字节塞进环形缓冲，越短越好
  */
static void QueueRxByte(uint8_t Byte)
{
    uint8_t Next = (uint8_t)((RxHead + 1u) & (RX_RING_SIZE - 1u));
    if (Next != RxTail)
    {
        RxRing[RxHead] = Byte;
        RxHead = Next;
    }
}

#ifdef LINECAR_MSPM0
void UART1_IRQHandler(void)
{
    DL_UART_Main_clearInterruptStatus(UART1, DL_UART_MAIN_INTERRUPT_RX);
    while (!DL_UART_Main_isRXFIFOEmpty(UART1))
        QueueRxByte(DL_UART_Main_receiveData(UART1));
}

void Serial_SendByte(uint8_t Byte)
{
    DL_UART_Main_transmitDataBlocking(UART1, Byte);
}
#else
void USART1_IRQHandler(void)
{
	if (USART_GetITStatus(USART1, USART_IT_RXNE) == SET)
	{
		QueueRxByte((uint8_t)USART_ReceiveData(USART1));
	}
}

void Serial_SendByte(uint8_t Byte)
{
	USART_SendData(USART1, Byte);
	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
}
#endif

void Serial_SendString(char *String)
{
	uint16_t i;
	for (i = 0; String[i] != '\0'; i++)
	{
		Serial_SendByte((uint8_t)String[i]);
	}
}

/**
  * 函    数：发送一个有符号整数（十进制）
  */
void Serial_SendNumber(int32_t Number)
{
	char Buf[12];
	int8_t i = 0;
	uint8_t Neg = 0;
	uint32_t n;
	
	if (Number < 0) { Neg = 1; n = 0u - (uint32_t)Number; }
	else            { n = (uint32_t)Number; }
	
	do
	{
		Buf[i++] = (char)('0' + (n % 10));
		n /= 10;
	} while (n > 0);
	
	if (Neg) Serial_SendByte('-');
	while (i > 0) Serial_SendByte((uint8_t)Buf[--i]);
}

/**
  * 函    数：发送一个 float，保留 1 位小数
  * 说    明：不依赖 printf，省 Flash，也不会因为没开 MicroLIB 而卡死
  */
void Serial_SendFloat1(float Value)
{
	int32_t v;
	uint8_t Neg;
	
	/*先把符号单独拿出来，再对绝对值取整。
	   原先是 v<0 时直接 v%10 再取反，|Value|<1 会把负号丢掉（-0.4 打成 0.4）*/
	Neg = (Value < 0.0f) ? 1 : 0;
	if (Neg) v = (int32_t)(-Value * 10.0f + 0.5f);
	else     v = (int32_t)(Value * 10.0f + 0.5f);
	
	if (Neg) Serial_SendByte('-');
	Serial_SendNumber(v / 10);
	Serial_SendByte('.');
	Serial_SendByte((uint8_t)('0' + (v % 10)));
}

/**
  * 函    数：非阻塞读取一行（以 \r 或 \n 结尾）
  * 参    数：Line 输出缓冲区；Size 缓冲区大小
  * 返 回 值：1 表示取到完整一行，0 表示还没有
  * 说    明：数据来自中断填好的环形缓冲，主循环怎么忙都不会丢
  */
uint8_t Serial_GetLine(char *Line, uint8_t Size)
{
	while (RxTail != RxHead)
	{
		char ch = (char)RxRing[RxTail];
		RxTail = (uint8_t)((RxTail + 1) & (RX_RING_SIZE - 1));
		
		if (ch == '\r' || ch == '\n')
		{
			if (LineLen == 0) continue;					//空行，跳过
			LineBuf[LineLen] = '\0';
			LineLen = 0;
			
			strncpy(Line, LineBuf, (size_t)(Size - 1));
			Line[Size - 1] = '\0';
			return 1;
		}
		
		if (LineLen < sizeof(LineBuf) - 1) LineBuf[LineLen++] = ch;
		else LineLen = 0;								//太长，丢掉这一行重来
	}
	
	return 0;
}
