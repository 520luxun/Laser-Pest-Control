//硬件驱动
#include "usart.h"

//C库
#include <stdarg.h>
#include <string.h>
#include <stdio.h>

char RxDataArr[100];
uint8_t RxFlag;

/*
************************************************************
*	函数名称：	Usart1_Init
*
*	函数功能：	串口1初始化
*
*	入口参数：	baud：设定的波特率
*
*	返回参数：	无
*
*	说明：		TX-PA9		RX-PA10
************************************************************
*/
void Usart1_Init(unsigned int baud)
{

	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef Usart_InitStructure;
	NVIC_InitTypeDef Nvic_InitStructure;
	
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);
	
	//PA9	TXD
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;  
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;  
	GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;	
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_USART1);
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	//PA10	RXD
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	Usart_InitStructure.USART_BaudRate = baud;
	Usart_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;		//无硬件流控
	Usart_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;						//接收和发送
	Usart_InitStructure.USART_Parity = USART_Parity_No;									//无校验
	Usart_InitStructure.USART_StopBits = USART_StopBits_1;								//1位停止位
	Usart_InitStructure.USART_WordLength = USART_WordLength_8b;							//8位数据位
	USART_Init(USART1, &Usart_InitStructure);
	
	USART_Cmd(USART1, ENABLE);														//使能串口
	
	USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);									//使能接收中断
	
	Nvic_InitStructure.NVIC_IRQChannel = USART1_IRQn;
	Nvic_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	Nvic_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
	Nvic_InitStructure.NVIC_IRQChannelSubPriority = 2;
	NVIC_Init(&Nvic_InitStructure);

}

/*
************************************************************
*	函数名称：	Usart2_Init
*
*	函数功能：	串口2初始化
*
*	入口参数：	baud：设定的波特率
*
*	返回参数：	无
*
*	说明：		TX-PA2		RX-PA3
************************************************************
*/
void Usart2_Init(unsigned int baud)
{

	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef Usart_InitStructure;
	NVIC_InitTypeDef Nvic_InitStructure;
	
	RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);
	
	//PA2	TXD
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_AF;  
	GPIO_InitStructure.GPIO_OType = GPIO_OType_PP;  
	GPIO_InitStructure.GPIO_PuPd  = GPIO_PuPd_UP;	
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_2;
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource2, GPIO_AF_USART2);
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	//PA3	RXD
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF;
	GPIO_InitStructure.GPIO_PuPd = GPIO_PuPd_UP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_3;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_PinAFConfig(GPIOA, GPIO_PinSource3, GPIO_AF_USART2);  // 确保复用功能映射
	GPIO_Init(GPIOA, &GPIO_InitStructure);
	
	Usart_InitStructure.USART_BaudRate = baud;
	Usart_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;		//无硬件流控
	Usart_InitStructure.USART_Mode = USART_Mode_Rx | USART_Mode_Tx;						//接收和发送
	Usart_InitStructure.USART_Parity = USART_Parity_No;									//无校验
	Usart_InitStructure.USART_StopBits = USART_StopBits_1;								//1位停止位
	Usart_InitStructure.USART_WordLength = USART_WordLength_8b;							//8位数据位
	USART_Init(USART2, &Usart_InitStructure);
	
	USART_Cmd(USART2, ENABLE);														//使能串口
	
	USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);									//使能接收中断
	
	Nvic_InitStructure.NVIC_IRQChannel = USART2_IRQn;
	Nvic_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	Nvic_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
	Nvic_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_Init(&Nvic_InitStructure);

}

int fputc(int ch, FILE *f){
	USART_SendData(USART1, (unsigned char)ch);
	while(!(USART1->SR & USART_FLAG_TXE));
	return (ch);
}

/*
************************************************************
*	函数名称：	Usart_SendString
*
*	函数功能：	串口数据发送
*
*	入口参数：	USARTx：串口组
*				str：要发送的数据
*				len：数据长度
*
*	返回参数：	无
*
*	说明：		
************************************************************
*/
//void Usart_SendString(USART_TypeDef *USARTx, unsigned char *str, unsigned short len)
//{

//	unsigned short count = 0;
//	
//	for(; count < len; count++)
//	{
//		USART_SendData(USARTx, *str++);									//发送数据
//		while(USART_GetFlagStatus(USARTx, USART_FLAG_TC) == RESET);		//等待发送完成
//	}

//}

/*
************************************************************
*	函数名称：	UsartPrintf
*
*	函数功能：	格式化打印
*
*	入口参数：	USARTx：串口组
*				fmt：不定长参
*
*	返回参数：	无
*
*	说明：		
************************************************************
*/
//void UsartPrintf(USART_TypeDef *USARTx, char *fmt,...)
//{
//	unsigned char UsartPrintfBuf[296];
//	va_list ap;
//	unsigned char *pStr = UsartPrintfBuf;
//	
//	va_start(ap, fmt);
//	vsnprintf((char *)UsartPrintfBuf, sizeof(UsartPrintfBuf), fmt, ap);							//格式化
//	va_end(ap);
//	
//	while(*pStr != 0)
//	{
//		USART_SendData(USARTx, *pStr++);
//		while(USART_GetFlagStatus(USARTx, USART_FLAG_TC) == RESET);
//	}
//}

/*
************************************************************
*	函数名称：	USART1_IRQHandler
*
*	函数功能：	串口1收发中断
*
*	入口参数：	无
*
*	返回参数：	无
*
*	说明：		
************************************************************
*/
//void USART1_IRQHandler(void)
//{
//	static uint8_t RxState = 0;		//定义表示当前状态机状态的静态变量
//	static uint8_t pRxPacket = 0;	//定义表示当前接收数据位置的静态变量
//	if(USART_GetITStatus(USART1, USART_IT_RXNE) == SET){	//判断是否是USART1的接收事件触发的中断
//		uint8_t RxData = USART_ReceiveData(USART1);		//读取数据寄存器，存放在接收的数据变量
//		
//		/*当前状态为0，接收数据包包头*/
//		if(RxData == 'D' && RxFlag == 0){ //如果数据确实是包头，并且上一个数据包已处理完毕
//			RxState = 1;		//置下一个状态
//			pRxPacket = 0;      //数据包的位置归零
//		}
//		
//		/*当前状态为1，接收数据包数据，同时判断是否接收到了第一个包尾*/
//		else if(RxState == 1){ 
//			if(RxData == 'Y'){	//如果收到第一个包尾
//				RxState = 2;    //置下一个状态
//			}                  	
//			else{				//接收到了正常的数据
//				RxDataArr[pRxPacket] = RxData;	//将数据存入数据包数组的指定位置
//				pRxPacket++;	//数据包的位置自增
//			}
//		}
//		
//		/*当前状态为2，接收数据包第二个包尾*/
//		else if(RxState == 2){	//如果收到第二个包尾
//			if(RxData == 'L'){
//				RxState = 0;	//状态归0
//				RxDataArr[pRxPacket] = '\0';	//将收到的字符数据包添加一个字符串结束标志
//				RxFlag = 1;	//接收数据包标志位置1，成功接收一个数据包
//			}
//		}
//		
//		USART_ClearITPendingBit(USART1, USART_IT_RXNE);		//清除标志位
//	}

//}
