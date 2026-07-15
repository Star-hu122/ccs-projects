#ifndef __OLED_H
#define __OLED_H 

#include "ti_msp_dl_config.h"
#include "stdlib.h"	

//-----------------OLED ˿ڶ   ---------------- 
// ====================== OLED驱动宏 ======================


// RES（复位）+ DC（数据/命令）控制
#define OLED_RES_Clr()    DL_GPIO_clearPins(GPIO_OLED_CTRL_OLED_RST_PORT, GPIO_OLED_CTRL_OLED_RST_PIN)
#define OLED_RES_Set()    DL_GPIO_setPins(GPIO_OLED_CTRL_OLED_RST_PORT, GPIO_OLED_CTRL_OLED_RST_PIN)
#define OLED_DC_Clr()     DL_GPIO_clearPins(GPIO_OLED_CTRL_OLED_DC_PORT, GPIO_OLED_CTRL_OLED_DC_PIN)
#define OLED_DC_Set()     DL_GPIO_setPins(GPIO_OLED_CTRL_OLED_DC_PORT, GPIO_OLED_CTRL_OLED_DC_PIN)

// 硬件 SPI0 发送
#define OLED_SPI_SendByte(byte)  DL_SPI_transmitData8(SPI_OLED_CTRL_PORT_INST, byte)
#define OLED_SPI_WaitReady()     while(DL_SPI_isBusy(SPI_OLED_CTRL_PORT_INST))

#ifndef u8
#define u8 uint8_t
#endif

#ifndef u16
#define u16 uint16_t
#endif

#ifndef u32
#define u32 uint32_t
#endif

#define OLED_CMD  0	//д    
#define OLED_DATA 1	//д

extern u8 OLED_GRAM[8][144];

void OLED_ClearPoint(u8 x,u8 y);
void OLED_ColorTurn(u8 i);
void OLED_DisplayTurn(u8 i);
void OLED_WR_Byte(u8 dat,u8 mode);
void OLED_DisPlay_On(void);
void OLED_DisPlay_Off(void);
void OLED_Refresh(void);
void OLED_Clear(void);
void OLED_DrawPoint(u8 x,u8 y,u8 t);
void OLED_DrawLine(u8 x1,u8 y1,u8 x2,u8 y2,u8 mode);
void OLED_DrawCircle(u8 x,u8 y,u8 r);
void OLED_ShowChar(u8 x,u8 y,u8 chr,u8 size1,u8 mode);
void OLED_ShowChar6x8(u8 x,u8 y,u8 chr,u8 mode);
void OLED_ShowString(u8 x,u8 y,u8 *chr,u8 size1,u8 mode);
void OLED_ShowNum(u8 x,u8 y,u32 num,u8 len,u8 size1,u8 mode);
void OLED_ShowChinese(u8 x,u8 y,u8 num,u8 size1,u8 mode);
void OLED_ScrollDisplay(u8 num,u8 space,u8 mode);
void OLED_ShowPicture(u8 x,u8 y,u8 sizex,u8 sizey,u8 BMP[],u8 mode);
void OLED_Init(void);
void OLED_DMA_Init(void);
void OLED_Refresh_DMA(void);
void OLED_DMA_Handler(void);
void OLED_ClearGRAM(void);

#endif

