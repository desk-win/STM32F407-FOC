#include "tft.h"
#include "spi.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_spi.h"
#include <stdint.h>
#include "tft_font.h"

uint8_t UseHorizontalMode = 3;

/**
*   @brief 向驱动芯片写入8位数据
*
*/
void TFT_Write_Data8(uint8_t data){
    TFT_DC_Data();
    TFT_CS_Select();
    HAL_SPI_Transmit(&hspi1, &data, 1, 1000);
    TFT_CS_Cancel();
}

/**
*   @brief 向驱动芯片写入16位数据
*
*/
void TFT_Write_Data16(uint16_t data){
    TFT_DC_Data();
    TFT_CS_Select();
    uint8_t t_data[2] = {0};
    t_data[1] = data & 0xFF;
    t_data[0] = (data >> 8) & 0xFF;
    HAL_SPI_Transmit(&hspi1, t_data, 2, 1000);
    TFT_CS_Cancel();
}

/**
*   @brief 向驱动芯片写入8位命令
*
*/
void TFT_Write_Commend(uint8_t commend){
    TFT_DC_Command();
    TFT_CS_Select();
    HAL_SPI_Transmit(&hspi1, &commend, 1, 1000);
    TFT_CS_Cancel();
}

/**
*   @brief 设置显示窗口
*
*/
void TFT_Address_Set(uint16_t x1,uint16_t y1,uint16_t x2,uint16_t y2)
{
	if(UseHorizontalMode==0)
	{
		TFT_Write_Commend(0x2a);
		TFT_Write_Data16(x1+24);
		TFT_Write_Data16(x2+24);
		TFT_Write_Commend(0x2b);
		TFT_Write_Data16(y1);
		TFT_Write_Data16(y2);
		TFT_Write_Commend(0x2c);
	}else if(UseHorizontalMode==1){
		TFT_Write_Commend(0x2a);
		TFT_Write_Data16(x1+24);
		TFT_Write_Data16(x2+24);
		TFT_Write_Commend(0x2b);
		TFT_Write_Data16(y1);
		TFT_Write_Data16(y2);
		TFT_Write_Commend(0x2c);
	}else if(UseHorizontalMode==2){
		TFT_Write_Commend(0x2a);
		TFT_Write_Data16(x1);
		TFT_Write_Data16(x2);
		TFT_Write_Commend(0x2b);
		TFT_Write_Data16(y1+24);
		TFT_Write_Data16(y2+24);
		TFT_Write_Commend(0x2c);
	}else{
		TFT_Write_Commend(0x2a);
		TFT_Write_Data16(x1);
		TFT_Write_Data16(x2);
		TFT_Write_Commend(0x2b);
		TFT_Write_Data16(y1+24);
		TFT_Write_Data16(y2+24);
		TFT_Write_Commend(0x2c);
	}
}

/**
*   @brief 在指定区域填充颜色
*
*/
void TFT_Fill_Block(uint16_t xsta,uint16_t ysta,uint16_t xend,uint16_t yend,uint16_t color)
{          
	uint16_t i,j; 
	TFT_Address_Set(xsta,ysta,xend-1,yend-1);
	for(i=ysta;i<yend;i++)
	{													   	 	
		for(j=xsta;j<xend;j++)
		{
			TFT_Write_Data16(color);
		}
	} 					  	    
}


/**
*   @brief 初始化tft屏幕模块
*
*/
void TFT_Init(void)
{
	
	TFT_RES_RESET();
	HAL_Delay(100);
	TFT_RES_SET();
	HAL_Delay(100);
	
	TFT_BLK_ON();
    HAL_Delay(100);
	
	HAL_Delay(120);                //Delay 120ms
	TFT_Write_Commend(0xB1);     //Normal mode
	TFT_Write_Data8(0x05);   
	TFT_Write_Data8(0x3C);   
	TFT_Write_Data8(0x3C);   
	TFT_Write_Commend(0xB2);     //Idle mode
	TFT_Write_Data8(0x05);   
	TFT_Write_Data8(0x3C);   
	TFT_Write_Data8(0x3C);   
	TFT_Write_Commend(0xB3);     //Partial mode
	TFT_Write_Data8(0x05);   
	TFT_Write_Data8(0x3C);   
	TFT_Write_Data8(0x3C);   
	TFT_Write_Data8(0x05);   
	TFT_Write_Data8(0x3C);   
	TFT_Write_Data8(0x3C);   
	TFT_Write_Commend(0xB4);     //Dot inversion
	TFT_Write_Data8(0x03);   
	TFT_Write_Commend(0xC0);     //AVDD GVDD
	TFT_Write_Data8(0xAB);   
	TFT_Write_Data8(0x0B);   
	TFT_Write_Data8(0x04);   
	TFT_Write_Commend(0xC1);     //VGH VGL
	TFT_Write_Data8(0xC5);   //C0
	TFT_Write_Commend(0xC2);     //Normal Mode
	TFT_Write_Data8(0x0D);   
	TFT_Write_Data8(0x00);   
	TFT_Write_Commend(0xC3);     //Idle
	TFT_Write_Data8(0x8D);   
	TFT_Write_Data8(0x6A);   
	TFT_Write_Commend(0xC4);     //Partial+Full
	TFT_Write_Data8(0x8D);   
	TFT_Write_Data8(0xEE);   
	TFT_Write_Commend(0xC5);     //VCOM
	TFT_Write_Data8(0x0F);   
	TFT_Write_Commend(0xE0);     //positive gamma
	TFT_Write_Data8(0x07);   
	TFT_Write_Data8(0x0E);   
	TFT_Write_Data8(0x08);   
	TFT_Write_Data8(0x07);   
	TFT_Write_Data8(0x10);   
	TFT_Write_Data8(0x07);   
	TFT_Write_Data8(0x02);   
	TFT_Write_Data8(0x07);   
	TFT_Write_Data8(0x09);   
	TFT_Write_Data8(0x0F);   
	TFT_Write_Data8(0x25);   
	TFT_Write_Data8(0x36);   
	TFT_Write_Data8(0x00);   
	TFT_Write_Data8(0x08);   
	TFT_Write_Data8(0x04);   
	TFT_Write_Data8(0x10);   
	TFT_Write_Commend(0xE1);     //negative gamma
	TFT_Write_Data8(0x0A);   
	TFT_Write_Data8(0x0D);   
	TFT_Write_Data8(0x08);   
	TFT_Write_Data8(0x07);   
	TFT_Write_Data8(0x0F);   
	TFT_Write_Data8(0x07);   
	TFT_Write_Data8(0x02);   
	TFT_Write_Data8(0x07);   
	TFT_Write_Data8(0x09);   
	TFT_Write_Data8(0x0F);   
	TFT_Write_Data8(0x25);   
	TFT_Write_Data8(0x35);   
	TFT_Write_Data8(0x00);   
	TFT_Write_Data8(0x09);   
	TFT_Write_Data8(0x04);   
	TFT_Write_Data8(0x10);
		 
	TFT_Write_Commend(0xFC);    
	TFT_Write_Data8(0x80);  
		
	TFT_Write_Commend(0x3A);     
	TFT_Write_Data8(0x05);   
	TFT_Write_Commend(0x36); 
	if(UseHorizontalMode==0)TFT_Write_Data8(0x08);
	else if(UseHorizontalMode==1)TFT_Write_Data8(0xC8);
	else if(UseHorizontalMode==2)TFT_Write_Data8(0x78);
	else TFT_Write_Data8(0xA8);
	 
	//TFT_Write_Commend(0x21);     //Display inversion
	TFT_Write_Commend(0x11);     //Sleep out
	TFT_Fill_Block(0,0,TFT_WIDE,TFT_HIGHT,WHITE);
	TFT_Write_Commend(0x29);     //Display on
}

/**
*   @brief 画点
*
*/
void TFT_DrawPoint(uint16_t x,uint16_t y,uint16_t color)
{
	TFT_Address_Set(x,y,x,y);
	TFT_Write_Data16(color);
}

/**
*   @brief 画线
*
*/
void LCD_DrawLine(uint16_t x1,uint16_t y1,uint16_t x2,uint16_t y2,uint16_t color)
{
	uint16_t t; 
	int xerr=0,yerr=0,delta_x,delta_y,distance;
	int incx,incy,uRow,uCol;
	delta_x=x2-x1; 
	delta_y=y2-y1;
	uRow=x1;
	uCol=y1;
	if(delta_x>0)incx=1; 
	else if (delta_x==0)incx=0;
	else {incx=-1;delta_x=-delta_x;}
	if(delta_y>0)incy=1;
	else if (delta_y==0)incy=0;
	else {incy=-1;delta_y=-delta_y;}
	if(delta_x>delta_y)distance=delta_x;
	else distance=delta_y;
	for(t=0;t<distance+1;t++)
	{
		TFT_DrawPoint(uRow,uCol,color);
		xerr+=delta_x;
		yerr+=delta_y;
		if(xerr>distance)
		{
			xerr-=distance;
			uRow+=incx;
		}
		if(yerr>distance)
		{
			yerr-=distance;
			uCol+=incy;
		}
	}
}

/**
*   @brief 显示单字符
*	@param num 要显示的字符串
*	@param fc 字体颜色
*	@param bc 背景颜色
*	@param sizey 字体字号
*	@param mode 0非叠加模式  1叠加模式
*/
void TFT_ShowChar(uint16_t x,uint16_t y,uint8_t num,uint16_t fc,uint16_t bc,uint8_t sizey,uint8_t mode)
{
	uint8_t temp,sizex,t,m=0;
	uint16_t i,TypefaceNum;
	uint16_t x0=x;
	sizex=sizey/2;
	TypefaceNum=(sizex/8+((sizex%8)?1:0))*sizey;
	num=num-' ';
	TFT_Address_Set(x,y,x+sizex-1,y+sizey-1);
	for(i=0;i<TypefaceNum;i++){ 
		if(sizey==12)temp=ascii_1206[num][i];
		else if(sizey==16)temp=ascii_1608[num][i];
		else if(sizey==24)temp=ascii_2412[num][i];
		else if(sizey==32)temp=ascii_3216[num][i];
		else return;
		for(t=0;t<8;t++){
			if(!mode){
				if(temp&(0x01<<t))TFT_Write_Data16(fc);
				else TFT_Write_Data16(bc);
				m++;
				if(m%sizex==0){
					m=0;
					break;
				}
			}else{
				if(temp&(0x01<<t))TFT_DrawPoint(x,y,fc);
				x++;
				if((x-x0)==sizex){
					x=x0;
					y++;
					break;
				}
			}
		}
	}   	 	  
}

void TFT_ShowString(uint16_t x,uint16_t y,const uint8_t *p,uint16_t fc,uint16_t bc,uint8_t sizey,uint8_t mode)
{         
	while(*p!='\0')
	{       
		TFT_ShowChar(x,y,*p,fc,bc,sizey,mode);
		x+=sizey/2;
		p++;
	}  
}


/**
*	@brief 工具函数
*/
uint32_t mypow(uint8_t m,uint8_t n){
	uint32_t result=1;	 
	while(n--)result*=m;
	return result;
}

static void TFT_ShowNumber(uint16_t x,uint16_t y,const char *text,uint8_t len,uint16_t fc,uint16_t bc,uint8_t sizey)
{
	uint8_t text_len=0;
	uint8_t pad;
	uint8_t i;
	uint16_t char_width=sizey/2;

	while(text[text_len]!='\0')text_len++;
	pad=(len>text_len)?(len-text_len):0;
	for(i=0;i<pad;i++){
		TFT_ShowChar(x+(uint16_t)i*char_width,y,' ',fc,bc,sizey,0);
	}
	for(i=0;i<text_len;i++){
		TFT_ShowChar(x+(uint16_t)(pad+i)*char_width,y,text[i],fc,bc,sizey,0);
	}
}

static uint8_t TFT_UIntToText(uint32_t value,char *text,uint8_t pos)
{
	char digits[10];
	uint8_t count=0;

	do{
		digits[count++]='0'+(value%10);
		value/=10;
	}while(value!=0);
	while(count>0)text[pos++]=digits[--count];
	return pos;
}

void TFT_ShowIntNum(uint16_t x,uint16_t y,int32_t num,uint8_t len,uint16_t fc,uint16_t bc,uint8_t sizey)
{
	char text[12];
	uint8_t pos=0;
	uint8_t negative=num<0;
	uint32_t value=negative?(0u-(uint32_t)num):(uint32_t)num;

	if(negative)text[pos++]='-';
	pos=TFT_UIntToText(value,text,pos);
	text[pos]='\0';
	TFT_ShowNumber(x,y,text,len,fc,bc,sizey);
}

void TFT_ShowFloatNum(uint16_t x,uint16_t y,float num,uint8_t int_len,uint8_t dec_len,uint16_t fc,uint16_t bc,uint8_t sizey)
{
	char text[24];
	char digits[10];
	uint8_t pos=0;
	uint8_t count=0;
	uint8_t i;
	uint8_t negative=num<0.0f;
	float value=negative?-num:num;
	uint32_t scale;
	uint32_t scaled;
	uint32_t integer;
	uint32_t fraction;
	float rounded;
	uint8_t len;

	if(dec_len>6)dec_len=6;
	scale=mypow(10,dec_len);
	rounded=value*(float)scale+0.5f;
	if(rounded>=0.0f&&rounded<4294967295.0f)scaled=(uint32_t)rounded;
	else scaled=UINT32_MAX;

	if(dec_len>0){
		integer=scaled/scale;
		fraction=scaled%scale;
	}else{
		integer=scaled;
		fraction=0;
	}

	do{
		digits[count++]='0'+(integer%10);
		integer/=10;
	}while(integer!=0);
	if(negative)text[pos++]='-';
	while(count>0)text[pos++]=digits[--count];
	if(dec_len>0){
		text[pos++]='.';
		for(i=dec_len;i>0;i--){
			text[pos++]='0'+((fraction/mypow(10,i-1))%10);
		}
	}
	text[pos]='\0';

	len=(uint8_t)(int_len+(dec_len>0?dec_len+1:0));
	TFT_ShowNumber(x,y,text,len,fc,bc,sizey);
}




