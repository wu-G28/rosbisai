#include "stm32f10x.h"
#include "Lcd_Driver.h"
#include "GUI.h"
#include "delay.h"
#include "bmp.h"
#include "math.h"
#include "radar.h"

void Radarline(double k,int r) //画斜线:(角度,长度)
{
	double x,y;
	
	x=80+r*(double)cos(k/180*3.1415926);	
	y=108-r*(double)sin(k/180*3.1415926);
	
	Gui_DrawLine(80,108,x,y,GREEN); //原点坐标
		
}

void Radarline2(double k,int r)
{
	double x,y;
	
	x=80+r*(double)cos(k/180*3.1415926);	
	y=108-r*(double)sin(k/180*3.1415926);
	
	LCD_DrawPoint2(x,y,RED);	
}

void radar_picture()//雷达图
{
	//画圆:(圆心坐标,半径,颜色)
	Gui_Circle(80,108,76,GREEN);
	Gui_Circle(80,108,57,GREEN);
	Gui_Circle(80,108,38,GREEN);
	Gui_Circle(80,108,19,GREEN);
	//画斜线:(角度,长度)
	Radarline(30,85);
	Radarline(60,85);
	Radarline(90,85);
	Radarline(120,85);
	Radarline(150,85);
	//画矩形:目的是覆盖掉圆的下半部分
	rectangle(0,108,160,128,BLACK); //(起点坐标,终点坐标,颜色)
	Gui_DrawLine(0,108,160,108,GREEN); //画横坐标轴
	
	//数据信息
	/*字库采用甲乙丙丁代表显示不同位置的°(度)*/
	Gui_DrawFont_GBK16(0,112,GREEN,BLACK,"距离");
	Gui_DrawFont_GBK16(30,112,GREEN,BLACK,":");
	Gui_DrawFont_GBK16(0,0,GREEN,BLACK,"角度");
	Gui_DrawFont_GBK16(30,0,GREEN,BLACK,":");	
	Gui_DrawFont_GBK16(61,110,GREEN,BLACK,"mm");	
	Gui_DrawFont_GBK16(61,0,GREEN,BLACK,"乙"); //显示°
  
  LCD_ShowNum(0,46,150,3);  //150°数值
  Gui_DrawFont_GBK16(18,32,GREEN,BLACK,"甲"); //150°符号
  LCD_ShowNum(38,22,120,3); //120°数值
  Gui_DrawFont_GBK16(56,8,GREEN,BLACK,"甲");  //120°符号
  LCD_ShowNum(83,20,90,2);   //90°数值
  Gui_DrawFont_GBK16(97,18,GREEN,BLACK,"乙");	 //90°符号
  LCD_ShowNum(124,32,60,2);  //60°数值
  Gui_DrawFont_GBK16(133,17,GREEN,BLACK,"甲"); //60°符号
  LCD_ShowNum(140,49,30,2);  //30°数值
  Gui_DrawFont_GBK16(141,34,GREEN,BLACK,"丁"); //30°符号		

	Gui_DrawFont_GBK16(80,0,GREEN,BLACK,"超声波雷达");
}
