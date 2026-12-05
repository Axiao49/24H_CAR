#include "main.h"
#include "i2c.h"
#include "stdarg.h"
#include "stdio.h"
#include "bsp_font.h"
#include "bsp_oled.h"

#include "motor.h"//测试
#include "encoder.h"//测试



/*函数：打印格式化字符串*/
/*输入：y - 竖坐标, x - 横坐标, format - 需要显示的格式化字符串, ... - 可变参数*/
void OLED_Printf(uint8_t y, uint8_t x, const char *format, ...)
{

  //假设最大长度为128
  char buffer[128]; 

  va_list args;
  va_start(args, format);
  vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);

  OLED_ShowString(y, x, buffer);
  
}

/*函数：显示测试数据*/
void OLED_ShowDatas(void)
{

    //测试
    OLED_Printf(1, 1, "OLED Test");
    OLED_Printf(20, 1, "1234567890");
    
    float speedA=Encoder_Speed_Get(MOTORA);

    OLED_Printf(7, 1, "speedA:%.2f", speedA);



}
