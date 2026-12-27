#include "main.h"
#include "i2c.h"
#include "stdarg.h"
#include "stdio.h"
#include "bsp_font.h"
#include "bsp_oled.h"
#include "oled.h"

#include "params.h"
#include "encoder.h" // 测试

/* 函数：打印格式化字符串
   输入：y - 竖坐标, x - 横坐标, format - 需要显示的格式化字符串, ... - 可变参数 */
void print_oled_fmt(uint8_t y, uint8_t x, const char *format, ...)
{
    // 假设最大长度为 128
    char buffer[128];

    va_list args;
    va_start(args, format);
    vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);

    show_oled_string(y, x, buffer);
}

/* 函数：显示测试数据 */
void show_oled_data(void)
{
    // 测试
    print_oled_fmt(1, 1, "OLED Test");
    print_oled_fmt(20, 1, "1234567890");

    float speed_a = get_encoder_speed(MOTOR_A);

    print_oled_fmt(7, 1, "speedA:%.2f", speed_a);
}
