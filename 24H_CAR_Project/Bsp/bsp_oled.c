/**
 * 基于江科大和keysking改写
 * @note
 * 为保证中文显示正常，请将编译器的字符集设置为UTF-8
 */
#include "main.h"
#include "bsp_oled.h"
#include "i2c.h"
#include <math.h>
#include <stdlib.h>

// OLED器件地址
#define OLED_ADDRESS 0x78

// OLED参数
#define OLED_PAGE   8              // OLED页数
#define OLED_ROW    (8 * OLED_PAGE) // OLED行数
#define OLED_COLUMN 128            // OLED列数

// 显存
uint8_t oled_gram[OLED_PAGE][OLED_COLUMN];

// ========================== 底层通信函数 ==========================

/**
 * @brief 向OLED发送数据
 * @param data 要发送的数据
 * @param len  要发送的数据长度
 * @return None
 * @note 此函数是移植本驱动时的重要函数，将本驱动库移植到其他平台时应根据实际情况修改此函数
 */
void send_oled_data(uint8_t *data, uint8_t len)
{
    HAL_I2C_Master_Transmit(&hi2c1, OLED_ADDRESS, data, len, HAL_MAX_DELAY);
}

/**
 * @brief 向OLED发送指令
 */
void send_oled_cmd(uint8_t cmd)
{
    static uint8_t send_buffer[2] = {0};
    send_buffer[1] = cmd;
    send_oled_data(send_buffer, 2);
}

// ========================== OLED驱动函数 ==========================

/**
 * @brief 初始化OLED
 * @note 此函数是移植本驱动时的重要函数，将本驱动库移植到其他驱动芯片时应根据实际情况修改此函数
 */
void init_oled(void)
{
    HAL_Delay(200);
    send_oled_cmd(0xAE); /* 关闭显示 display off */

    send_oled_cmd(0x02); /* 设置列起始地址 set lower column address */
    send_oled_cmd(0x10); /* 设置列结束地址 set higher column address */

    send_oled_cmd(0x40); /* 设置起始行 set display start line */

    send_oled_cmd(0xB0); /* 设置页地址 set page address */

    send_oled_cmd(0x81); /* 设置对比度 contrast control */
    send_oled_cmd(0xCF); /* 128 */

    send_oled_cmd(0xA1); /* 设置分段重映射 从右到左 set segment remap */

    send_oled_cmd(0xA6); /* 正向显示 normal / reverse */

    send_oled_cmd(0xA8); /* 多路复用率 multiplex ratio */
    send_oled_cmd(0x3F); /* duty = 1/64 */

    send_oled_cmd(0xAD); /* 设置启动电荷泵 set charge pump enable */
    send_oled_cmd(0x8B); /* 启动DC-DC */

    send_oled_cmd(0x33); /* 设置泵电压 set VPP 10V */

    send_oled_cmd(0xC8); /* 设置输出扫描方向 COM[N-1]到COM[0] Com scan direction */

    send_oled_cmd(0xD3); /* 设置显示偏移 set display offset */
    send_oled_cmd(0x00); /* 0x00 */

    send_oled_cmd(0xD5); /* 设置内部时钟频率 set osc frequency */
    send_oled_cmd(0xC0);

    send_oled_cmd(0xD9); /* 设置放电/预充电时间 set pre-charge period */
    send_oled_cmd(0x1F); /* 0x22 */

    send_oled_cmd(0xDA); /* 设置引脚布局 set COM pins */
    send_oled_cmd(0x12);

    send_oled_cmd(0xDB); /* 设置电平 set vcomh */
    send_oled_cmd(0x40);

    clear_oled_frame();
    show_oled_frame();

    send_oled_cmd(0xAF); /* 开启显示 display ON */

    turn_on_oled_display();
    clear_oled_frame();
}

/**
 * @brief 开启OLED显示
 */
void turn_on_oled_display(void)
{
    send_oled_cmd(0x8D); // 电荷泵使能
    send_oled_cmd(0x14); // 开启电荷泵
    send_oled_cmd(0xAF); // 点亮屏幕
}

/**
 * @brief 关闭OLED显示
 */
void turn_off_oled_display(void)
{
    send_oled_cmd(0x8D); // 电荷泵使能
    send_oled_cmd(0x10); // 关闭电荷泵
    send_oled_cmd(0xAE); // 关闭屏幕
}

/**
 * @brief 设置颜色模式：黑底白字或白底黑字
 * @param mode 颜色模式 OLED_COLOR_NORMAL / OLED_COLOR_REVERSED
 * @note 此函数直接设置屏幕的颜色模式
 */
void set_oled_color_mode(oled_color_mode_t mode)
{
    if (mode == OLED_COLOR_NORMAL)
    {
        send_oled_cmd(0xA6); // 正常显示
    }
    if (mode == OLED_COLOR_REVERSED)
    {
        send_oled_cmd(0xA7); // 反色显示
    }
}

// ========================== 显存操作函数 ==========================

/**
 * @brief 清空显存，绘制新的一帧
 */
void clear_oled_frame(void)
{
    memset(oled_gram, 0, sizeof(oled_gram));
}

/**
 * @brief 将当前显存显示到屏幕上
 * @note 此函数是移植本驱动时的重要函数，将本驱动库移植到其他驱动芯片时应根据实际情况修改此函数
 */
void show_oled_frame(void)
{
    static uint8_t send_buffer[OLED_COLUMN + 1];
    send_buffer[0] = 0x40;
    for (uint8_t i = 0; i < OLED_PAGE; i++)
    {
        send_oled_cmd(0xB0 + i); // 设置页地址
        send_oled_cmd(0x02);     // 设置列地址低4位
        send_oled_cmd(0x10);     // 设置列地址高4位
        memcpy(send_buffer + 1, oled_gram[i], OLED_COLUMN);
        send_oled_data(send_buffer, OLED_COLUMN + 1);
    }
}

/**
 * @brief 设置一个像素点
 * @param x     横坐标
 * @param y     纵坐标
 * @param color 颜色
 */
void set_oled_pixel(uint8_t x, uint8_t y, oled_color_mode_t color)
{
    if (x >= OLED_COLUMN || y >= OLED_ROW)
    {
        return;
    }
    if (!color)
    {
        oled_gram[y / 8][x] |= 1 << (y % 8);
    }
    else
    {
        oled_gram[y / 8][x] &= ~(1 << (y % 8));
    }
}

/**
 * @brief 设置显存中一字节数据的某几位
 * @param page   页地址
 * @param column 列地址
 * @param data   数据
 * @param start  起始位
 * @param end    结束位
 * @param color  颜色
 * @note 此函数将显存中的某一字节的第start位到第end位设置为与data相同
 * @note start和end的范围为0-7, start必须小于等于end
 * @note 此函数与 set_oled_bits_fine 的区别在于此函数只能设置显存中的某一真实字节
 */
void set_oled_byte_fine(uint8_t page, uint8_t column, uint8_t data, uint8_t start, uint8_t end, oled_color_mode_t color)
{
    static uint8_t temp;
    if (page >= OLED_PAGE || column >= OLED_COLUMN)
    {
        return;
    }
    if (color)
    {
        data = ~data;
    }

    temp = data | (0xff << (end + 1)) | (0xff >> (8 - start));
    oled_gram[page][column] &= temp;
    temp = data & ~(0xff << (end + 1)) & ~(0xff >> (8 - start));
    oled_gram[page][column] |= temp;
    // 使用 set_oled_pixel 实现：
    // for (uint8_t i = start; i <= end; i++) {
    //     set_oled_pixel(column, page * 8 + i, !((data >> i) & 0x01));
    // }
}

/**
 * @brief 设置显存中的一字节数据
 * @param page   页地址
 * @param column 列地址
 * @param data   数据
 * @param color  颜色
 * @note 此函数将显存中的某一字节设置为data的值
 */
void set_oled_byte(uint8_t page, uint8_t column, uint8_t data, oled_color_mode_t color)
{
    if (page >= OLED_PAGE || column >= OLED_COLUMN)
    {
        return;
    }
    if (color)
    {
        data = ~data;
    }
    oled_gram[page][column] = data;
}

/**
 * @brief 设置显存中一字节数据的某几位（按像素坐标，支持跨页）
 * @param x     横坐标
 * @param y     纵坐标
 * @param data  数据
 * @param len   位数
 * @param color 颜色
 * @note 此函数将显存中从(x,y)开始向下数len位设置为与data相同
 * @note len的范围为1-8
 * @note 此函数与 set_oled_byte_fine 的区别在于横纵坐标以像素为单位，可能跨两个真实字节（跨页）
 */
void set_oled_bits_fine(uint8_t x, uint8_t y, uint8_t data, uint8_t len, oled_color_mode_t color)
{
    uint8_t page = y / 8;
    uint8_t bit = y % 8;
    if (bit + len > 8)
    {
        set_oled_byte_fine(page, x, data << bit, bit, 7, color);
        set_oled_byte_fine(page + 1, x, data >> (8 - bit), 0, len + bit - 1 - 8, color);
    }
    else
    {
        set_oled_byte_fine(page, x, data << bit, bit, bit + len - 1, color);
    }
    // 使用 set_oled_pixel 实现：
    // for (uint8_t i = 0; i < len; i++) {
    //     set_oled_pixel(x, y + i, !((data >> i) & 0x01));
    // }
}

/**
 * @brief 设置显存中一字节长度的数据（按像素坐标，支持跨页）
 * @param x     横坐标
 * @param y     纵坐标
 * @param data  数据
 * @param color 颜色
 * @note 此函数将显存中从(x,y)开始向下数8位设置为与data相同
 * @note 此函数与 set_oled_byte 的区别在于横纵坐标以像素为单位，可能跨两个真实字节（跨页）
 */
void set_oled_bits(uint8_t x, uint8_t y, uint8_t data, oled_color_mode_t color)
{
    uint8_t page = y / 8;
    uint8_t bit = y % 8;
    set_oled_byte_fine(page, x, data << bit, bit, 7, color);
    if (bit)
    {
        set_oled_byte_fine(page + 1, x, data >> (8 - bit), 0, bit - 1, color);
    }
}

/**
 * @brief 设置一块显存区域
 * @param x     起始横坐标
 * @param y     起始纵坐标
 * @param data  数据的起始地址
 * @param w     宽度
 * @param h     高度
 * @param color 颜色
 * @note 此函数将显存中从(x,y)开始的w*h个像素设置为data中的数据
 * @note data的数据应该采用列行式排列
 */
void set_oled_block(uint8_t x, uint8_t y, const uint8_t *data, uint8_t w, uint8_t h, oled_color_mode_t color)
{
    uint8_t full_row = h / 8; // 完整的行数
    uint8_t part_bit = h % 8; // 不完整字节中的有效位数
    for (uint8_t i = 0; i < w; i++)
    {
        for (uint8_t j = 0; j < full_row; j++)
        {
            set_oled_bits(x + i, y + j * 8, data[i + j * w], color);
        }
    }
    if (part_bit)
    {
        uint16_t full_num = w * full_row; // 完整的字节数
        for (uint8_t i = 0; i < w; i++)
        {
            set_oled_bits_fine(x + i, y + (full_row * 8), data[full_num + i], part_bit, color);
        }
    }
    // 使用 set_oled_pixel 实现：
    // for (uint8_t i = 0; i < w; i++) {
    //     for (uint8_t j = 0; j < h; j++) {
    //         for (uint8_t k = 0; k < 8; k++) {
    //             if (j * 8 + k >= h) break; // 防止越界（不完整字节）
    //             set_oled_pixel(x + i, y + j * 8 + k, !((data[i + j * w] >> k) & 0x01));
    //         }
    //     }
    // }
}

// ================================ 文字绘制 ================================

#if defined(OLED_SHOW)

/**
 * @brief 绘制一个ASCII字符
 * @param x     起始点横坐标
 * @param y     起始点纵坐标
 * @param ch    字符
 * @param font  字体
 * @param color 颜色
 */
void print_oled_ascii_char(uint8_t x, uint8_t y, char ch, const ascii_font_t *font, oled_color_mode_t color)
{
    set_oled_block(x, y, font->chars + (ch - ' ') * (((font->h + 7) / 8) * font->w), font->w, font->h, color);
}

/**
 * @brief 绘制一个ASCII字符串
 * @param x     起始点横坐标
 * @param y     起始点纵坐标
 * @param str   字符串
 * @param font  字体
 * @param color 颜色
 */
void print_oled_ascii_string(uint8_t x, uint8_t y, char *str, const ascii_font_t *font, oled_color_mode_t color)
{
    uint8_t x0 = x;
    while (*str)
    {
        print_oled_ascii_char(x0, y, *str, font, color);
        x0 += font->w;
        str++;
    }
}

/**
 * @brief 获取UTF-8编码的字符长度
 */
static uint8_t get_oled_utf8_len(char *string)
{
    if ((string[0] & 0x80) == 0x00)
    {
        return 1;
    }
    else if ((string[0] & 0xE0) == 0xC0)
    {
        return 2;
    }
    else if ((string[0] & 0xF0) == 0xE0)
    {
        return 3;
    }
    else if ((string[0] & 0xF8) == 0xF0)
    {
        return 4;
    }
    return 0;
}

/**
 * @brief 绘制字符串
 * @param x     起始点横坐标
 * @param y     起始点纵坐标
 * @param str   字符串
 * @param font  字体
 * @param color 颜色
 *
 * @note 为保证字符串中的中文会被自动识别并绘制，需：
 * 1. 编译器字符集设置为UTF-8
 * 2. 使用波特律动LED取模工具生成字模(https://led.baud-dance.com)
 */
void print_oled_string(uint8_t x, uint8_t y, char *str, const font_t *font, oled_color_mode_t color)
{
    uint16_t i = 0;                                        // 字符串索引
    uint8_t one_len = (((font->h + 7) / 8) * font->w) + 4; // 一个字模占多少字节
    uint8_t found;                                         // 是否找到字模
    uint8_t utf8_len;                                      // UTF-8编码长度
    uint8_t *head;                                         // 字模头指针
    while (str[i])
    {
        found = 0;
        utf8_len = get_oled_utf8_len(str + i);
        if (utf8_len == 0)
        {
            break; // 有问题的UTF-8编码
        }

        // 寻找字符  TODO 优化查找算法，二分查找或者hash
        for (uint8_t j = 0; j < font->len; j++)
        {
            head = (uint8_t *)(font->chars) + (j * one_len);
            if (memcmp(str + i, head, utf8_len) == 0)
            {
                set_oled_block(x, y, head + 4, font->w, font->h, color);
                // 移动光标
                x += font->w;
                i += utf8_len;
                found = 1;
                break;
            }
        }

        // 若未找到字模且为ASCII字符，则缺省显示ASCII字符
        if (found == 0)
        {
            if (utf8_len == 1)
            {
                print_oled_ascii_char(x, y, str[i], font->ascii, color);
                // 移动光标
                x += font->ascii->w;
                i += utf8_len;
            }
            else
            {
                print_oled_ascii_char(x, y, ' ', font->ascii, color);
                x += font->ascii->w;
                i += utf8_len;
            }
        }
    }
}

void show_oled_char(uint8_t y, uint8_t x, char ch)
{
    const uint8_t line = (x - 1) * 8;
    const uint8_t column = (y - 1) * 16;
    print_oled_ascii_char(line, column, ch, &afont_16x8, OLED_COLOR_NORMAL); // 经测试，0.96寸OLED分块区恰好为16*8，故只用afont_16x8
    show_oled_frame();
}

void show_oled_string(uint8_t y, uint8_t x, char *str)
{
    const uint8_t line = (x - 1) * 8;
    const uint8_t column = (y - 1) * 16;
    print_oled_string(line, column, str, &font_16x16, OLED_COLOR_NORMAL);
    show_oled_frame();
}

/**
 * @brief OLED次方计算函数
 * @retval 返回值等于 x 的 y 次方
 */
uint32_t calc_oled_pow(uint32_t x, uint32_t y)
{
    uint32_t result = 1;
    while (y--)
    {
        result *= x;
    }
    return result;
}

void show_oled_num(uint8_t line, uint8_t column, uint32_t number, uint8_t length)
{
    uint8_t i;
    for (i = 0; i < length; i++)
    {
        show_oled_char(line, column + i, number / calc_oled_pow(10, length - i - 1) % 10 + '0');
    }
}

void show_oled_signed_num(uint8_t line, uint8_t column, int32_t number, uint8_t length)
{
    uint8_t i;
    uint32_t abs_number;
    if (number >= 0)
    {
        show_oled_char(line, column, '+');
        abs_number = number;
    }
    else
    {
        show_oled_char(line, column, '-');
        abs_number = -number;
    }
    for (i = 0; i < length; i++)
    {
        show_oled_char(line, column + i + 1, abs_number / calc_oled_pow(10, length - i - 1) % 10 + '0');
    }
}

void show_oled_hex_num(uint8_t line, uint8_t column, uint32_t number, uint8_t length)
{
    uint8_t i, single_number;
    for (i = 0; i < length; i++)
    {
        single_number = number / calc_oled_pow(16, length - i - 1) % 16;
        if (single_number < 10)
        {
            show_oled_char(line, column + i, single_number + '0');
        }
        else
        {
            show_oled_char(line, column + i, single_number - 10 + 'A');
        }
    }
}

void test_oled(void)
{
    while (1)
    {
        uint8_t i;
        for (i = 0; i < 15; i++)
        {
            show_oled_char(1, 1 + i, 'A' + i);
        }

        for (i = 0; i < 15; i++)
        {
            show_oled_char(2, 15 - i, 'Z' - i);
        }

        for (i = 0; i < 15; i++)
        {
            show_oled_char(3, 1 + i, 'A' + i);
        }

        for (i = 0; i < 15; i++)
        {
            show_oled_char(4, 15 - i, 'Z' - i);
        }

        clear_oled_frame();
        HAL_Delay(200);

        for (i = 0; i < 4; i++)
        {
            show_oled_char(1 + i, 1, '1' + i);
            show_oled_char(1 + i, 5, '1' + i);
            show_oled_char(1 + i, 9, '1' + i);
            show_oled_char(1 + i, 13, '1' + i);
        }

        clear_oled_frame();
        HAL_Delay(200);
    }
}

#endif

// ========================== 图形绘制函数 ==========================

#if defined(OLED_DRAW)

/**
 * @brief 绘制一条线段
 * @param x1    起始点横坐标
 * @param y1    起始点纵坐标
 * @param x2    终止点横坐标
 * @param y2    终止点纵坐标
 * @param color 颜色
 * @note 此函数使用Bresenham算法绘制线段
 */
void draw_oled_line(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, oled_color_mode_t color)
{
    static uint8_t temp = 0;
    if (x1 == x2)
    {
        if (y1 > y2)
        {
            temp = y1;
            y1 = y2;
            y2 = temp;
        }
        for (uint8_t y = y1; y <= y2; y++)
        {
            set_oled_pixel(x1, y, color);
        }
    }
    else if (y1 == y2)
    {
        if (x1 > x2)
        {
            temp = x1;
            x1 = x2;
            x2 = temp;
        }
        for (uint8_t x = x1; x <= x2; x++)
        {
            set_oled_pixel(x, y1, color);
        }
    }
    else
    {
        // Bresenham直线算法
        int16_t dx = x2 - x1;
        int16_t dy = y2 - y1;
        int16_t ux = ((dx > 0) << 1) - 1;
        int16_t uy = ((dy > 0) << 1) - 1;
        int16_t x = x1, y = y1, eps = 0;
        dx = abs(dx);
        dy = abs(dy);
        if (dx > dy)
        {
            for (x = x1; x != x2; x += ux)
            {
                set_oled_pixel(x, y, color);
                eps += dy;
                if ((eps << 1) >= dx)
                {
                    y += uy;
                    eps -= dx;
                }
            }
        }
        else
        {
            for (y = y1; y != y2; y += uy)
            {
                set_oled_pixel(x, y, color);
                eps += dx;
                if ((eps << 1) >= dy)
                {
                    x += ux;
                    eps -= dy;
                }
            }
        }
    }
    show_oled_frame();
}

/**
 * @brief 绘制一个矩形
 * @param x     起始点横坐标
 * @param y     起始点纵坐标
 * @param w     矩形宽度
 * @param h     矩形高度
 * @param color 颜色
 */
void draw_oled_rectangle(uint8_t x, uint8_t y, uint8_t w, uint8_t h, oled_color_mode_t color)
{
    draw_oled_line(x, y, x + w, y, color);
    draw_oled_line(x, y + h, x + w, y + h, color);
    draw_oled_line(x, y, x, y + h, color);
    draw_oled_line(x + w, y, x + w, y + h, color);
    show_oled_frame();
}

/**
 * @brief 绘制一个填充矩形
 * @param x     起始点横坐标
 * @param y     起始点纵坐标
 * @param w     矩形宽度
 * @param h     矩形高度
 * @param color 颜色
 */
void draw_oled_filled_rectangle(uint8_t x, uint8_t y, uint8_t w, uint8_t h, oled_color_mode_t color)
{
    for (uint8_t i = 0; i < h; i++)
    {
        draw_oled_line(x, y + i, x + w - 1, y + i, color);
    }
    show_oled_frame();
}

/**
 * @brief 绘制一个三角形
 * @param x1    第一个点横坐标
 * @param y1    第一个点纵坐标
 * @param x2    第二个点横坐标
 * @param y2    第二个点纵坐标
 * @param x3    第三个点横坐标
 * @param y3    第三个点纵坐标
 * @param color 颜色
 */
void draw_oled_triangle(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, uint8_t x3, uint8_t y3, oled_color_mode_t color)
{
    draw_oled_line(x1, y1, x2, y2, color);
    draw_oled_line(x2, y2, x3, y3, color);
    draw_oled_line(x3, y3, x1, y1, color);
    show_oled_frame();
}

/**
 * @brief 绘制一个填充三角形
 * @param x1    第一个点横坐标
 * @param y1    第一个点纵坐标
 * @param x2    第二个点横坐标
 * @param y2    第二个点纵坐标
 * @param x3    第三个点横坐标
 * @param y3    第三个点纵坐标
 * @param color 颜色
 */
void draw_oled_filled_triangle(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, uint8_t x3, uint8_t y3, oled_color_mode_t color)
{
    uint8_t a = 0, b = 0, y = 0, last = 0;
    if (y1 > y2)
    {
        a = y2;
        b = y1;
    }
    else
    {
        a = y1;
        b = y2;
    }
    y = a;
    for (; y <= b; y++)
    {
        if (y <= y3)
        {
            draw_oled_line(x1 + (y - y1) * (x2 - x1) / (y2 - y1), y, x1 + (y - y1) * (x3 - x1) / (y3 - y1), y, color);
        }
        else
        {
            last = y - 1;
            break;
        }
    }
    for (; y <= b; y++)
    {
        draw_oled_line(x2 + (y - y2) * (x3 - x2) / (y3 - y2), y, x1 + (y - last) * (x3 - x1) / (y3 - last), y, color);
    }
    show_oled_frame();
}

/**
 * @brief 绘制一个圆
 * @param x     圆心横坐标
 * @param y     圆心纵坐标
 * @param r     圆半径
 * @param color 颜色
 * @note 此函数使用Bresenham算法绘制圆
 */
void draw_oled_circle(uint8_t x, uint8_t y, uint8_t r, oled_color_mode_t color)
{
    int16_t a = 0, b = r, di = 3 - (r << 1);
    while (a <= b)
    {
        set_oled_pixel(x - b, y - a, color);
        set_oled_pixel(x + b, y - a, color);
        set_oled_pixel(x - a, y + b, color);
        set_oled_pixel(x - b, y - a, color);
        set_oled_pixel(x - a, y - b, color);
        set_oled_pixel(x + b, y + a, color);
        set_oled_pixel(x + a, y - b, color);
        set_oled_pixel(x + a, y + b, color);
        set_oled_pixel(x - b, y + a, color);
        a++;
        if (di < 0)
        {
            di += 4 * a + 6;
        }
        else
        {
            di += 10 + 4 * (a - b);
            b--;
        }
        set_oled_pixel(x + a, y + b, color);
    }
    show_oled_frame();
}

/**
 * @brief 绘制一个填充圆
 * @param x     圆心横坐标
 * @param y     圆心纵坐标
 * @param r     圆半径
 * @param color 颜色
 * @note 此函数使用Bresenham算法绘制圆
 */
void draw_oled_filled_circle(uint8_t x, uint8_t y, uint8_t r, oled_color_mode_t color)
{
    int16_t a = 0, b = r, di = 3 - (r << 1);
    while (a <= b)
    {
        for (int16_t i = x - b; i <= x + b; i++)
        {
            set_oled_pixel(i, y + a, color);
            set_oled_pixel(i, y - a, color);
        }
        for (int16_t i = x - a; i <= x + a; i++)
        {
            set_oled_pixel(i, y + b, color);
            set_oled_pixel(i, y - b, color);
        }
        a++;
        if (di < 0)
        {
            di += 4 * a + 6;
        }
        else
        {
            di += 10 + 4 * (a - b);
            b--;
        }
    }
    show_oled_frame();
}

/**
 * @brief 绘制一个椭圆
 * @param x     椭圆中心横坐标
 * @param y     椭圆中心纵坐标
 * @param a     椭圆长轴
 * @param b     椭圆短轴
 * @param color 颜色
 */
void draw_oled_ellipse(uint8_t x, uint8_t y, uint8_t a, uint8_t b, oled_color_mode_t color)
{
    int x_pos = 0, y_pos = b;
    int a2 = a * a, b2 = b * b;
    int d = b2 + a2 * (0.25 - b);
    while (a2 * y_pos > b2 * x_pos)
    {
        set_oled_pixel(x + x_pos, y + y_pos, color);
        set_oled_pixel(x - x_pos, y + y_pos, color);
        set_oled_pixel(x + x_pos, y - y_pos, color);
        set_oled_pixel(x - x_pos, y - y_pos, color);
        if (d < 0)
        {
            d = d + b2 * ((x_pos << 1) + 3);
            x_pos += 1;
        }
        else
        {
            d = d + b2 * ((x_pos << 1) + 3) + a2 * (-(y_pos << 1) + 2);
            x_pos += 1, y_pos -= 1;
        }
    }
    d = b2 * (x_pos + 0.5) * (x_pos + 0.5) + a2 * (y_pos - 1) * (y_pos - 1) - a2 * b2;
    while (y_pos > 0)
    {
        set_oled_pixel(x + x_pos, y + y_pos, color);
        set_oled_pixel(x - x_pos, y + y_pos, color);
        set_oled_pixel(x + x_pos, y - y_pos, color);
        set_oled_pixel(x - x_pos, y - y_pos, color);
        if (d < 0)
        {
            d = d + b2 * ((x_pos << 1) + 2) + a2 * (-(y_pos << 1) + 3);
            x_pos += 1, y_pos -= 1;
        }
        else
        {
            d = d + a2 * (-(y_pos << 1) + 3);
            y_pos -= 1;
        }
    }
    show_oled_frame();
}

/**
 * @brief 绘制一张图片
 * @param x     起始点横坐标
 * @param y     起始点纵坐标
 * @param img   图片
 * @param color 颜色
 */
void draw_oled_image(uint8_t x, uint8_t y, const image_t *img, oled_color_mode_t color)
{
    set_oled_block(x, y, img->data, img->w, img->h, color);
    show_oled_frame();
}

#endif
