#ifndef BSP_OLED_H
#define BSP_OLED_H

#include "bsp_font.h"
#include "main.h"
#include "string.h"

//#define OLED_SHOW

#define OLED_DRAW

typedef enum
{
    OLED_COLOR_NORMAL = 0, // 正常模式 黑底白字
    OLED_COLOR_REVERSED    // 反色模式 白底黑字
} oled_color_mode_t;

void init_oled(void);
void turn_on_oled_display(void);
void turn_off_oled_display(void);
void set_oled_color_mode(oled_color_mode_t mode);
void clear_oled_frame(void);
void show_oled_frame(void);
void set_oled_pixel(uint8_t x, uint8_t y, oled_color_mode_t color);

#if defined(OLED_SHOW)

void test_oled(void);

void show_oled_char(uint8_t y, uint8_t x, char ch);
void show_oled_string(uint8_t y, uint8_t x, char *str);
void show_oled_num(uint8_t line, uint8_t column, uint32_t number, uint8_t length);
void show_oled_signed_num(uint8_t line, uint8_t column, int32_t number, uint8_t length);
void show_oled_hex_num(uint8_t line, uint8_t column, uint32_t number, uint8_t length);

#endif

#if defined(OLED_DRAW)

void draw_oled_line(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, oled_color_mode_t color);
void draw_oled_rectangle(uint8_t x, uint8_t y, uint8_t w, uint8_t h, oled_color_mode_t color);
void draw_oled_filled_rectangle(uint8_t x, uint8_t y, uint8_t w, uint8_t h, oled_color_mode_t color);
void draw_oled_triangle(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, uint8_t x3, uint8_t y3, oled_color_mode_t color);
void draw_oled_filled_triangle(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2, uint8_t x3, uint8_t y3, oled_color_mode_t color);
void draw_oled_circle(uint8_t x, uint8_t y, uint8_t r, oled_color_mode_t color);
void draw_oled_filled_circle(uint8_t x, uint8_t y, uint8_t r, oled_color_mode_t color);
void draw_oled_ellipse(uint8_t x, uint8_t y, uint8_t a, uint8_t b, oled_color_mode_t color);
void draw_oled_image(uint8_t x, uint8_t y, const image_t *img, oled_color_mode_t color);

#endif

#endif /* BSP_OLED_H */
