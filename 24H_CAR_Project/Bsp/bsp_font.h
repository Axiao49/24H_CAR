#ifndef BSP_FONT_H
#define BSP_FONT_H

#include "main.h"
#include "stdint.h"
#include "string.h"

typedef struct ascii_font
{
    uint8_t h;
    uint8_t w;
    uint8_t *chars;
} ascii_font_t;

extern const ascii_font_t afont_8x6;
extern const ascii_font_t afont_12x6;
extern const ascii_font_t afont_16x8;
extern const ascii_font_t afont_24x12;

/**
 * @brief 字体结构体
 * @note  字库前4字节存储utf8编码，剩余字节存储字模数据
 * @note  字库数据可以使用波特律动LED取模助手生成(https://led.baud-dance.com)
 */
typedef struct font
{
    uint8_t h;                 // 字高度
    uint8_t w;                 // 字宽度
    const uint8_t *chars;      // 字库：前4字节存储utf8编码，剩余字节存储字模数据
    uint8_t len;               // 字库长度，超过256请改为uint16_t
    const ascii_font_t *ascii; // 缺省ASCII字体，当字库中没有对应字符且需要显示ASCII字符时使用
} font_t;

extern const font_t font_16x16;

/**
 * @brief 图片结构体
 * @note  图片数据可以使用波特律动LED取模助手生成(https://led.baud-dance.com)
 */
typedef struct image
{
    uint8_t w;           // 图片宽度
    uint8_t h;           // 图片高度
    const uint8_t *data; // 图片数据
} image_t;

extern const image_t bilibili_img;
extern const image_t snake_img;

#endif /* BSP_FONT_H */
