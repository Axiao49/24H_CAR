#include "main.h"
#include "pid.h"
#include "params.h"
#include "motor.h"
#include "encoder.h"
#include "uart.h"
#include "string.h"
#include "stdio.h"
#include "stdlib.h"
#include "math.h"
#include "gray.h"
#include "mpu6050.h"
#include "bee.h"
#include "angle.h"
#include "task.h"

volatile uint8_t rx_data = 0;            // 接收单个字节（串口一次只收 1 字节，用 uint8_t 即可）
char rx_buffer[BUFFER_SIZE] = {0};       // 接收整个命令
uint8_t rx_data_length = 0;              // 已接收数据的长度
volatile uint8_t rx_fin_flag = 0;        // 判断接收完成标志位（1-接收完成；0-未完成）

/* 调参 */
volatile uint8_t enable_flag = 1;        // 电机重新启动标志位
volatile float target_speed = 0.0f;      // 目标速度

/* 函数：解析浮点字符串（支持正负号、小数点与首尾空格），成功返回 1，非法返回 0 */
static uint8_t parse_float_str(const char *str, float *out)
{
    float sign = 1.0f;
    float value = 0.0f;
    float scale = 0.1f;
    uint8_t has_digit = 0;
    uint8_t has_dot = 0;

    if (str == NULL)
    {
        return 0;
    }

    while (*str == ' ')
    {
        str++;
    }

    if (*str == '\0')
    {
        return 0;
    }

    if (*str == '-')
    {
        sign = -1.0f;
        str++;
    }
    else if (*str == '+')
    {
        str++;
    }

    while (*str != '\0' && *str != ' ')
    {
        if (*str >= '0' && *str <= '9')
        {
            has_digit = 1;
            if (!has_dot)
            {
                value = value * 10.0f + (float)(*str - '0');
            }
            else
            {
                value += (float)(*str - '0') * scale;
                scale *= 0.1f;
            }
        }
        else if (*str == '.' && !has_dot)
        {
            has_dot = 1;
        }
        else
        {
            return 0;
        }
        str++;
    }

    while (*str == ' ')
    {
        str++;
    }

    if (!has_digit || *str != '\0')
    {
        return 0;
    }

    *out = sign * value;
    return 1;
}

/* 函数：回传调参确认信息（静态缓冲区保证中断发送期间内存有效） */
static void send_param_reply(const char *name, float value)
{
    static char tx_buffer[64];
    int scaled = (int)(value * 100.0f + (value >= 0.0f ? 0.5f : -0.5f));
    const char *sign = (scaled < 0) ? "-" : "";
    int abs_scaled = (scaled < 0) ? -scaled : scaled;

    snprintf(tx_buffer, sizeof(tx_buffer), "%s=%s%d.%02d,OK\r\n",
             name, sign, abs_scaled / 100, abs_scaled % 100);
    HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)tx_buffer, strlen(tx_buffer));
}

/* 函数：处理 "参数名=数值" 格式的串口调参指令（参数名不区分大小写）
   支持：t3n, t3f, kpl, kpr, kil, kir, strspeed, arcspeed, anglea, angleb, anglec
   返回：1=已识别并处理（含格式报错），0=不是调参指令 */
static uint8_t handle_param_cmd(const char *cmd)
{
    const char *eq = strchr(cmd, '=');
    char key[16];
    size_t key_len;
    float value = 0.0f;

    if (eq == NULL)
    {
        return 0;
    }

    key_len = (size_t)(eq - cmd);
    if (key_len == 0 || key_len >= sizeof(key))
    {
        HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"PARAM_ERR\r\n", 11);
        return 1;
    }

    // 参数名转小写，避免手机端输入法首字母自动大写导致无法匹配
    for (size_t i = 0; i < key_len; i++)
    {
        char c = cmd[i];
        if (c >= 'A' && c <= 'Z')
        {
            c = (char)(c - 'A' + 'a');
        }
        key[i] = c;
    }
    key[key_len] = '\0';

    if (!parse_float_str(eq + 1, &value))
    {
        HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"VAL_ERR\r\n", 9);
        return 1;
    }

    if (strcmp(key, "t3n") == 0)
    {
        if (value < 0.0f)
        {
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"VAL_ERR\r\n", 9);
            return 1;
        }
        stop_dist_near_task_3 = value;
        send_param_reply("t3n", stop_dist_near_task_3);
    }
    else if (strcmp(key, "t3f") == 0)
    {
        if (value < 0.0f)
        {
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"VAL_ERR\r\n", 9);
            return 1;
        }
        stop_dist_far_task_3 = value;
        send_param_reply("t3f", stop_dist_far_task_3);
    }
    else if (strcmp(key, "kpl") == 0)
    {
        if (value < 0.0f)
        {
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"VAL_ERR\r\n", 9);
            return 1;
        }
        speed_pi_l.kp = value;
        send_param_reply("kpl", speed_pi_l.kp);
    }
    else if (strcmp(key, "kpr") == 0)
    {
        if (value < 0.0f)
        {
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"VAL_ERR\r\n", 9);
            return 1;
        }
        speed_pi_r.kp = value;
        send_param_reply("kpr", speed_pi_r.kp);
    }
    else if (strcmp(key, "kil") == 0)
    {
        if (value < 0.0f)
        {
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"VAL_ERR\r\n", 9);
            return 1;
        }
        speed_pi_l.ki = value;
        send_param_reply("kil", speed_pi_l.ki);
    }
    else if (strcmp(key, "kir") == 0)
    {
        if (value < 0.0f)
        {
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"VAL_ERR\r\n", 9);
            return 1;
        }
        speed_pi_r.ki = value;
        send_param_reply("kir", speed_pi_r.ki);
    }
    else if (strcmp(key, "strspeed") == 0)
    {
        if (value < 0.0f)
        {
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"VAL_ERR\r\n", 9);
            return 1;
        }
        float speed_trim = SPEED_L_INIT - SPEED_R_INIT; // 保留原宏定义的左右轮微调差值
        straight_speed_l = value;
        straight_speed_r = (value > speed_trim) ? (value - speed_trim) : value;
        send_param_reply("strspeed", straight_speed_l);
    }
    else if (strcmp(key, "arcspeed") == 0)
    {
        if (value < 0.0f)
        {
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"VAL_ERR\r\n", 9);
            return 1;
        }
        arc_speed_l = value;
        arc_speed_r = value;
        send_param_reply("arcspeed", arc_speed_l);
    }
    else if (strcmp(key, "anglea") == 0)
    {
        turn_angle_a = -fabsf(value); // A 点右转，自动转为负值
        send_param_reply("anglea", turn_angle_a);
    }
    else if (strcmp(key, "angleb") == 0)
    {
        turn_angle_b = fabsf(value);  // B 点左转，保持正值
        send_param_reply("angleb", turn_angle_b);
    }
    else if (strcmp(key, "anglec") == 0)
    {
        turn_angle_c = -fabsf(value); // C 点右转，自动转为负值
        send_param_reply("anglec", turn_angle_c);
    }
    else
    {
        HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"PARAM_ERR\r\n", 11);
    }

    return 1;
}

/* 函数：开启 UART 接收数据中断模式 */
void init_bluetooth(void)
{
    HAL_UART_Receive_IT(&HUART_BLUETOOTH, (uint8_t *)&rx_data, 1); /* 强转去掉 volatile 以匹配 HAL 参数 */
}

/* 函数：UART 接收完成回调函数（HAL 弱符号回调，保持原名）
   规定帧尾为 \r\n，即接收到 \r 或 \n 时认为接收完成 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    // 判断是否为蓝牙串口
    if (huart->Instance == USART1)
    {
        // 判断上一条命令是否解析完成
        if (rx_fin_flag == 0)
        {
            // 判断接收的字符是否为 "\r" 或 "\n"
            if (rx_data != '\n' && rx_data != '\r')
            {
                if (rx_data_length < BUFFER_SIZE - 1)
                {
                    rx_buffer[rx_data_length] = (char)rx_data;
                    rx_data_length++;
                }
                else
                {
                    rx_buffer[rx_data_length] = '\0';
                    rx_data_length = 0;
                    rx_fin_flag = 1;
                }
            }
            else
            {
                // 忽略空指令，非空时置接收完成标志位
                if (rx_data_length > 0)
                {
                    rx_buffer[rx_data_length] = '\0';
                    rx_data_length = 0;
                    rx_fin_flag = 1;
                }
            }
        }

        HAL_UART_Receive_IT(&HUART_BLUETOOTH, (uint8_t *)&rx_data, 1); /* 再次开启接收中断 */
    }
}

/* 函数：解析 UART 接收到命令的内容 */
void analyse_uart_data(void)
{
    // 判断数据是否接收完成
    if (rx_fin_flag == 1)
    {
        // 支持指令：T1~T4, STOP, RESTART, HELP, BEE, CLEAR, LRESET, RRESET 以及 参数名=数值 调参指令
        if (strcmp(rx_buffer, "T1") == 0)
        {
            task_x = 1;
            bee_flag = 1;
            reset_task();
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"T1,OK\n", 6);
        }
        else if (strcmp(rx_buffer, "T2") == 0)
        {
            task_x = 2;
            bee_flag = 1;
            reset_task();
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"T2,OK\n", 6);
        }
        else if (strcmp(rx_buffer, "T3") == 0)
        {
            task_x = 3;
            bee_flag = 1;
            reset_task();
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"T3,OK\n", 6);
        }
        else if (strcmp(rx_buffer, "T4") == 0)
        {
            task_x = 4;
            bee_flag = 1;
            reset_task();
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"T4,OK\n", 6);
        }
        else if (strcmp(rx_buffer, "STOP") == 0)
        {
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"STOP,OK\n", 8);
            stop_car();
            task_x = 0;

            target_speed = 0.0f;

            reset_speed_pi(&speed_pi_l);
            reset_speed_pi(&speed_pi_r);

            enable_flag = 0;
        }
        else if (strcmp(rx_buffer, "RESTART") == 0)
        {
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"RESTART,OK\n", 11);
            enable_flag = 1;
        }
        else if (strcmp(rx_buffer, "BEE") == 0)
        {
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"BEEEEE\n", 7);
            bee_flag = 1;
        }
        else if (strcmp(rx_buffer, "CLEAR") == 0)
        {
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"CLEAR,OK\n", 9);
            clear_encoder_data();
            clear_angle_z();
            clear_gyro_z_filter();
        }
        else if (strcmp(rx_buffer, "LRESET") == 0)
        {
            reset_speed_pi(&speed_pi_l);
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"SPEED_PI_L,RESET,OK\n", 20);
        }
        else if (strcmp(rx_buffer, "RRESET") == 0)
        {
            reset_speed_pi(&speed_pi_r);
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"SPEED_PI_R,RESET,OK\n", 20);
        }
        else if (strcmp(rx_buffer, "HELP") == 0)
        {
            static const char help_msg[] = "t3n,t3f,kpl,kpr,kil,kir,strspeed,arcspeed,anglea,angleb,anglec\r\n";
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)help_msg, sizeof(help_msg) - 1);
        }
        else if (!handle_param_cmd(rx_buffer))
        {
            HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)"ERROR\n", 6);
        }

        // 标志位置 0 代表命令解析完成
        rx_fin_flag = 0;
    }
}

/* 函数：通过蓝牙回传当前状态字符串 */
void send_bt_string(void)
{
    static char buffer[32] = {0};
    // sprintf(buffer, "L:%d, R:%d\r\n Accel_X:%d, Accel_Y:%d, Accel_Z:%d\r\n Gyro_X:%d, Gyro_Y:%d, Gyro_Z:%d\r\n Gray:%d\r\n", l, r, mpu_data.accel_x, mpu_data.accel_y, mpu_data.accel_z, mpu_data.gyro_x, mpu_data.gyro_y, mpu_data.gyro_z, gray);
    sprintf(buffer, "Angle_Z:%d\r\n", (int)get_angle_z()); /* 每 500ms 回传一次整数积分航向角，只读不积分 */
    /* 用于调左轮参数，DP 为 delta_p，TS 为目标速度 */
    // sprintf(buffer, "Speed   L:%d.%02d,,output L:%d.%02d\r\n, TS=%d,fil_speed=%d.%02d\r\n,kp=%d.%02d,ki=%d.%02d,La=0.%01d\r\n", (int)speed_l, (int)(speed_l*100)%100, (int)speed_pi_l.output, (int)(speed_pi_l.output*100)%100, (int)target_speed, (int)speed_pi_l.fil_speed, (int)(speed_pi_l.fil_speed*100)%100, (int)speed_pi_l.kp, (int)(speed_pi_l.kp*100)%100, (int)speed_pi_l.ki, (int)(speed_pi_l.ki*100)%100, (int)(speed_pi_l.fil_weight*10)%10);
    /* 调右轮 */
    // sprintf(buffer, "Speed   R:%d.%02d,,output R:%d.%02d\r\n, TS=%d,fil_speed=%d.%02d\r\n,kp=%d.%02d,ki=%d.%02d,Ra=0.%01d\r\n", (int)speed_r, (int)(speed_r*100)%100, (int)speed_pi_r.output, (int)(speed_pi_r.output*100)%100, (int)target_speed, (int)speed_pi_r.fil_speed, (int)(speed_pi_r.fil_speed*100)%100, (int)speed_pi_r.kp, (int)(speed_pi_r.kp*100)%100, (int)speed_pi_r.ki, (int)(speed_pi_r.ki*100)%100, (int)(speed_pi_r.fil_weight*10)%10);

    HAL_UART_Transmit_IT(&HUART_BLUETOOTH, (uint8_t *)buffer, strlen(buffer));
}
