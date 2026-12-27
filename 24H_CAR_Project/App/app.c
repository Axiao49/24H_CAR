#include "main.h"
#include "params.h"
#include "encoder.h"
#include "motor.h"
#include "pid.h"
#include "uart.h"

/* 函数：给串口发 TS 命令用的，什么时候用不上就可以去掉
void run_speed_task(float target_speed)
{
    if(enable_flag != 1)
    {
        return;
    }

    control_speed(&speed_pi_l, target_speed);
    control_speed(&speed_pi_r, target_speed);
}
*/
