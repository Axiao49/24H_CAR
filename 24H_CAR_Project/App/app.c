#include "main.h"
#include "params.h"
#include "encoder.h"
#include "motor.h"
#include "pid.h"
#include "uart.h"




/*函数：给串口发TS命令用的。什么时候用不上就可以去掉
void Speed_Task (float TS)
{

    if(Enable_flag !=1)
    {
        return;
    }

    Speed_Control(&Speed_PI_L,TS);
    Speed_Control(&Speed_PI_R,TS);


}
*/
