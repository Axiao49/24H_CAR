#ifndef _CONTROL_TASK_H_
#define _CONTROL_TASK_H_

#include "main.h"

/*函数：按任务号调度对应任务*/
void Switch_Task(uint8_t task);

/*各任务函数*/
void Task_1(void);
void Task_2(void);
void Task_3(void);
void Task_4(void);

#endif
