#ifndef _CONTROL_TASK_H_
#define _CONTROL_TASK_H_

#include "main.h"

/*函数：按任务号调度对应任务*/
void Switch_Task(uint8_t task);

/*函数：复位所有任务状态（下发 T1~T4 指令时调用，保证任务可重复执行）*/
void Task_Reset(void);

/*各任务函数*/
void Task_1(void);
void Task_2(void);
void Task_3(void);
void Task_4(void);

#endif
