#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

#include "main.h"

/* 函数：按任务号调度对应任务 */
void switch_task(uint8_t task);

/* 函数：复位所有任务状态（下发 T1~T4 指令时调用，保证任务可重复执行） */
void reset_task(void);

/* 各任务执行函数 */
void run_task_1(void);
void run_task_2(void);
void run_task_3(void);
void run_task_4(void);

#endif
