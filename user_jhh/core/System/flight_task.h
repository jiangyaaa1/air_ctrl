/* main.c 只调用本文件的启动接口。 */
#ifndef FLIGHT_TASK_H
#define FLIGHT_TASK_H
/* 在 GPIO、DMA、USART2、UART8 初始化后调用一次。 */
void flight_task_init(void);
/* 创建原有飞行/日志任务并启动调度器；正常情况下不返回。 */
void flight_task_start(void);
#endif
