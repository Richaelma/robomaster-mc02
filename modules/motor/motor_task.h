/**
 * @file motor_task.h
 * @author neozng
 * @brief  统一电机任务与急停入口声明。
 * @version beta
 * @date 2022-11-01
 * 
 * @copyright Copyright (c) 2022
 *
 * @details
 * MotorControlTask目标1 kHz，MotorFeedbackTask由Safety调用；MG自身可分频，不创建额外线程。
 * @modified_by Richaelma
 * @last_modified_by Richaelma
 * @last_modified 2026-12-12
 */
#ifndef MOTOR_TASK_H
#define MOTOR_TASK_H


/**
 * @brief 电机控制闭环任务,在RTOS中应该设定为1Khz运行
 *        舵机控制任务的频率设定为20Hz或更低
 * 
 * @note 好无语,就一个函数罢了,干脆全部放到头文件里好了.
 * 
 */
void MotorControlTask(void);
void MotorEmergencyStop(void);
void MotorFeedbackInit(void);
void MotorFeedbackTask(void);

#endif // !MOTOR_TASK_H

