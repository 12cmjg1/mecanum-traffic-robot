#ifndef __HW3_TASKS_H
#define __HW3_TASKS_H

#include "system.h"

void Hw3_Task_Init(void);
void Hw3_RequestStart(void);
void Hw3_RequestTest(void);
void Exp_Control_10ms(void);
float Hw3_GetTripDistance(void);
float Hw3_GetAverageSpeed(void);
float Hw3_GetCurrentYaw(void);
const u8 *Hw3_GetStateText(void);
const u8 *Hw3_GetStopReason(void);
const u8 *Hw3_GetLastStopReason(void);

#endif
