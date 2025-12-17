/*
 * sws.h

 *      Author: asadi
 */
#ifndef SWS_H
#define SWS_H

#include <stdbool.h>
#include "kns_types.h"

void  SWS_Init(void);
void  SWS_TimerInit(uint32_t period_ms);
bool  SWS_TimerPollAndClear(void);
void  SWS_PeriodicTask(void);

/* One-shot measurement (V) */
float SWS_ReadVoltageOnce(void);

/* Thresholds (V) – used by AT commands & detection */
void  SWS_SetThresholds(float v_submerged_min, float v_surface_max);

#endif
