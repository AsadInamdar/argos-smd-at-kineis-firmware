/**
  ******************************************************************************
  * @file    adc.h
  * @brief   This file contains all the function prototypes for
  *          the adc.c file
  ******************************************************************************
  */

#ifndef __ADC_H__
#define __ADC_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern ADC_HandleTypeDef hadc;

void MX_ADC_Init(void);
void MX_ADC_DeInit(void);

#ifdef __cplusplus
}
#endif

#endif /* __ADC_H__ */
