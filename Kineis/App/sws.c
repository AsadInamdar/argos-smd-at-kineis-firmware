/*
 * sws.c
 *      Author: asadi
 */

#include "sws.h"
#include "mcu_tim.h"
#include "gpio.h"
#include "main.h"
#include <stdio.h>

extern ADC_HandleTypeDef hadc;

/* Argos SMD + FeatherWings mapping */
#define SWS_EXCITE_GPIO_Port   GPIOA
#define SWS_EXCITE_Pin         GPIO_PIN_15

/* ADC handle declared in main.c */
extern ADC_HandleTypeDef hadc;

/* thresholds – initial guesses (Volts) */
static float sws_v_submerged_min = 2.5f;   /* >= this → submerged */
static float sws_v_surface_max   = 1.0f;   /* <= this → surfaced  */

void SWS_SetThresholds(float v_submerged_min, float v_surface_max)
{
    sws_v_submerged_min = v_submerged_min;
    sws_v_surface_max   = v_surface_max;
}

static volatile bool sws_tick = false;

/* ---------- timer wrapper (RTC wake source) ---------- */

static enum KNS_status_t SWS_TimerCb(void)
{
    sws_tick = true;
    return KNS_STATUS_OK;
}

void SWS_TimerInit(uint32_t period_ms)
{
    MCU_TIM_init(MCU_TIM_HDLR_TX_PERIOD, SWS_TimerCb);
    MCU_TIM_start(MCU_TIM_HDLR_TX_PERIOD, period_ms);
}

bool SWS_TimerPollAndClear(void)
{
    if (!sws_tick) {
        return false;
    }
    sws_tick = false;
    return true;
}

/* ---------- GPIO + ADC init ---------- */

void SWS_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* EXCITE: PA15 as push-pull output, initially high */
    GPIO_InitStruct.Pin   = SWS_EXCITE_Pin;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(SWS_EXCITE_GPIO_Port, &GPIO_InitStruct);
    HAL_GPIO_WritePin(SWS_EXCITE_GPIO_Port, SWS_EXCITE_Pin, GPIO_PIN_SET);

    /* ADC1 / PA10 is configured in MX_ADC1_Init() in main.c */
}

/* ---------- ADC read helper ---------- */

static float sws_adc_to_voltage(uint32_t raw)
{
    const float vref = 3.0f;
    return (vref * (float)raw) / 4095.0f;   /* 12-bit ADC */
}

float SWS_ReadVoltageOnce(void)
{
	uint32_t raw = 0;

	    if (HAL_ADC_Start(&hadc) != HAL_OK) {
	        return -1.0f;
	    }

	    if (HAL_ADC_PollForConversion(&hadc, 10) != HAL_OK) {
	        HAL_ADC_Stop(&hadc);
	        return -1.0f;
	    }

	    raw = HAL_ADC_GetValue(&hadc);
	    HAL_ADC_Stop(&hadc);

	    return sws_adc_to_voltage(raw);
	}

	/* ---------- thresholds API (for AT + detection) ---------- */

	void SWS_SetThresholds(float v_submerged_min, float v_surface_max)
	{
	    sws_v_submerged_min = v_submerged_min;
	    sws_v_surface_max   = v_surface_max;
	}

	void SWS_GetThresholds(float *v_submerged_min, float *v_surface_max)
	{
	    if (v_submerged_min) {
	        *v_submerged_min = sws_v_submerged_min;
	    }
	    if (v_surface_max) {
	        *v_surface_max = sws_v_surface_max;
	    }
	}

	/* ---------- simple submerged/surfaced detection ---------- */

	typedef enum {
	    SWS_STATE_UNKNOWN = 0,
	    SWS_STATE_SUBMERGED,
	    SWS_STATE_SURFACED
	} sws_state_t;

	static sws_state_t sws_state = SWS_STATE_UNKNOWN;

	static void sws_update_state(float v)
	{
	    sws_state_t new_state = SWS_STATE_UNKNOWN;

	    if (v >= sws_v_submerged_min) {
	        new_state = SWS_STATE_SUBMERGED;
	    } else if (v <= sws_v_surface_max) {
	        new_state = SWS_STATE_SURFACED;
	    }

	    if (new_state != sws_state) {
	        sws_state = new_state;

	        /* log with integer mV to avoid float printf */
	        uint32_t mv = (uint32_t)(v * 1000.0f);
	        printf("SWS: V=%lu mV, state=%d\r\n",
	               (unsigned long)mv, (int)new_state);
	    }
	}

	/* Called from KNS_APP_gui_loop() whenever SWS_TimerPollAndClear() is true */
	void SWS_PeriodicTask(void)
	{
	    float v = SWS_ReadVoltageOnce();
	    if (v < 0.0f) {
	        return;    /* ADC error */
	    }
	    sws_update_state(v);
	}
