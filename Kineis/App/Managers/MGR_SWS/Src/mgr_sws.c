/**
  ******************************************************************************
  * @file    mgr_sws.c
  * @brief   Sea Water Switch (SWS) Detection Manager Implementation
  *
  * Ce module gère la détection de surface via un capteur de conductivité:
  * - PA15: Sortie pour alimenter le capteur SWS
  * - PA10: Entrée ADC pour mesurer le voltage
  *
  * Principe:
  * - Voltage bas (<seuil): Surface (faible conductivité air)
  * - Voltage haut (>seuil): Sous l'eau (forte conductivité eau salée)
  ******************************************************************************
  */

#include "mgr_sws.h"
#include "adc.h"
#include "gpio.h"
#include "mgr_log.h"
#include "main.h"
#include <string.h>

/* Configuration par défaut */
#define MGR_SWS_DEFAULT_THRESHOLD_MV    1500    /* 1.5V par défaut */
#define MGR_SWS_DEFAULT_INTERVAL_MS     5000    /* 5 secondes par défaut */
#define MGR_SWS_VREF_MV                 3300    /* Vref ADC = 3.3V */
#define MGR_SWS_ADC_RESOLUTION          4096    /* 12 bits ADC */
#define MGR_SWS_POWER_PIN               GPIO_PIN_15
#define MGR_SWS_POWER_PORT              GPIOA
#define MGR_SWS_STABILIZATION_DELAY_MS  10      /* Délai après mise sous tension */

/* Variables privées */
static MGR_SWS_Config_t sws_config = {
    .threshold_mv = MGR_SWS_DEFAULT_THRESHOLD_MV,
    .test_interval_ms = MGR_SWS_DEFAULT_INTERVAL_MS,
    .enabled = true
};

static MGR_SWS_State_t current_state = MGR_SWS_STATE_UNKNOWN;
static uint16_t last_voltage_mv = 0;
static uint32_t last_test_time_ms = 0;
static uint32_t task_call_counter = 0;
static bool initialized = false;

/* Prototypes de fonctions privées */
static void MGR_SWS_initGPIO(void);
static void MGR_SWS_powerOn(void);
static void MGR_SWS_powerOff(void);
static uint16_t MGR_SWS_readVoltage(void);
static void MGR_SWS_performMeasurement(void);

/**
 * @brief Initialize GPIO for SWS (PA15 as output)
 */
static void MGR_SWS_initGPIO(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* Enable GPIOA clock */
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* Configure PA15 as output push-pull */
    GPIO_InitStruct.Pin = MGR_SWS_POWER_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(MGR_SWS_POWER_PORT, &GPIO_InitStruct);

    /* Initial state: OFF */
    HAL_GPIO_WritePin(MGR_SWS_POWER_PORT, MGR_SWS_POWER_PIN, GPIO_PIN_RESET);

    MGR_LOG_DEBUG("[MGR_SWS] GPIO initialized (PA15)\r\n");
}

/**
 * @brief Turn ON SWS power (PA15 = HIGH)
 */
static void MGR_SWS_powerOn(void)
{
    HAL_GPIO_WritePin(MGR_SWS_POWER_PORT, MGR_SWS_POWER_PIN, GPIO_PIN_SET);
}

/**
 * @brief Turn OFF SWS power (PA15 = LOW)
 */
static void MGR_SWS_powerOff(void)
{
    HAL_GPIO_WritePin(MGR_SWS_POWER_PORT, MGR_SWS_POWER_PIN, GPIO_PIN_RESET);
}

/**
 * @brief Read voltage from ADC (PA10)
 * @retval Voltage in millivolts
 *
 * @note ADC calibration is performed once during MGR_SWS_init().
 *       HAL_GetTick() now works correctly because TRACKER app doesn't enter LPM.
 */
static uint16_t MGR_SWS_readVoltage(void)
{
    uint32_t adc_value = 0;
    uint16_t voltage_mv = 0;

    /* Start ADC conversion */
    if (HAL_ADC_Start(&hadc) != HAL_OK)
    {
        MGR_LOG_DEBUG("[MGR_SWS] ADC start failed\r\n");
        return 0;
    }

    /* Wait for conversion (100ms timeout) */
    if (HAL_ADC_PollForConversion(&hadc, 100) != HAL_OK)
    {
        MGR_LOG_DEBUG("[MGR_SWS] ADC conversion timeout\r\n");
        HAL_ADC_Stop(&hadc);
        return 0;
    }

    /* Get ADC value */
    adc_value = HAL_ADC_GetValue(&hadc);

    /* Stop ADC */
    HAL_ADC_Stop(&hadc);

    /* Convert to millivolts: Voltage = (ADC_value * VREF) / ADC_RESOLUTION */
    voltage_mv = (uint16_t)((adc_value * MGR_SWS_VREF_MV) / MGR_SWS_ADC_RESOLUTION);

    MGR_LOG_VERBOSE("[MGR_SWS] ADC raw=%lu, voltage=%u mV\r\n", adc_value, voltage_mv);

    return voltage_mv;
}

/**
 * @brief Perform a single SWS measurement
 */
static void MGR_SWS_performMeasurement(void)
{
    MGR_SWS_State_t new_state;
    uint16_t voltage_mv;

    /* Power ON the SWS sensor */
    MGR_SWS_powerOn();

    /* Wait for stabilization
     * Check if SysTick is actually running by testing if tick increments
     */
    uint32_t tick1 = HAL_GetTick();
    volatile uint32_t delay_count = 1000;
    while (delay_count--) { __NOP(); }  /* Small delay */
    uint32_t tick2 = HAL_GetTick();

    if (tick1 == tick2)
    {
        /* SysTick not incrementing - use busy-wait delay */
        volatile uint32_t count = MGR_SWS_STABILIZATION_DELAY_MS * 12000;
        while (count--) {
            __NOP();
        }
    }
    else
    {
        /* SysTick running - use HAL_Delay */
        HAL_Delay(MGR_SWS_STABILIZATION_DELAY_MS);
    }

    /* Read voltage */
    voltage_mv = MGR_SWS_readVoltage();
    last_voltage_mv = voltage_mv;

    /* Power OFF the SWS sensor */
    MGR_SWS_powerOff();

    /* Determine state based on threshold */
    if (voltage_mv < sws_config.threshold_mv)
    {
        new_state = MGR_SWS_STATE_SURFACE;
    }
    else
    {
        new_state = MGR_SWS_STATE_UNDERWATER;
    }

    /* Log if state changed */
    if (new_state != current_state || current_state == MGR_SWS_STATE_UNKNOWN)
    {
        current_state = new_state;
        MGR_LOG_DEBUG("[MGR_SWS] State changed: %s (Voltage=%u mV, Threshold=%u mV)\r\n",
                     (new_state == MGR_SWS_STATE_SURFACE) ? "SURFACE" : "UNDERWATER",
                     voltage_mv,
                     sws_config.threshold_mv);
    }
    else
    {
        MGR_LOG_VERBOSE("[MGR_SWS] Measurement: %s (Voltage=%u mV)\r\n",
                       (current_state == MGR_SWS_STATE_SURFACE) ? "SURFACE" : "UNDERWATER",
                       voltage_mv);
    }
}

/**
 * @brief Initialize SWS Manager
 */
void MGR_SWS_init(void)
{
    if (initialized)
    {
        return;
    }

    MGR_LOG_DEBUG("[MGR_SWS] Initializing...\r\n");

    /* Initialize GPIO */
    MGR_SWS_initGPIO();

    /* Note: ADC is already initialized in main.c via MX_ADC_Init() */

    /* Perform one-time ADC calibration */
    if (HAL_ADCEx_Calibration_Start(&hadc) != HAL_OK)
    {
        MGR_LOG_DEBUG("[MGR_SWS] WARNING: ADC calibration failed\r\n");
    }

    /* Don't perform measurement here - wait for first task call */
    last_test_time_ms = 0;  /* Set to 0 to force immediate measurement on first task call */
    initialized = true;

    MGR_LOG_DEBUG("[MGR_SWS] Initialized (Threshold=%u mV, Interval=%lu ms)\r\n",
                 sws_config.threshold_mv,
                 sws_config.test_interval_ms);
}

/**
 * @brief SWS task - à appeler périodiquement depuis la boucle principale
 */
void MGR_SWS_task(void)
{
    uint32_t current_tick;
    uint32_t elapsed_ms;

    /* Skip if not initialized or disabled */
    if (!initialized || !sws_config.enabled)
    {
        return;
    }

    /* Check if SysTick is working by checking if HAL_GetTick increments */
    current_tick = HAL_GetTick();

    /* If SysTick is working (tick != 0 or changes from last), use time-based measurement */
    if (current_tick != 0 || last_test_time_ms != 0)
    {
        elapsed_ms = current_tick - last_test_time_ms;

        /* Perform measurement at configured interval */
        if (elapsed_ms >= sws_config.test_interval_ms || last_test_time_ms == 0)
        {
            MGR_SWS_performMeasurement();
            last_test_time_ms = current_tick;
            task_call_counter = 0;  /* Reset counter when using tick-based */
        }
    }
    else
    {
        /* SysTick not working - use call counter fallback
         * Approximate: ~100,000 calls ≈ 5 seconds at typical loop rate */
        task_call_counter++;

        uint32_t calls_per_interval = (sws_config.test_interval_ms * 100000UL) / 5000;

        if (task_call_counter >= calls_per_interval)
        {
            MGR_SWS_performMeasurement();
            task_call_counter = 0;
        }
    }
}

/**
 * @brief Get current SWS state
 */
MGR_SWS_State_t MGR_SWS_getState(void)
{
    return current_state;
}

/**
 * @brief Get last measured voltage in mV
 */
uint16_t MGR_SWS_getLastVoltage(void)
{
    return last_voltage_mv;
}

/**
 * @brief Set detection threshold
 */
void MGR_SWS_setThreshold(uint16_t threshold_mv)
{
    if (threshold_mv > 0 && threshold_mv <= MGR_SWS_VREF_MV)
    {
        sws_config.threshold_mv = threshold_mv;
        MGR_LOG_DEBUG("[MGR_SWS] Threshold set to %u mV\r\n", threshold_mv);
    }
}

/**
 * @brief Get detection threshold
 */
uint16_t MGR_SWS_getThreshold(void)
{
    return sws_config.threshold_mv;
}

/**
 * @brief Set test interval
 */
void MGR_SWS_setTestInterval(uint32_t interval_ms)
{
    if (interval_ms >= 100)  /* Minimum 100ms */
    {
        sws_config.test_interval_ms = interval_ms;
        MGR_LOG_DEBUG("[MGR_SWS] Test interval set to %lu ms\r\n", interval_ms);
    }
}

/**
 * @brief Get test interval
 */
uint32_t MGR_SWS_getTestInterval(void)
{
    return sws_config.test_interval_ms;
}

/**
 * @brief Enable/disable SWS detection
 */
void MGR_SWS_setEnabled(bool enabled)
{
    sws_config.enabled = enabled;
    MGR_LOG_DEBUG("[MGR_SWS] Detection %s\r\n", enabled ? "ENABLED" : "DISABLED");

    if (!enabled)
    {
        /* Power off sensor when disabled */
        MGR_SWS_powerOff();
    }
}

/**
 * @brief Check if SWS detection is enabled
 */
bool MGR_SWS_isEnabled(void)
{
    return sws_config.enabled;
}

/**
 * @brief Force a single SWS measurement (bypasses interval)
 */
void MGR_SWS_forceMeasurement(void)
{
    if (!initialized)
    {
        MGR_LOG_DEBUG("[MGR_SWS] Not initialized, cannot force measurement\r\n");
        return;
    }

    MGR_LOG_DEBUG("[MGR_SWS] Forcing measurement...\r\n");
    MGR_SWS_performMeasurement();
    last_test_time_ms = HAL_GetTick();
}
