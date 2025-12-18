/**
  ******************************************************************************
  * @file    mgr_sws.h
  * @brief   Sea Water Switch (SWS) Detection Manager
  *          Détection de surface via mesure de conductivité eau/air
  ******************************************************************************
  */

#ifndef __MGR_SWS_H__
#define __MGR_SWS_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief SWS detection state
 */
typedef enum {
    MGR_SWS_STATE_UNKNOWN = 0,  /**< État inconnu (initialisation) */
    MGR_SWS_STATE_SURFACE,      /**< À la surface (faible conductivité) */
    MGR_SWS_STATE_UNDERWATER    /**< Sous l'eau (forte conductivité) */
} MGR_SWS_State_t;

/**
 * @brief SWS configuration structure
 */
typedef struct {
    uint16_t threshold_mv;          /**< Seuil de détection en mV (défaut 1500mV) */
    uint32_t test_interval_ms;      /**< Intervalle entre tests en ms (défaut 5000ms) */
    bool enabled;                   /**< Activer/désactiver la détection */
} MGR_SWS_Config_t;

/**
 * @brief Initialize SWS Manager
 * @retval None
 */
void MGR_SWS_init(void);

/**
 * @brief SWS task - à appeler périodiquement depuis la boucle principale
 * @retval None
 */
void MGR_SWS_task(void);

/**
 * @brief Get current SWS state
 * @retval Current detection state
 */
MGR_SWS_State_t MGR_SWS_getState(void);

/**
 * @brief Get last measured voltage in mV
 * @retval Voltage in millivolts
 */
uint16_t MGR_SWS_getLastVoltage(void);

/**
 * @brief Set detection threshold
 * @param threshold_mv Threshold in millivolts
 * @retval None
 */
void MGR_SWS_setThreshold(uint16_t threshold_mv);

/**
 * @brief Get detection threshold
 * @retval Threshold in millivolts
 */
uint16_t MGR_SWS_getThreshold(void);

/**
 * @brief Set test interval
 * @param interval_ms Interval in milliseconds
 * @retval None
 */
void MGR_SWS_setTestInterval(uint32_t interval_ms);

/**
 * @brief Get test interval
 * @retval Interval in milliseconds
 */
uint32_t MGR_SWS_getTestInterval(void);

/**
 * @brief Enable/disable SWS detection
 * @param enabled true to enable, false to disable
 * @retval None
 */
void MGR_SWS_setEnabled(bool enabled);

/**
 * @brief Check if SWS detection is enabled
 * @retval true if enabled, false otherwise
 */
bool MGR_SWS_isEnabled(void);

/**
 * @brief Force a single SWS measurement (bypasses interval)
 * @retval None
 */
void MGR_SWS_forceMeasurement(void);

#ifdef __cplusplus
}
#endif

#endif /* __MGR_SWS_H__ */
