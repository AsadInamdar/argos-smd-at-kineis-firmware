// SPDX-License-Identifier: no SPDX license
/**
 * @file    kns_app_tracker.h
 * @brief   Tracker application for automatic underwater detection and periodic TX
 * @author  Custom
 * @date    2025-01-18
 */

/**
 * @addtogroup KNS_APP_TRACKER
 * @brief Tracker application with SWS integration
 * @{
 */

#ifndef KNS_APP_TRACKER_H
#define KNS_APP_TRACKER_H

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include "kns_types.h"

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize the tracker application
 *
 * This function initializes the tracker application, including:
 * - MAC profile initialization
 * - SWS manager initialization
 * - Internal state machine setup
 *
 * @param[in] context Pointer to communication peripheral handle (UART/SPI)
 */
void KNS_APP_tracker_init(void *context);

/**
 * @brief Main loop of the tracker application
 *
 * This function implements the tracker application state machine:
 * - Processes MAC events from the Kineis library
 * - Monitors SWS state (underwater/surface)
 * - Triggers periodic TX when underwater
 * - Returns quickly to allow other tasks to run
 *
 * @note This function is called repeatedly by the baremetal OS scheduler
 */
void KNS_APP_tracker_loop(void);

#endif /* KNS_APP_TRACKER_H */

/**
 * @}
 */