// SPDX-License-Identifier: no SPDX license
/**
 * @file    kns_app_tracker.c
 * @brief   Tracker application for automatic underwater detection and periodic TX
 * @author  Custom
 * @date    2025-01-18
 */

/**
 * @addtogroup KNS_APP_TRACKER
 * @{
 */

/* Includes ------------------------------------------------------------------*/
#include <stdbool.h>
#include <stdlib.h>
#include "kns_app_tracker.h"
#include "kns_q.h"
#include "kns_mac.h"
#include "kns_cfg.h"
#include "kineis_sw_conf.h"
#include KINEIS_SW_ASSERT_H
#include "mgr_log.h"
#include "mgr_sws.h"

#ifdef USE_TX_LED
#include "main.h"
#endif

/* Private defines -----------------------------------------------------------*/

/** Maximum number of MAC events to process per loop iteration
 * This prevents the MAC event processing from monopolizing CPU time
 */
#define MAX_MAC_EVENTS_PER_LOOP 10

/** Uncomment below depending on Kineis MAC protocol to be used */
#if !defined(USE_MAC_PRFL_BASIC) && !defined(USE_MAC_PRFL_BLIND)
#define USE_MAC_PRFL_BLIND // period TX for few repetitions (better for tracker)
#endif

/* Private variables ---------------------------------------------------------*/

#ifdef USE_MAC_PRFL_BLIND
/**
 * @attention Configuration below shall be discussed with Kineis according to the SAT constellation
 * deployment
 */
static struct KNS_MAC_BLIND_usrCfg_t prflBlindUserCfg = {
	.retx_nb = 4,
	.retx_period_s = 60,	/** Repetition period per message
				 * @attention ensure retx_period_s =  60 * nb_parallel_msg
				 */
	.nb_parrallel_msg = 1	/** User-Message FIFO size @attention do not exceed 4*/
};
#endif

/** Tracker application state */
typedef enum {
	TRACKER_STATE_INIT_MAC,        /**< Initializing MAC profile */
	TRACKER_STATE_WAIT_MAC_READY,  /**< Waiting for MAC to be ready */
	TRACKER_STATE_MONITORING,      /**< Monitoring SWS state */
	TRACKER_STATE_SURFACE_TX,      /**< Surface detected - sending periodic TX */
	TRACKER_STATE_WAIT_TX_DONE,    /**< Waiting for TX completion */
	TRACKER_STATE_ERROR            /**< Error state */
} tracker_state_t;

/** Static variables for state machine */
static __attribute__((__section__(".retentionRamData"))) tracker_state_t tracker_state = TRACKER_STATE_INIT_MAC;
static __attribute__((__section__(".retentionRamData"))) bool last_sws_underwater = false;
static __attribute__((__section__(".retentionRamData"))) uint32_t tx_sequence_number = 0;

/* Private function prototypes -----------------------------------------------*/
static enum KNS_status_t tracker_processMacEvent(void);
static void tracker_startMacProfile(void);
static void tracker_sendDataMessage(void);

/* Private functions ---------------------------------------------------------*/

/**
 * @brief Start MAC profile for the tracker application
 */
static void tracker_startMacProfile(void)
{
	enum KNS_status_t status;
	struct KNS_MAC_appEvt_t appEvt;

	MGR_LOG_DEBUG("[TRACKER] Initializing MAC profile\r\n");
	appEvt.id = KNS_MAC_INIT;
	appEvt.init_prfl_ctxt.id = KNS_MAC_PRFL_NONE;

#ifdef USE_MAC_PRFL_BASIC
	appEvt.init_prfl_ctxt.id = KNS_MAC_PRFL_BASIC;
	MGR_LOG_DEBUG("[TRACKER] Using BASIC MAC profile\r\n");
#endif

#ifdef USE_MAC_PRFL_BLIND
	appEvt.init_prfl_ctxt.id = KNS_MAC_PRFL_BLIND;
	appEvt.init_prfl_ctxt.blindCfg = prflBlindUserCfg;
	MGR_LOG_DEBUG("[TRACKER] Using BLIND MAC profile\r\n");
#endif

	status = KNS_Q_push(KNS_Q_DL_APP2MAC, (void *)&appEvt);
	if (status != KNS_STATUS_OK) {
		MGR_LOG_DEBUG("[TRACKER ERROR] Cannot initialize MAC protocol: Error code 0x%x\r\n", status);
		tracker_state = TRACKER_STATE_ERROR;
		kns_assert(0);
	}
}

/**
 * @brief Send a data message via Kineis MAC
 */
static void tracker_sendDataMessage(void)
{
	enum KNS_status_t status;
	struct KNS_MAC_appEvt_t appEvt;
	struct KNS_CFG_radio_t device_radio_cfg;
	uint8_t buffer_tx[KNS_MAC_USRDATA_MAXLEN];
	uint16_t idx;

	/** Get radio configuration to determine payload size */
	kns_assert(KNS_CFG_getRadioInfo(&device_radio_cfg) == KNS_STATUS_OK);

	/** Prepare TX message with sequence number */
	buffer_tx[0] = (tx_sequence_number >> 24) & 0xFF;
	buffer_tx[1] = (tx_sequence_number >> 16) & 0xFF;
	buffer_tx[2] = (tx_sequence_number >> 8) & 0xFF;
	buffer_tx[3] = tx_sequence_number & 0xFF;

	/** Fill remaining payload with sample data */
	for (idx = 4; idx < sizeof(buffer_tx); idx++) {
		buffer_tx[idx] = idx;
	}

	/** Prepare send data event */
	appEvt.id = KNS_MAC_SEND_DATA;
	for (idx = 0; idx < sizeof(buffer_tx); idx++)
		appEvt.data_ctxt.usrdata[idx] = buffer_tx[idx];
	appEvt.data_ctxt.sf = KNS_SF_NO_SERVICE;

	/** Set payload size based on modulation */
	switch (device_radio_cfg.modulation) {
	case (KNS_TX_MOD_LDA2):
		appEvt.data_ctxt.usrdata_bitlen = 192;
		break;
	case (KNS_TX_MOD_LDA2L):
		appEvt.data_ctxt.usrdata_bitlen = 196;
		break;
	case (KNS_TX_MOD_VLDA4):
		appEvt.data_ctxt.usrdata_bitlen = 24;
		break;
	case (KNS_TX_MOD_LDK):
		appEvt.data_ctxt.usrdata_bitlen = 128;
		break;
	default:
		kns_assert(0); // wrong modulation
		break;
	}

	MGR_LOG_DEBUG("[TRACKER] Sending TX message #%lu (surface detected)\r\n", tx_sequence_number);

	status = KNS_Q_push(KNS_Q_DL_APP2MAC, (void *)&appEvt);
	if (status == KNS_STATUS_OK) {
		tx_sequence_number++;
		tracker_state = TRACKER_STATE_WAIT_TX_DONE;
#ifdef USE_TX_LED
		Set_TX_LED(1);
#endif
	} else {
		MGR_LOG_DEBUG("[TRACKER ERROR] Failed to send data: Error code 0x%x\r\n", status);
	}
}

/**
 * @brief Process one MAC event from the queue
 *
 * This function processes a single MAC service event from the KNS_Q_UL_MAC2APP queue.
 * It's designed to be called multiple times per loop iteration with a limit to prevent
 * monopolizing CPU time.
 *
 * @return KNS_STATUS_OK if an event was processed, error code otherwise
 */
static enum KNS_status_t tracker_processMacEvent(void)
{
	enum KNS_status_t cbStatus;
	struct KNS_MAC_srvcEvt_t srvcEvt;

	/** Try to pop one event from MAC->APP queue */
	cbStatus = KNS_Q_pop(KNS_Q_UL_MAC2APP, (void *)&srvcEvt);

	if (cbStatus != KNS_STATUS_OK) {
		return cbStatus; // No event available
	}

	/** Process event based on type */
	switch (srvcEvt.id) {
	case (KNS_MAC_OK):
		MGR_LOG_DEBUG("[TRACKER] MAC reported OK to previous command\r\n");

		if (srvcEvt.app_evt == KNS_MAC_INIT) {
			/** MAC initialization successful */
			MGR_LOG_DEBUG("[TRACKER] MAC profile initialized successfully\r\n");
			if (tracker_state == TRACKER_STATE_WAIT_MAC_READY) {
				tracker_state = TRACKER_STATE_MONITORING;
			}
		} else if (srvcEvt.app_evt == KNS_MAC_SEND_DATA) {
			/** Data accepted by MAC */
			MGR_LOG_DEBUG("[TRACKER] Data accepted by MAC\r\n");
		}
		cbStatus = KNS_STATUS_OK;
		break;

	case (KNS_MAC_TX_DONE):
		MGR_LOG_DEBUG("[TRACKER] TX completed successfully\r\n");
#ifdef USE_TX_LED
		Set_TX_LED(0);
#endif
		/** Return to monitoring state */
		if (tracker_state == TRACKER_STATE_WAIT_TX_DONE) {
			tracker_state = TRACKER_STATE_MONITORING;
		}
		cbStatus = KNS_STATUS_OK;
		break;

	case (KNS_MAC_TX_TIMEOUT):
		MGR_LOG_DEBUG("[TRACKER] TX timeout\r\n");
#ifdef USE_TX_LED
		Set_TX_LED(0);
#endif
		/** Return to monitoring state even on timeout */
		if (tracker_state == TRACKER_STATE_WAIT_TX_DONE) {
			tracker_state = TRACKER_STATE_MONITORING;
		}
		cbStatus = KNS_STATUS_TIMEOUT;
		break;

	case (KNS_MAC_ERROR):
		MGR_LOG_DEBUG("[TRACKER] MAC error: %d\r\n", srvcEvt.status);
		if (srvcEvt.app_evt == KNS_MAC_INIT) {
			/** MAC init failed */
			tracker_state = TRACKER_STATE_ERROR;
		}
		cbStatus = KNS_STATUS_ERROR;
		break;

#ifdef USE_RX_STACK
	case (KNS_MAC_DL_ACK):
	case (KNS_MAC_DL_BC):
		MGR_LOG_DEBUG("[TRACKER] Downlink message received\r\n");
		cbStatus = KNS_STATUS_OK;
		break;

	case (KNS_MAC_RX_RECEIVED):
		MGR_LOG_DEBUG("[TRACKER] RX frame received\r\n");
		cbStatus = KNS_STATUS_OK;
		break;

	case (KNS_MAC_SAT_DETECTED):
		MGR_LOG_DEBUG("[TRACKER] Satellite detected\r\n");
		cbStatus = KNS_STATUS_OK;
		break;

	case (KNS_MAC_SAT_LOST):
		MGR_LOG_DEBUG("[TRACKER] Satellite lost\r\n");
		cbStatus = KNS_STATUS_OK;
		break;
#endif

	default:
		MGR_LOG_DEBUG("[TRACKER] Unhandled MAC event: %d\r\n", srvcEvt.id);
		cbStatus = KNS_STATUS_OK;
		break;
	}

	return cbStatus;
}

/* Public functions ----------------------------------------------------------*/

void KNS_APP_tracker_init(void *context)
{
	(void)context; // Not used in tracker app for now

	MGR_LOG_DEBUG("[TRACKER] Tracker application initializing...\r\n");

	/** Initialize state machine */
	tracker_state = TRACKER_STATE_INIT_MAC;
	last_sws_underwater = false;
	tx_sequence_number = 0;

	MGR_LOG_DEBUG("[TRACKER] Tracker application initialized\r\n");
}

void KNS_APP_tracker_loop(void)
{
	bool current_sws_underwater;
	uint8_t mac_events_processed;
	MGR_SWS_State_t sws_state;

	/** CRITICAL: Call SWS task directly to ensure it runs
	 * The OS queue priority system blocks SWS from running,
	 * so we call it here to ensure periodic measurements happen
	 */
	MGR_SWS_task();

	/** Process MAC events with a limit to prevent blocking other tasks */
	mac_events_processed = 0;
	while (mac_events_processed < MAX_MAC_EVENTS_PER_LOOP) {
		if (tracker_processMacEvent() != KNS_STATUS_OK) {
			break; // No more events in queue
		}
		mac_events_processed++;
	}

	/** Tracker state machine */
	switch (tracker_state) {
	case TRACKER_STATE_INIT_MAC:
		/** Initialize MAC profile */
		tracker_startMacProfile();
		tracker_state = TRACKER_STATE_WAIT_MAC_READY;
		break;

	case TRACKER_STATE_WAIT_MAC_READY:
		/** Wait for MAC to respond with OK */
		/** MAC event processing above will transition to MONITORING state */
		break;

	case TRACKER_STATE_MONITORING:
		/** Check SWS state */
		sws_state = MGR_SWS_getState();
		current_sws_underwater = (sws_state == MGR_SWS_STATE_UNDERWATER);

		/** Log state changes */
		if (current_sws_underwater != last_sws_underwater) {
			if (!current_sws_underwater) {
				MGR_LOG_DEBUG("[TRACKER] *** SURFACE DETECTED ***\r\n");
				/** Transition to surface TX state */
				tracker_state = TRACKER_STATE_SURFACE_TX;
			} else {
				MGR_LOG_DEBUG("[TRACKER] *** UNDERWATER DETECTED ***\r\n");
			}
			last_sws_underwater = current_sws_underwater;
		}
		break;

	case TRACKER_STATE_SURFACE_TX:
		/** Send periodic TX message when at surface */
		MGR_LOG_DEBUG("[TRACKER] >>> Surface state - preparing to send TX message\r\n");
		tracker_sendDataMessage();
		/** State will transition to WAIT_TX_DONE in tracker_sendDataMessage() */
		break;

	case TRACKER_STATE_WAIT_TX_DONE:
		/** Wait for TX to complete */
		/** MAC event processing above will transition back to MONITORING state */
		break;

	case TRACKER_STATE_ERROR:
		/** Error state - log and halt */
		MGR_LOG_DEBUG("[TRACKER ERROR] Tracker in error state\r\n");
		break;

	default:
		/** Unknown state - reset to init */
		MGR_LOG_DEBUG("[TRACKER ERROR] Unknown state, resetting\r\n");
		tracker_state = TRACKER_STATE_INIT_MAC;
		break;
	}
}

/**
 * @}
 */