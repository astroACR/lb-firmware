#pragma once

/**
 * Pure LoRa Beacon domain constants and helpers (no Arduino/Meshtastic runtime dependencies).
 * Shared between target firmware (rak4631_lorabeacon) and native Unity tests.
 */

#ifndef LB_PORTNUM
#define LB_PORTNUM 300
#endif

#ifndef LB_MAX_TX_POWER_DBM
#define LB_MAX_TX_POWER_DBM 22
#endif

inline int lb_clamp_tx_power(int requested_dbm)
{
    if (requested_dbm <= 0) {
        return 0;
    }
    if (requested_dbm > LB_MAX_TX_POWER_DBM) {
        return LB_MAX_TX_POWER_DBM;
    }
    return requested_dbm;
}
