#pragma once

#include <cmath>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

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

#define LB_PROTO_FORMATO 2
#define LB_T_LATIDO_MS 60000
#define LB_BOOT_LATIDO_DELAY_MS 5000
#define LB_GW_FAILOVER_TIMEOUT_MS (3 * LB_T_LATIDO_MS + 15000)
#define LB_PKI_PUBKEY_LEN 32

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

inline bool lb_celsius_to_dc(float temp_c, int32_t *out_dc)
{
    if (!out_dc || !std::isfinite(temp_c) || temp_c < -55.0f || temp_c > 150.0f) {
        return false;
    }
    *out_dc = static_cast<int32_t>(std::lround(temp_c * 10.0f));
    return true;
}

inline int32_t lb_nrf_temp_q4_to_dc(int32_t raw_q4)
{
    return (raw_q4 >= 0) ? ((raw_q4 * 10 + 2) / 4) : ((raw_q4 * 10 - 2) / 4);
}

inline bool lb_has_valid_public_key(const uint8_t *key, size_t len)
{
    if (!key || len != LB_PKI_PUBKEY_LEN) {
        return false;
    }
    for (size_t i = 0; i < len; ++i) {
        if (key[i] != 0) {
            return true;
        }
    }
    return false;
}
