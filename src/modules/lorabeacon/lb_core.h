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

#define LB_PROTO_FORMATO 3
#define LB_T_LATIDO_MS 60000
#define LB_BOOT_LATIDO_DELAY_MS 5000
#define LB_GW_FAILOVER_TIMEOUT_MS (3 * LB_T_LATIDO_MS + 15000)
#define LB_PKI_PUBKEY_LEN 32

// Protección térmica local en escalones (D118, D125). Valores PROVISORIOS: se calibran en banco (T5.3)
// entre el sensor de la placa y la pared de la celda. El escalón 3 es el fusible en serie con B+ (hardware).
#define LB_TERM_MUESTREO_MS 5000      // lectura del sensor cada 5 s
#define LB_TERM_E1_DC 550             // escalón 1: >= 55,0 °C sostenidos...
#define LB_TERM_E1_SOSTENIDO_MS 30000 // ...30 s: baja la potencia de radio
#define LB_TERM_E1_SALIDA_DC 500      // vuelve a la potencia normal bajo 50,0 °C (histéresis)
#define LB_TERM_E1_TX_DBM 17          // tope de potencia en el escalón 1
#define LB_TERM_E2_DC 620             // escalón 2: >= 62,0 °C sostenidos...
#define LB_TERM_E2_SOSTENIDO_MS 15000 // ...15 s: envía "apagado térmico" y se apaga
#define LB_TERM_APAGADO_ESPERA_MS 5000 // margen para que salga el aviso antes de apagarse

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

/**
 * Escalones térmicos locales (D118). Se alimenta con una lectura en décimas de °C cada LB_TERM_MUESTREO_MS.
 * 0 = normal, 1 = potencia reducida, 2 = apagar (terminal). Con mayday activo no llega a 2 (D129):
 * se queda en 1 y el fusible protege la celda.
 */
struct LbTermico {
    uint8_t escalon = 0;
    bool sobre_e1 = false;
    bool sobre_e2 = false;
    uint32_t sobre_e1_desde_ms = 0;
    uint32_t sobre_e2_desde_ms = 0;

    uint8_t observar(int32_t temp_dc, uint32_t now_ms, bool mayday_activo)
    {
        if (escalon == 2) {
            return escalon;
        }
        if (temp_dc >= LB_TERM_E2_DC) {
            if (!sobre_e2) {
                sobre_e2 = true;
                sobre_e2_desde_ms = now_ms;
            }
        } else {
            sobre_e2 = false;
        }
        if (temp_dc >= LB_TERM_E1_DC) {
            if (!sobre_e1) {
                sobre_e1 = true;
                sobre_e1_desde_ms = now_ms;
            }
        } else {
            sobre_e1 = false;
        }

        if (sobre_e2 && now_ms - sobre_e2_desde_ms >= LB_TERM_E2_SOSTENIDO_MS) {
            escalon = mayday_activo ? 1 : 2;
        } else if (sobre_e1 && now_ms - sobre_e1_desde_ms >= LB_TERM_E1_SOSTENIDO_MS) {
            escalon = 1;
        } else if (escalon == 1 && temp_dc < LB_TERM_E1_SALIDA_DC) {
            escalon = 0;
        }
        return escalon;
    }
};
