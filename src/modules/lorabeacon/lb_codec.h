#pragma once

#include "lb_core.h"
#include "proto/lorabeacon.pb.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/**
 * Pure nanopb builders, encoder/decoder and gateway tracker for LoRa Beacon Formato 2 (D62, D99, D100).
 * Compiled both on target firmware and in native coverage/unit-test builds.
 */

lorabeacon_Paquete lb_build_latido(uint32_t ts_tx, lorabeacon_Modo modo, lorabeacon_EstadoLocal estado, uint32_t contador,
                                   bool clave_gateway, uint32_t mayday_activo, bool has_temp_dc, int32_t temp_dc,
                                   uint32_t numero_servicio = 0, bool has_bat_pct = false, uint32_t bat_pct = 0);

lorabeacon_Paquete lb_build_mayday(uint32_t ts_tx, uint32_t mayday_id, uint32_t n_envio, bool has_pos,
                                   const lorabeacon_Posicion *pos);

lorabeacon_Paquete lb_build_cancelacion(uint32_t ts_tx, uint32_t mayday_id, uint32_t n_envio, bool has_pos,
                                        const lorabeacon_Posicion *pos);

lorabeacon_Paquete lb_build_inmovilidad(uint32_t ts_tx, uint32_t seg_quieto, uint32_t ts_inicio);

lorabeacon_Paquete lb_build_termica(uint32_t ts_tx, int32_t temp_dc);

lorabeacon_Paquete lb_build_confirmacion(uint32_t ts_tx, uint32_t mayday_id);

bool lb_encode_paquete(const lorabeacon_Paquete *pkt, uint8_t *out_buf, size_t out_cap, size_t *out_len);

bool lb_decode_paquete(const uint8_t *in_buf, size_t in_len, lorabeacon_Paquete *out_pkt);

bool lb_validate_paquete(const lorabeacon_Paquete &pkt);

struct LbGatewayTracker {
    uint32_t gateway_node_num = 0;
    uint32_t preferred_gateway_node_num = 0;
    uint32_t last_seen_ms = 0;
    bool has_seen = false;

    bool observe_paquete(uint32_t from_node, const lorabeacon_Paquete &pkt, uint32_t now_ms = 0,
                         bool sender_has_pubkey = true);
};
