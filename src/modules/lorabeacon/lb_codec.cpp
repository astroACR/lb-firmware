#include "lb_codec.h"
#include <pb_decode.h>
#include <pb_encode.h>

static lorabeacon_Paquete lb_init_paquete(uint32_t ts_tx, pb_size_t which_cuerpo)
{
    lorabeacon_Paquete pkt = lorabeacon_Paquete_init_zero;
    pkt.formato = LB_PROTO_FORMATO;
    pkt.ts_tx = ts_tx;
    pkt.which_cuerpo = which_cuerpo;
    return pkt;
}

lorabeacon_Paquete lb_build_latido(uint32_t ts_tx, lorabeacon_Modo modo, lorabeacon_EstadoLocal estado, uint32_t contador,
                                   bool clave_gateway, uint32_t mayday_activo, uint32_t numero_servicio, bool has_bat_pct,
                                   uint32_t bat_pct)
{
    lorabeacon_Paquete pkt = lb_init_paquete(ts_tx, lorabeacon_Paquete_latido_tag);
    pkt.cuerpo.latido = lorabeacon_Latido_init_zero;
    pkt.cuerpo.latido.modo = modo;
    pkt.cuerpo.latido.estado = estado;
    pkt.cuerpo.latido.contador = contador;
    pkt.cuerpo.latido.clave_gateway = clave_gateway;
    pkt.cuerpo.latido.mayday_activo = mayday_activo;
    pkt.cuerpo.latido.numero_servicio = numero_servicio;
    pkt.cuerpo.latido.has_bat_pct = has_bat_pct;
    pkt.cuerpo.latido.bat_pct = has_bat_pct ? bat_pct : 0;
    return pkt;
}

lorabeacon_Paquete lb_build_mayday(uint32_t ts_tx, uint32_t mayday_id, uint32_t n_envio, bool has_pos,
                                   const lorabeacon_Posicion *pos)
{
    lorabeacon_Paquete pkt = lb_init_paquete(ts_tx, lorabeacon_Paquete_mayday_tag);
    pkt.cuerpo.mayday = lorabeacon_Mayday_init_zero;
    pkt.cuerpo.mayday.mayday_id = mayday_id;
    pkt.cuerpo.mayday.n_envio = n_envio;
    if (has_pos && pos != nullptr) {
        pkt.cuerpo.mayday.has_ultima_pos = true;
        pkt.cuerpo.mayday.ultima_pos = *pos;
    }
    return pkt;
}

lorabeacon_Paquete lb_build_cancelacion(uint32_t ts_tx, uint32_t mayday_id, uint32_t n_envio, bool has_pos,
                                        const lorabeacon_Posicion *pos)
{
    lorabeacon_Paquete pkt = lb_init_paquete(ts_tx, lorabeacon_Paquete_cancelacion_tag);
    pkt.cuerpo.cancelacion = lorabeacon_Cancelacion_init_zero;
    pkt.cuerpo.cancelacion.mayday_id = mayday_id;
    pkt.cuerpo.cancelacion.n_envio = n_envio;
    if (has_pos && pos != nullptr) {
        pkt.cuerpo.cancelacion.has_ultima_pos = true;
        pkt.cuerpo.cancelacion.ultima_pos = *pos;
    }
    return pkt;
}

lorabeacon_Paquete lb_build_inmovilidad(uint32_t ts_tx, uint32_t seg_quieto, uint32_t ts_inicio)
{
    lorabeacon_Paquete pkt = lb_init_paquete(ts_tx, lorabeacon_Paquete_inmovilidad_tag);
    pkt.cuerpo.inmovilidad = lorabeacon_Inmovilidad_init_zero;
    pkt.cuerpo.inmovilidad.seg_quieto = seg_quieto;
    pkt.cuerpo.inmovilidad.ts_inicio = ts_inicio;
    return pkt;
}

lorabeacon_Paquete lb_build_apagado_termico(uint32_t ts_tx)
{
    lorabeacon_Paquete pkt = lb_init_paquete(ts_tx, lorabeacon_Paquete_apagado_termico_tag);
    pkt.cuerpo.apagado_termico = lorabeacon_ApagadoTermico_init_zero;
    return pkt;
}

lorabeacon_Modo lb_modo_por_rol(int rol)
{
    switch (rol) {
    case 1: // CLIENT_MUTE
        return lorabeacon_Modo_WEARABLE;
    case 2:  // ROUTER
    case 4:  // REPEATER
    case 11: // ROUTER_LATE
        return lorabeacon_Modo_REPETIDOR;
    case 0: // CLIENT (gateway por serie)
        return lorabeacon_Modo_GATEWAY;
    default:
        return lorabeacon_Modo_MODO_DESCONOCIDO;
    }
}

lorabeacon_Paquete lb_build_confirmacion(uint32_t ts_tx, uint32_t mayday_id)
{
    lorabeacon_Paquete pkt = lb_init_paquete(ts_tx, lorabeacon_Paquete_confirmacion_tag);
    pkt.cuerpo.confirmacion = lorabeacon_Confirmacion_init_zero;
    pkt.cuerpo.confirmacion.mayday_id = mayday_id;
    return pkt;
}

bool lb_encode_paquete(const lorabeacon_Paquete *pkt, uint8_t *out_buf, size_t out_cap, size_t *out_len)
{
    if (!pkt || !out_buf || !out_len || out_cap == 0) {
        return false;
    }
    pb_ostream_t stream = pb_ostream_from_buffer(out_buf, out_cap);
    if (!pb_encode(&stream, lorabeacon_Paquete_fields, pkt)) {
        *out_len = 0;
        return false;
    }
    *out_len = stream.bytes_written;
    return true;
}

bool lb_decode_paquete(const uint8_t *in_buf, size_t in_len, lorabeacon_Paquete *out_pkt)
{
    if (!out_pkt || (!in_buf && in_len > 0)) {
        return false;
    }
    *out_pkt = lorabeacon_Paquete_init_zero;
    pb_istream_t stream = pb_istream_from_buffer(in_buf, in_len);
    if (!pb_decode(&stream, lorabeacon_Paquete_fields, out_pkt)) {
        *out_pkt = lorabeacon_Paquete_init_zero;
        return false;
    }
    return true;
}

bool lb_validate_paquete(const lorabeacon_Paquete &pkt)
{
    if (pkt.formato < 1 || pkt.which_cuerpo == 0) {
        return false;
    }
    switch (pkt.which_cuerpo) {
    case lorabeacon_Paquete_mayday_tag:
        return pkt.cuerpo.mayday.mayday_id != 0;
    case lorabeacon_Paquete_cancelacion_tag:
        return pkt.cuerpo.cancelacion.mayday_id != 0;
    case lorabeacon_Paquete_confirmacion_tag:
        return pkt.cuerpo.confirmacion.mayday_id != 0;
    default:
        return true;
    }
}

bool LbGatewayTracker::observe_paquete(uint32_t from_node, const lorabeacon_Paquete &pkt, uint32_t now_ms,
                                       bool sender_has_pubkey)
{
    if (from_node == 0 || pkt.which_cuerpo != lorabeacon_Paquete_latido_tag ||
        pkt.cuerpo.latido.modo != lorabeacon_Modo_GATEWAY) {
        return false;
    }
    if (gateway_node_num == from_node) {
        last_seen_ms = now_ms;
        has_seen = true;
        return false;
    }
    if (preferred_gateway_node_num != 0 && from_node == preferred_gateway_node_num) {
        gateway_node_num = from_node;
        last_seen_ms = now_ms;
        has_seen = true;
        return true;
    }
    if (gateway_node_num == 0 && preferred_gateway_node_num == 0) {
        gateway_node_num = from_node;
        last_seen_ms = now_ms;
        has_seen = true;
        return true;
    }
    const bool timed_out = !has_seen || (now_ms >= last_seen_ms && (now_ms - last_seen_ms) > LB_GW_FAILOVER_TIMEOUT_MS);
    if (sender_has_pubkey && timed_out) {
        gateway_node_num = from_node;
        last_seen_ms = now_ms;
        has_seen = true;
        return true;
    }
    return false;
}
