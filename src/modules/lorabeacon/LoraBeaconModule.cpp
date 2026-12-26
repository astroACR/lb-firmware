#ifdef LORABEACON

#include "LoraBeaconModule.h"
#include "Channels.h"
#include "MeshService.h"
#include "MeshTypes.h"
#include "NodeDB.h"
#include "PowerStatus.h"
#include "Router.h"
#include "configuration.h"
#include "main.h"
#include <cstring>

#ifdef LB_HAS_SHTC3
#include <Wire.h>
#endif

#ifdef ARCH_NRF52
#include <nrf_soc.h>
extern bool useSoftDevice;
#endif

LoraBeaconModule *loraBeaconModule = nullptr;

LoraBeaconModule::LoraBeaconModule()
    : SinglePortModule("lorabeacon", static_cast<meshtastic_PortNum>(LB_PORTNUM)), concurrency::OSThread("LoraBeacon")
{
    int clamped = lb_clamp_tx_power(config.lora.tx_power);
    if (config.lora.tx_power != clamped) {
        LOG_WARN("LoraBeacon clamping tx_power %d -> %d dBm (D72)", config.lora.tx_power, clamped);
        config.lora.tx_power = clamped;
    }

    setIntervalFromNow(LB_BOOT_LATIDO_DELAY_MS);
    LOG_INFO("LoraBeaconModule init (port %d, fmt=%d, v%s, max_tx=%d dBm)", LB_PORTNUM, LB_PROTO_FORMATO, optstr(APP_VERSION),
             LB_MAX_TX_POWER_DBM);
}

int32_t LoraBeaconModule::runOnce()
{
    uint32_t now = millis();
    if (thermalShutdownPending) {
        return LB_TERM_MUESTREO_MS; // shutdownAtMsec ya está fijado; solo esperar
    }
    checkThermal(now);
    if (thermalShutdownPending) {
        return LB_TERM_MUESTREO_MS;
    }

    // D123: el gateway emite solo su anuncio al arrancar; wearable y repetidor, cada T_latido.
    lorabeacon_Modo modo = lb_modo_por_rol(config.device.role);
    if (latidoContador == 0 || (lb_latido_periodico(modo) && static_cast<int32_t>(now - nextLatidoMs) >= 0)) {
        sendLatido(modo);
        nextLatidoMs = now + LB_T_LATIDO_MS;
    }
    return LB_TERM_MUESTREO_MS;
}

void LoraBeaconModule::checkThermal(uint32_t now_ms)
{
    int32_t temp_dc = 0;
    if (!readTempDc(&temp_dc)) {
        return; // sin sensor: queda solo el fusible (escalón 3)
    }
    uint8_t escalon = thermal.observar(temp_dc, now_ms, activeMaydayId != 0);
    if (escalon == thermalStepApplied) {
        return;
    }
    if (escalon == 2) {
        LOG_WARN("LoraBeacon apagado termico: %d dC sostenidos, aviso y apagado en %d ms (D118)", temp_dc,
                 LB_TERM_APAGADO_ESPERA_MS);
        sendApagadoTermico();
        thermalShutdownPending = true;
        shutdownAtMsec = now_ms + LB_TERM_APAGADO_ESPERA_MS;
    } else if (escalon == 1) {
        txPowerNormal = config.lora.tx_power;
        if (config.lora.tx_power > LB_TERM_E1_TX_DBM) {
            // ponytail: solo en RAM (sin guardar en flash); si algo guarda la config en el escalón 1 queda el tope.
            config.lora.tx_power = LB_TERM_E1_TX_DBM;
            if (service) {
                service->configChanged.notifyObservers(NULL);
            }
        }
        LOG_WARN("LoraBeacon escalon termico 1: %d dC, tx_power %d dBm (D118)", temp_dc, config.lora.tx_power);
    } else {
        if (config.lora.tx_power != txPowerNormal) {
            config.lora.tx_power = txPowerNormal;
            if (service) {
                service->configChanged.notifyObservers(NULL);
            }
        }
        LOG_INFO("LoraBeacon escalon termico 0: %d dC, tx_power %d dBm", temp_dc, config.lora.tx_power);
    }
    thermalStepApplied = escalon;
}

bool LoraBeaconModule::readTempDc(int32_t *out_dc)
{
    if (!out_dc) {
        return false;
    }

#ifdef LB_HAS_SHTC3
    if (!shtc3Checked) {
        shtc3Checked = true;
        shtc3Ready = shtc3.begin(&Wire);
        if (!shtc3Ready) {
            LOG_WARN("LoraBeacon SHTC3 begin failed on Wire (0x70)");
        }
    }
    if (shtc3Ready) {
        sensors_event_t humidity, temp;
        if (shtc3.getEvent(&humidity, &temp) && lb_celsius_to_dc(temp.temperature, out_dc)) {
            return true;
        }
    }
#endif

#ifdef ARCH_NRF52
    if (useSoftDevice) {
        int32_t raw_q4 = 0;
        if (sd_temp_get(&raw_q4) == NRF_SUCCESS) {
            *out_dc = lb_nrf_temp_q4_to_dc(raw_q4);
            return true;
        }
    }
#endif

    return false;
}

bool LoraBeaconModule::readBatPct(uint32_t *out_pct) const
{
    if (!out_pct || powerStatus == nullptr) {
        return false;
    }
    if (!powerStatus->getHasBattery() && powerStatus->getHasUSB()) {
        *out_pct = 101;
        return true;
    }
    if (powerStatus->getHasBattery()) {
        uint8_t pct = powerStatus->getBatteryChargePercent();
        *out_pct = (pct > 100 && pct != 101) ? 100 : pct;
        return true;
    }
    if (powerStatus->getHasUSB()) {
        *out_pct = 101;
        return true;
    }
    return false;
}

uint8_t LoraBeaconModule::resolveChannelIndex() const
{
    uint8_t num = channels.getNumChannels();
    for (uint8_t i = 0; i < num; ++i) {
        const char *name = channels.getName(i);
        if (name && std::strcmp(name, "cbpmesh") == 0) {
            return i;
        }
    }
    return channels.getPrimaryIndex();
}

bool LoraBeaconModule::nodeHasValidPubkey(uint32_t node_num) const
{
    if (node_num == 0 || nodeDB == nullptr) {
        return false;
    }
    meshtastic_NodeInfoLite *node = nodeDB->getMeshNode(node_num);
    if (!node) {
        return false;
    }
    return lb_has_valid_public_key(node->user.public_key.bytes, node->user.public_key.size);
}

bool LoraBeaconModule::hasGatewayKey() const
{
    return nodeHasValidPubkey(gatewayTracker.gateway_node_num);
}

size_t LoraBeaconModule::broadcastPaquete(const lorabeacon_Paquete &pkt, bool want_ack, meshtastic_MeshPacket_Priority priority)
{
    if (!service || !router) {
        LOG_WARN("LoraBeacon TX skipped: service/router unavailable");
        return 0;
    }
    meshtastic_MeshPacket *p = allocDataPacket();
    if (!p) {
        LOG_WARN("LoraBeacon allocDataPacket failed");
        return 0;
    }

    size_t encoded_len = 0;
    if (!lb_encode_paquete(&pkt, p->decoded.payload.bytes, sizeof(p->decoded.payload.bytes), &encoded_len) || encoded_len == 0) {
        LOG_ERROR("LoraBeacon failed to encode cuerpo %u", static_cast<unsigned>(pkt.which_cuerpo));
        packetPool.release(p);
        return 0;
    }

    p->decoded.payload.size = static_cast<pb_size_t>(encoded_len);
    p->to = NODENUM_BROADCAST;
    p->channel = resolveChannelIndex();
    p->want_ack = want_ack;
    p->decoded.want_response = false;
    p->priority = priority;

    service->sendToMesh(p, RX_SRC_LOCAL, true);
    return encoded_len;
}

void LoraBeaconModule::sendLatido(lorabeacon_Modo modo)
{
    uint32_t ts_tx = getValidTime(LB_MIN_RTC_QUALITY);
    uint32_t bat_pct = 0;
    bool has_bat = readBatPct(&bat_pct);
    bool gw_key = hasGatewayKey();

    // Formato 3 (D125): sin temperatura. El estado local queda "sin dato" hasta FW4 (acelerómetro).
    lorabeacon_Paquete pkt = lb_build_latido(ts_tx, modo, lorabeacon_EstadoLocal_ESTADO_SIN_DATO, latidoContador, gw_key,
                                             activeMaydayId, numeroServicio, has_bat, bat_pct);
    size_t len = broadcastPaquete(pkt, false, meshtastic_MeshPacket_Priority_DEFAULT);
    if (len == 0) {
        return;
    }
    LOG_INFO("LoraBeacon TX latido #%u modo=%d ts=%u gw_key=%d bat=%d(%u) len=%u", latidoContador, static_cast<int>(modo),
             ts_tx, gw_key ? 1 : 0, has_bat ? 1 : 0, has_bat ? bat_pct : 0, static_cast<unsigned>(len));
    latidoContador++;
}

void LoraBeaconModule::sendApagadoTermico()
{
    // Difusión con want_ack: Meshtastic reintenta si no oye la retransmisión de un vecino (D126).
    lorabeacon_Paquete pkt = lb_build_apagado_termico(getValidTime(LB_MIN_RTC_QUALITY));
    size_t len = broadcastPaquete(pkt, true, meshtastic_MeshPacket_Priority_RELIABLE);
    LOG_WARN("LoraBeacon TX apagado termico len=%u", static_cast<unsigned>(len));
}

bool LoraBeaconModule::wantPacket(const meshtastic_MeshPacket *p)
{
    if (!p || p->which_payload_variant != meshtastic_MeshPacket_decoded_tag) {
        return false;
    }
    return p->decoded.portnum == ourPortNum || p->decoded.portnum == meshtastic_PortNum_ROUTING_APP;
}

ProcessMessage LoraBeaconModule::handleReceived(const meshtastic_MeshPacket &mp)
{
    if (mp.which_payload_variant == meshtastic_MeshPacket_decoded_tag && mp.decoded.portnum == ourPortNum) {
        lorabeacon_Paquete pkt;
        if (lb_decode_paquete(mp.decoded.payload.bytes, mp.decoded.payload.size, &pkt) && lb_validate_paquete(pkt)) {
            if (mp.from != 0 && (!nodeDB || mp.from != nodeDB->getNodeNum())) {
                bool has_key = nodeHasValidPubkey(mp.from);
                if (gatewayTracker.observe_paquete(mp.from, pkt, millis(), has_key)) {
                    LOG_INFO("LoraBeacon gateway learned: 0x%08x (has_key=%d)", gatewayTracker.gateway_node_num,
                             hasGatewayKey() ? 1 : 0);
                }
            }
            if (pkt.which_cuerpo == lorabeacon_Paquete_confirmacion_tag && activeMaydayId != 0 &&
                pkt.cuerpo.confirmacion.mayday_id == activeMaydayId) {
                maydayConfirmedByGw = true;
                LOG_INFO("LoraBeacon Mayday 0x%08x confirmed by gateway", activeMaydayId);
            }
        }
    }
    return ProcessMessage::CONTINUE;
}

#endif // LORABEACON
