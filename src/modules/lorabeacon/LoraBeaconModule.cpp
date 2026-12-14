#ifdef LORABEACON

#include "LoraBeaconModule.h"
#include "MeshService.h"
#include "MeshTypes.h"
#include "NodeDB.h"
#include "Router.h"
#include "configuration.h"

#ifdef LB_HAS_SHTC3
#include "modules/Telemetry/Sensor/TelemetrySensor.h"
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
    LOG_INFO("LoraBeaconModule init (port %d, v%s, max_tx=%d dBm)", LB_PORTNUM, optstr(APP_VERSION), LB_MAX_TX_POWER_DBM);
}

int32_t LoraBeaconModule::runOnce()
{
    sendLatido();
    return LB_T_LATIDO_MS;
}

bool LoraBeaconModule::readTempDc(int32_t *out_dc)
{
    if (!out_dc) {
        return false;
    }

#ifdef LB_HAS_SHTC3
    if (!shtc3Checked) {
        shtc3Checked = true;
        auto entry = nodeTelemetrySensorsMap[meshtastic_TelemetrySensorType_SHTC3];
        if (entry.first > 0 && entry.second != nullptr) {
            shtc3Ready = shtc3.begin(entry.second);
            if (!shtc3Ready) {
                LOG_WARN("LoraBeacon SHTC3 begin failed at 0x%02x", entry.first);
            }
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

bool LoraBeaconModule::hasGatewayKey() const
{
    if (gatewayTracker.gateway_node_num == 0 || nodeDB == nullptr) {
        return false;
    }
    meshtastic_NodeInfoLite *gw = nodeDB->getMeshNode(gatewayTracker.gateway_node_num);
    if (!gw) {
        return false;
    }
    return lb_has_valid_public_key(gw->user.public_key.bytes, gw->user.public_key.size);
}

void LoraBeaconModule::sendLatido()
{
    if (!service || !router) {
        LOG_WARN("LoraBeacon sendLatido skipped: service/router unavailable");
        return;
    }

    uint32_t ts_tx = getValidTime(LB_MIN_RTC_QUALITY);
    int32_t temp_dc = 0;
    bool has_temp = readTempDc(&temp_dc);
    bool gw_key = hasGatewayKey();

    lorabeacon_Paquete pkt = lb_build_latido(ts_tx, lorabeacon_Modo_WEARABLE, lorabeacon_EstadoLocal_ESTADO_SIN_DATO,
                                            latidoContador, gw_key, 0, has_temp, temp_dc, numeroServicio);

    meshtastic_MeshPacket *p = allocDataPacket();
    if (!p) {
        LOG_WARN("LoraBeacon allocDataPacket failed");
        return;
    }

    size_t encoded_len = 0;
    if (!lb_encode_paquete(&pkt, p->decoded.payload.bytes, sizeof(p->decoded.payload.bytes), &encoded_len) || encoded_len == 0) {
        LOG_ERROR("LoraBeacon failed to encode Latido");
        packetPool.release(p);
        return;
    }

    p->decoded.payload.size = static_cast<pb_size_t>(encoded_len);
    p->to = NODENUM_BROADCAST;
    p->channel = 0;
    p->want_ack = false;
    p->decoded.want_response = false;
    p->priority = meshtastic_MeshPacket_Priority_DEFAULT;

    service->sendToMesh(p, RX_SRC_LOCAL, true);
    LOG_INFO("LoraBeacon TX latido #%u ts=%u gw_key=%d temp_ok=%d temp_dc=%d len=%u", latidoContador, ts_tx, gw_key ? 1 : 0,
             has_temp ? 1 : 0, temp_dc, static_cast<unsigned>(encoded_len));
    latidoContador++;
}

ProcessMessage LoraBeaconModule::handleReceived(const meshtastic_MeshPacket &mp)
{
    if (mp.which_payload_variant == meshtastic_MeshPacket_decoded_tag && mp.decoded.portnum == ourPortNum) {
        lorabeacon_Paquete pkt;
        if (lb_decode_paquete(mp.decoded.payload.bytes, mp.decoded.payload.size, &pkt)) {
            if (mp.from != 0 && (!nodeDB || mp.from != nodeDB->getNodeNum())) {
                if (gatewayTracker.observe_paquete(mp.from, pkt)) {
                    LOG_INFO("LoraBeacon gateway learned: 0x%08x (has_key=%d)", gatewayTracker.gateway_node_num,
                             hasGatewayKey() ? 1 : 0);
                }
            }
        }
    }
    return ProcessMessage::CONTINUE;
}

#endif // LORABEACON
