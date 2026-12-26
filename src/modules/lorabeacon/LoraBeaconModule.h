#pragma once

#ifdef LORABEACON

#include "SinglePortModule.h"
#include "concurrency/OSThread.h"
#include "gps/RTC.h"
#include "lb_codec.h"

#if !MESHTASTIC_EXCLUDE_I2C && __has_include(<Adafruit_SHTC3.h>)
#include <Adafruit_SHTC3.h>
#define LB_HAS_SHTC3 1
#endif

/**
 * LoRa Beacon private port module (portnum 300, D60, Formato 3 D125).
 * Broadcasts Latido with bat_pct and the mode taken from the Meshtastic role (D123): wearable and
 * repeater at boot + every T_latido, gateway only once at boot (its announcement). Reads the
 * temperature locally every 5 s (RAK1901 SHTC3 via Wire, nRF52840 SoftDevice fallback) for the
 * thermal steps of D118: lower tx_power, then "apagado termico" + shutdown (not while a mayday is
 * active). The temperature never goes over the air (D125).
 * Tracks gateway public key with anti-spoofing/failover, resolves "cbpmesh"
 * channel by name, accepts ROUTING_APP + Confirmacion, and stamps UTC time
 * only when RTC quality >= RTCQualityFromNet (B-08).
 */
class LoraBeaconModule : public SinglePortModule, private concurrency::OSThread
{
  public:
    static constexpr RTCQuality LB_MIN_RTC_QUALITY = RTCQualityFromNet;

    LoraBeaconModule();

  protected:
    bool wantPacket(const meshtastic_MeshPacket *p) override;
    ProcessMessage handleReceived(const meshtastic_MeshPacket &mp) override;
    int32_t runOnce() override;

  private:
    bool readTempDc(int32_t *out_dc);
    bool readBatPct(uint32_t *out_pct) const;
    uint8_t resolveChannelIndex() const;
    bool nodeHasValidPubkey(uint32_t node_num) const;
    bool hasGatewayKey() const;
    void checkThermal(uint32_t now_ms);
    size_t broadcastPaquete(const lorabeacon_Paquete &pkt, bool want_ack, meshtastic_MeshPacket_Priority priority);
    void sendLatido(lorabeacon_Modo modo);
    void sendApagadoTermico();

    LbGatewayTracker gatewayTracker;
    uint32_t latidoContador = 0;
    uint32_t numeroServicio = 0;
    uint32_t activeMaydayId = 0;
    bool maydayConfirmedByGw = false;
    uint32_t nextLatidoMs = 0;
    LbTermico thermal;
    uint8_t thermalStepApplied = 0;
    int8_t txPowerNormal = 0;
    bool thermalShutdownPending = false;

#ifdef LB_HAS_SHTC3
    Adafruit_SHTC3 shtc3;
    bool shtc3Checked = false;
    bool shtc3Ready = false;
#endif
};

extern LoraBeaconModule *loraBeaconModule;

#endif // LORABEACON
