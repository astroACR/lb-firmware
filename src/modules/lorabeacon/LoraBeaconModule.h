#pragma once

#ifdef LORABEACON

#include "SinglePortModule.h"
#include "concurrency/OSThread.h"
#include "gps/RTC.h"
#include "lb_codec.h"

#if !MESHTASTIC_EXCLUDE_I2C && !MESHTASTIC_EXCLUDE_ENVIRONMENTAL_SENSOR && __has_include(<Adafruit_SHTC3.h>)
#include <Adafruit_SHTC3.h>
#define LB_HAS_SHTC3 1
#endif

/**
 * LoRa Beacon private port module (portnum 300, D60).
 * FW2: enforces 22 dBm TX cap, broadcasts periodic Latido (boot + T_latido),
 * reads RAK1901 SHTC3 with nRF52840 SoftDevice fallback, tracks gateway public key
 * and stamps UTC time only when RTC quality >= RTCQualityFromNet (B-08).
 */
class LoraBeaconModule : public SinglePortModule, private concurrency::OSThread
{
  public:
    static constexpr RTCQuality LB_MIN_RTC_QUALITY = RTCQualityFromNet;

    LoraBeaconModule();

  protected:
    ProcessMessage handleReceived(const meshtastic_MeshPacket &mp) override;
    int32_t runOnce() override;

  private:
    bool readTempDc(int32_t *out_dc);
    bool hasGatewayKey() const;
    void sendLatido();

    LbGatewayTracker gatewayTracker;
    uint32_t latidoContador = 0;
    uint32_t numeroServicio = 0;

#ifdef LB_HAS_SHTC3
    Adafruit_SHTC3 shtc3;
    bool shtc3Checked = false;
    bool shtc3Ready = false;
#endif
};

extern LoraBeaconModule *loraBeaconModule;

#endif // LORABEACON
