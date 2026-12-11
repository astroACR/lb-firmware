#ifdef LORABEACON

#include "LoraBeaconModule.h"
#include "configuration.h"

LoraBeaconModule *loraBeaconModule = nullptr;

LoraBeaconModule::LoraBeaconModule()
    : SinglePortModule("lorabeacon", static_cast<meshtastic_PortNum>(LB_PORTNUM))
{
    LOG_INFO("LoraBeaconModule init (port %d, v%s, max_tx=%d dBm)", LB_PORTNUM, optstr(APP_VERSION), LB_MAX_TX_POWER_DBM);
}

ProcessMessage LoraBeaconModule::handleReceived(const meshtastic_MeshPacket &mp)
{
    LOG_DEBUG("LoraBeacon RX from=0x%08x id=0x%08x len=%u", mp.from, mp.id, mp.decoded.payload.size);
    return ProcessMessage::CONTINUE;
}

#endif // LORABEACON
