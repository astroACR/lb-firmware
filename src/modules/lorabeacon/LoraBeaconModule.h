#pragma once

#ifdef LORABEACON

#include "SinglePortModule.h"
#include "lb_core.h"

/**
 * Skeleton module for LoRa Beacon private port (portnum 300, D60).
 * Business logic (heartbeat, Mayday, immobility, thermal) arrives in FW2-FW5.
 */
class LoraBeaconModule : public SinglePortModule
{
  public:
    LoraBeaconModule();

  protected:
    ProcessMessage handleReceived(const meshtastic_MeshPacket &mp) override;
};

extern LoraBeaconModule *loraBeaconModule;

#endif // LORABEACON
