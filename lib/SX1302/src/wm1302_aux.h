#pragma once
#include "wm1302_policy.h"
#include <stdint.h>

// Generic SX1262 commands only: no SX1261 patch RAM or regulatory LBT exemption.
class WmAux
{
    bool started = false;
    WmRxWatch watch;

  public:
    int16_t peakDbm = -128;
    bool begin(uint32_t frequency, uint8_t sf, uint8_t bandwidth, uint8_t coderate, uint16_t preamble);
    void end() { started = false; }
    bool ready() const { return started; }
    // Collects the interrupt flags raised since the last call. False on a transport/chip fault.
    bool poll(int64_t now);
    // Forgets what was heard so far: after our own transmission.
    bool discard();
    // 1 clear, 0 occupied, -1 transport/chip fault. Six RSSI samples over >=5 ms.
    int assess(int64_t now);
};
