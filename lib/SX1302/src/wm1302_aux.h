#pragma once
#include <stdint.h>

// Generic SX1262 commands only: no SX1261 patch RAM or regulatory LBT exemption.
class WmAux {
    bool started = false;
  public:
    int16_t peakDbm = -128;
    bool begin(uint32_t frequency, uint8_t sf, uint8_t bandwidth, uint8_t coderate);
    void end() { started = false; }
    // 1 clear, 0 occupied, -1 transport/chip fault. Six RSSI samples over >=5 ms.
    int assess();
};
