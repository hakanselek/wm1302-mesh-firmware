#pragma once
#include <stdint.h>
#include <stddef.h>
#include "wm1302_aux.h"
#include "wm1302_board.h"
#include "wm1302_policy.h"
extern "C" {
#include "loragw_hal.h"
}
// All calls, including the HAL, belong to ONE task. HAL global state is not reentrant.
struct WmProfile {
    uint32_t frequency = 869525000;
    uint8_t sf = 11;
    uint8_t bandwidth = BW_250KHZ;
    uint8_t coderate = CR_LORA_4_5;
    uint16_t preamble = 16;
    int8_t power = 12;
    bool monitor = false;
    bool txEnabled = false;
    bool channelCheck = WM1302_AUX_ENABLE;
};
class WmRadio {
    WmProfile profile;
    bool started = false;
    bool transmitting = false;
    int64_t txDeadline = 0, nextTx = 0;
    int64_t clearUntil = 0;
    WmAux aux;
    WmRecovery recovery;
    bool start();
    void stop();
  public:
    bool begin(const WmProfile &p);
    void end();
    void fault();
    // 1 recovered, 0 no attempt, -1 attempt failed; at most five attempts per configuration.
    int recover();
    uint8_t recoveryAttempts() const { return recovery.attempts; }
    bool recoveryPending() const { return recovery.pending; }
    int prepareToSend(); // 1 clear/ready, 0 occupied/holdoff, -1 fault
    int16_t channelRssi() const { return aux.peakDbm; }
    int receive(lgw_pkt_rx_s *packets, uint8_t count);
    bool send(const uint8_t *data, size_t size);
    // 0 busy, 1 finished/idle, -1 hardware error/timeout (radio stops).
    int pollTx();
    bool readyToSend() const;
    bool active() const { return started; }
    uint32_t airtime(size_t size) const;
    static bool valid(const WmProfile &p);
};
