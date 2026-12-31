#pragma once
#include "wm1302_aux.h"
#include "wm1302_board.h"
#include "wm1302_policy.h"
#include <stddef.h>
#include <stdint.h>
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
class WmRadio
{
    static constexpr int64_t HEALTH_CHECK_US = 5000000;
    static constexpr uint8_t AUX_FAILURES_BLOCK_TX = 3;
    static constexpr uint8_t RX_ERRORS_TO_FAULT = 5;
    WmProfile profile;
    bool started = false;
    bool transmitting = false;
    int64_t txDeadline = 0;
    int64_t clearUntil = 0;
    int64_t healthDue = 0;
    int64_t auxDue = 0;
    uint8_t auxFailures = 0;
    uint8_t rxErrors = 0;
    WmAux aux;
    WmRecovery recovery;
    WmDutyBudget duty; // outlives reconfiguration and recovery on purpose
    bool start();
    void stop();
    bool startAux();
    void serviceAux(int64_t now);
    bool configurationIntact();

  public:
    // Full restart (about 2.5 s); see update() for the changes that do not need one.
    bool begin(const WmProfile &p);
    // Applies p to the running radio. False if it needs begin().
    bool update(const WmProfile &p);
    void end();
    void fault();
    // 1 recovered, 0 no attempt, -1 attempt failed.
    int recover();
    uint8_t recoveryAttempts() const { return recovery.attempts; }
    bool recoveryPending() const { return recovery.pending; }
    int prepareToSend(size_t size); // 1 clear/ready, 0 occupied/holdoff, -1 fault
    int16_t channelRssi() const { return aux.peakDbm; }
    int receive(lgw_pkt_rx_s *packets, uint8_t count);
    bool send(const uint8_t *data, size_t size);
    // 0 busy, 1 finished/idle, -1 hardware error/timeout (radio stops).
    int pollTx();
    bool readyToSend(size_t size);
    // False while this radio can only listen: by profile, or because the channel check hardware does not answer.
    bool canTransmit() const;
    // The channel check chip has stopped answering, so transmission is blocked although it is wanted.
    bool channelCheckFailing() const;
    bool active() const { return started; }
    uint32_t airtime(size_t size) const;
    static bool valid(const WmProfile &p);
};
