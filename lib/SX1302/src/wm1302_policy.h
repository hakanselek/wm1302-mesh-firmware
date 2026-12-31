#pragma once
#include <stdint.h>

// Delays must stay below half the uint32_t clock range. Add jitter once per enqueue.
inline uint32_t wm_tx_deadline(uint32_t now, uint32_t requested, uint32_t jitter, uint32_t cap)
{
    int32_t ahead = requested ? (int32_t)(requested - now) : 0;
    uint64_t delay = (ahead > 0 ? (uint32_t)ahead : 0) + (uint64_t)jitter;
    return now + (uint32_t)(delay > cap ? cap : delay);
}

// Transmit power. The default is the most the module gives without its external amplifier.
struct WmPower {
    static constexpr int8_t MIN_DBM = 12;
    static constexpr int8_t DEFAULT_DBM = 17;
    static constexpr int8_t MAX_DBM = 26;

    static constexpr int8_t resolve(int8_t requested)
    {
        return requested == 0 ? DEFAULT_DBM : requested > MAX_DBM ? MAX_DBM : requested;
    }
    // Earlier firmware saved the region's limit (27 or 30 dBm) when no power was chosen, so at boot that is not a choice.
    static constexpr int8_t resolveSaved(int8_t saved) { return saved > MAX_DBM ? DEFAULT_DBM : resolve(saved); }
};

// 10% duty cycle over any one-hour window: 36 s of burst + 9% refill (324 s/h) can never exceed 360 s.
struct WmDutyBudget {
    static constexpr int64_t BURST_US = 36000000;
    static constexpr int64_t REFILL_PERCENT = 9;
    int64_t level = BURST_US;
    int64_t updated = 0;

    void refill(int64_t now)
    {
        if (now <= updated)
            return;
        const int64_t gain = (now - updated) * REFILL_PERCENT / 100;
        level = gain > BURST_US - level ? BURST_US : level + gain;
        updated = now;
    }
    bool allows(int64_t now, int64_t airtime)
    {
        refill(now);
        return level >= airtime;
    }
    void charge(int64_t now, int64_t airtime)
    {
        refill(now);
        level -= airtime;
    }
};

// Restart schedule after a fault: 1, 2, 4, 8, 16 s, then every 5 minutes. The count is forgiven by an explicit
// configuration or by 10 minutes of healthy running, not by a brief recovery.
struct WmRecovery {
    static constexpr uint8_t FAST_ATTEMPTS = 5;
    static constexpr int64_t SLOW_RETRY_US = 300000000;
    static constexpr int64_t HEALTHY_US = 600000000;
    uint8_t attempts = 0;
    bool pending = false;
    bool up = false;
    int64_t due = 0;
    int64_t upSince = 0;

    void reset()
    {
        attempts = 0;
        pending = false;
        up = false;
        due = 0;
    }
    void started(int64_t now)
    {
        up = true;
        upSince = now;
    }
    void fault(int64_t now)
    {
        if (up && now - upSince >= HEALTHY_US)
            attempts = 0;
        up = false;
        pending = true;
        due = now + (attempts < FAST_ATTEMPTS ? (int64_t)1000000 << attempts : SLOW_RETRY_US);
    }
    bool take(int64_t now)
    {
        if (!pending || now < due)
            return false;
        pending = false;
        if (attempts < UINT8_MAX)
            ++attempts;
        return true;
    }
};

// Tells a LoRa frame in progress from SX126x interrupt flags, well below what an RSSI threshold can see.
struct WmRxWatch {
    static constexpr uint16_t RX_DONE = 1 << 1;
    static constexpr uint16_t PREAMBLE = 1 << 2;
    static constexpr uint16_t HEADER_VALID = 1 << 4;
    static constexpr uint16_t HEADER_ERROR = 1 << 5;
    static constexpr uint16_t CRC_ERROR = 1 << 6;
    static constexpr uint16_t FRAME_ENDED = RX_DONE | HEADER_ERROR | CRC_ERROR;
    static constexpr uint16_t ALL = FRAME_ENDED | PREAMBLE | HEADER_VALID;

    int64_t headerGrace = 0; // from a preamble sighting to its header
    int64_t frameMax = 0;    // longest frame on air
    int64_t preambleAt = 0, holdStart = 0, headerAt = 0;
    bool preambleSeen = false, headerSeen = false;

    void configure(int64_t grace, int64_t longestFrame)
    {
        headerGrace = grace;
        frameMax = longestFrame;
        clear();
    }
    void clear() { preambleSeen = headerSeen = false; }
    void note(uint16_t irq, int64_t now)
    {
        if (irq & FRAME_ENDED) {
            clear();
        } else if (irq & HEADER_VALID) {
            headerSeen = true;
            headerAt = now;
            preambleSeen = false;
            return;
        }
        if (irq & PREAMBLE) {
            if (!preambleSeen || now - preambleAt >= headerGrace)
                holdStart = now;
            preambleSeen = true;
            preambleAt = now;
        }
    }
    // Noise raises lone preambles too: a run of them that never yields a header stops counting after two graces.
    bool busy(int64_t now) const
    {
        return (headerSeen && now - headerAt < frameMax) ||
               (preambleSeen && now - preambleAt < headerGrace && now - holdStart < 2 * headerGrace);
    }
};
