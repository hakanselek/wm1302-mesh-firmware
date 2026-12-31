#pragma once
#include <stdint.h>

// Delays must stay below half the uint32_t clock range. Add jitter once per enqueue.
inline uint32_t wm_tx_deadline(uint32_t now, uint32_t requested, uint32_t jitter, uint32_t cap) {
    int32_t ahead = requested ? (int32_t)(requested - now) : 0;
    uint64_t delay = (ahead > 0 ? (uint32_t)ahead : 0) + (uint64_t)jitter;
    return now + (uint32_t)(delay > cap ? cap : delay);
}

// A bounded retry budget is reset only by explicit configuration, not by a brief recovery.
struct WmRecovery {
    uint8_t attempts = 0;
    bool pending = false;
    int64_t due = 0;
    void reset() { attempts = 0; pending = false; due = 0; }
    void fault(int64_t now) {
        pending = attempts < 5;
        due = now + ((int64_t)1000000 << attempts);
    }
    bool take(int64_t now) {
        if (!pending || now < due) return false;
        pending = false;
        ++attempts;
        return true;
    }
};
