#pragma once
#ifdef USE_SX1302
#include "MeshPacketQueue.h"
#include "RadioInterface.h"
#include "concurrency/OSThread.h"
#include "wm1302_radio.h"

// Runs in Meshtastic's cooperative main task. Do not call from an ISR or another FreeRTOS task.
class SX1302Interface : public RadioInterface, private concurrency::OSThread
{
    static constexpr int32_t POLL_MS = 10;
    static constexpr int32_t OFFLINE_POLL_MS = 100;

    WmRadio radio;
    MeshPacketQueue queue{MAX_TX_QUEUE};
    lgw_pkt_rx_s rx[4];
    bool pendingConfig = false;
    bool channelCheckFailing = false;
    meshtastic_MeshPacket *scheduledPacket = nullptr;
    uint32_t scheduledAt = 0;

    void applyConfig();
    bool releaseCancelled(meshtastic_MeshPacket *p);
    void releaseSending();
    void flush();
    void receivePacket(const lgw_pkt_rx_s &p);
    void serviceTxQueue();
    int32_t runOnce() override;

  public:
    SX1302Interface() : OSThread("SX1302", POLL_MS) {}
    ~SX1302Interface() override
    {
        radio.end();
        flush();
    }
    bool init() override;
    bool reconfigure() override;
    ErrorCode send(meshtastic_MeshPacket *p) override;
    meshtastic_QueueStatus getQueueStatus() override;
    bool cancelSending(NodeNum from, PacketId id) override;
    bool cancelSendingTo(NodeNum from, PacketId id, NodeNum to) override;
    void clampToLateRebroadcastWindow(NodeNum from, PacketId id) override;
    bool findInTxQueue(NodeNum from, PacketId id) override { return queue.find(from, id); }
    bool removePendingTXPacket(NodeNum from, PacketId id, uint32_t hop_limit_lt) override;
    // Continuous concentrator polling rules out light sleep; a shutdown only waits for a packet on air.
    bool canSleep(bool deepSleep = false) override { return deepSleep && !sendingPacket; }
    bool sleep() override
    {
        radio.end();
        flush();
        return true;
    }
    bool usesPin(uint32_t pin) const override;
    uint32_t getPacketTime(uint32_t totalPacketLen, bool = false) override { return computeTimeOnAirMsec(totalPacketLen); }
};
#endif
