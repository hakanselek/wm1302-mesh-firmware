#pragma once
#ifdef USE_SX1302
#include "RadioInterface.h"
#include "MeshPacketQueue.h"
#include "concurrency/OSThread.h"
#include "wm1302_radio.h"
// Runs in Meshtastic's cooperative main task. Do not call from an ISR or another FreeRTOS task.
class SX1302Interface : public RadioInterface, private concurrency::OSThread {
    WmRadio radio;
    MeshPacketQueue queue{MAX_TX_QUEUE};
    lgw_pkt_rx_s rx[4];
    bool pendingConfig = false;
    meshtastic_MeshPacket *scheduledPacket = nullptr;
    uint32_t scheduledAt = 0;
    bool applyConfig();
    void releaseSending();
    void flush();
    void receivePacket(const lgw_pkt_rx_s &p);
    int32_t runOnce() override;
  public:
    SX1302Interface() : OSThread("SX1302",10) {}
    ~SX1302Interface() override { radio.end(); flush(); }
    bool init() override;
    bool reconfigure() override;
    ErrorCode send(meshtastic_MeshPacket *p) override;
    meshtastic_QueueStatus getQueueStatus() override;
    bool cancelSending(NodeNum from,PacketId id) override;
    void clampToLateRebroadcastWindow(NodeNum from,PacketId id) override;
    bool findInTxQueue(NodeNum from,PacketId id) override { return queue.find(from,id); }
    bool removePendingTXPacket(NodeNum from,PacketId id,uint32_t hop_limit_lt) override;
    bool canSleep(bool = false) override { return false; } // Continuous concentrator polling; mains powered node.
    bool sleep() override { radio.end(); flush(); return true; }
    uint32_t getPacketTime(uint32_t n,bool = false) override;
};
#endif
