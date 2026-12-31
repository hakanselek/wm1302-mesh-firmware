#ifdef USE_SX1302
#include "SX1302Interface.h"
#include "MeshService.h"
#include "NodeDB.h"
#include "Router.h"
#include "configuration.h"
#include "main.h"
#include "wm1302_frame.h"
#include "wm1302_rx.h"
#include "Throttle.h"
#include "UptimeClock.h"
#include <cstring>
extern "C" {
#include "loragw_aux.h"
}
bool SX1302Interface::init() {
    RadioInterface::init();
    // UNSET is allowed at boot so the user can provision the region through the app.
    if(config.lora.region==meshtastic_Config_LoRaConfig_RegionCode_UNSET)return true;
    return applyConfig();
}
bool SX1302Interface::reconfigure() { pendingConfig=true;return true; }
bool SX1302Interface::applyConfig() {
    RadioInterface::reconfigure();
    radio.end();
    if(config.lora.region!=meshtastic_Config_LoRaConfig_RegionCode_EU_868 || disabled) {
        LOG_WARN("SX1302: select EU_868; radio stopped");return false;
    }
    WmProfile p;
    p.frequency=(uint32_t)(savedFreq*1000.0+0.5)*1000; // Recover kHz grid from float MHz storage.
    p.sf=sf;p.bandwidth=bw==125?BW_125KHZ:bw==250?BW_250KHZ:0;
    p.coderate=cr-4;p.preamble=preambleLength;
    // Never round a requested low power UP to the reference LUT minimum.
    if(power<12){LOG_ERROR("SX1302: power below supported LUT (12 dBm)");return false;}
    p.power=power>17?17:power;p.txEnabled=config.lora.tx_enabled;
#ifdef WM1302_MONITOR
    p.monitor=true;p.txEnabled=false;
#endif
    bool ok=radio.begin(p);
    LOG_INFO("SX1302: configure %s",ok?"OK":"FAILED");return ok||radio.recoveryPending();
}
void SX1302Interface::releaseSending(){if(sendingPacket){packetPool.release(sendingPacket);sendingPacket=nullptr;}}
void SX1302Interface::flush(){scheduledPacket=nullptr;releaseSending();while(!queue.empty())packetPool.release(queue.dequeue());}
ErrorCode SX1302Interface::send(meshtastic_MeshPacket*p) {
    if(p->to==NODENUM_BROADCAST_NO_LORA)return ERRNO_SHOULD_RELEASE;
    if(disabled||!radio.active()||!config.lora.tx_enabled||pendingConfig
#ifdef WM1302_MONITOR
       ||true
#endif
    ){packetPool.release(p);return ERRNO_DISABLED;}
    if(p->which_payload_variant!=meshtastic_MeshPacket_encrypted_tag||p->encrypted.size>MAX_RADIO_PAYLOAD_LEN||!p->from){
        packetPool.release(p);return ERRNO_UNKNOWN;
    }
    if(p->tx_after) {
        uint32_t wait=p->rx_rssi?getTxDelayMsecWeighted(p):getTxDelayMsec();
        p->tx_after=wm_tx_deadline(Time::getMillis(),p->tx_after,wait,2*getTxDelayMsecWeightedWorst(p->rx_snr));
        if(!p->tx_after)p->tx_after=1; // Preserve the upstream normal/late queue marker at wrap.
    }
    auto previousFront=queue.getFront();
    if(!queue.enqueue(p)){packetPool.release(p);return ERRNO_UNKNOWN;}
    if(queue.getFront()!=previousFront)scheduledPacket=nullptr;
    return ERRNO_OK;
}
meshtastic_QueueStatus SX1302Interface::getQueueStatus(){meshtastic_QueueStatus q={};q.free=queue.getFree();q.maxlen=queue.getMaxLen();return q;}
bool SX1302Interface::cancelSending(NodeNum f,PacketId id){auto p=queue.remove(f,id);if(!p)return false;if(p==scheduledPacket)scheduledPacket=nullptr;packetPool.release(p);return true;}
void SX1302Interface::clampToLateRebroadcastWindow(NodeNum f,PacketId id){
    auto p=queue.remove(f,id,true,false);if(!p)return;
    if(p==scheduledPacket)scheduledPacket=nullptr;
    p->tx_after=Time::getMillis()+getTxDelayMsecWeightedWorst(p->rx_snr);
    if(!p->tx_after)p->tx_after=1;
    if(!queue.enqueue(p))packetPool.release(p);
}
bool SX1302Interface::removePendingTXPacket(NodeNum f,PacketId id,uint32_t h){
    auto p=queue.remove(f,id,true,true,h);if(!p)return false;if(p==scheduledPacket)scheduledPacket=nullptr;packetPool.release(p);return true;
}
uint32_t SX1302Interface::getPacketTime(uint32_t n,bool){
    uint8_t b=bw==125?BW_125KHZ:bw==250?BW_250KHZ:0;
    if(n>255||!b||sf<7||sf>12||cr<5||cr>8)return 0;
    return (lora_packet_time_on_air(b,sf,cr-4,preambleLength,false,false,n,nullptr,nullptr,nullptr)+999)/1000;
}
int32_t SX1302Interface::runOnce() {
    if(sendingPacket) {
        int done=radio.pollTx();
        if(done==0)return 10;
        if(done<0){LOG_ERROR("SX1302 TX fault; recovery scheduled, no replay");flush();}
        releaseSending();
    }
    if(pendingConfig){pendingConfig=false;flush();applyConfig();}
    if(!radio.active()) {
        int recovered=radio.recover();
        if(recovered)LOG_WARN("SX1302 recovery attempt %u: %s",radio.recoveryAttempts(),recovered>0?"OK":"FAILED");
        return 100;
    }
    int n=radio.receive(rx,4);
    if(n<0){LOG_ERROR("SX1302 RX fault; recovery scheduled");flush();return 100;}
    for(int i=0;i<n;i++)receivePacket(rx[i]);
    auto p=queue.getFront();
    if(p!=scheduledPacket) {
        scheduledPacket=p;
        if(p)scheduledAt=p->tx_after?p->tx_after:Time::getMillis()+
            ((p->rx_rssi||p->rx_snr)?getTxDelayMsecWeighted(p):getTxDelayMsec());
    }
    if(p&&radio.readyToSend()&&Throttle::deadlinePassed(scheduledAt)) {
        if(disabled||!config.lora.tx_enabled){flush();return 10;}
        int clear=radio.prepareToSend();
        if(clear<0){LOG_ERROR("SX1262 channel check failed; recovery scheduled");flush();return 100;}
        if(!clear){scheduledAt=Time::getMillis()+getTxDelayMsec();return 10;}
        p=queue.dequeue();
        scheduledPacket=nullptr;
        size_t len=beginSending(p);
        // Conservative accounting at attempt, including ambiguous transport failures.
        airTime->logAirtime(TX_LOG,getPacketTime(len));
        if(!radio.send(reinterpret_cast<const uint8_t*>(&radioBuffer),len)){releaseSending();if(!radio.active())flush();}
    }
    return 10;
}
void SX1302Interface::receivePacket(const lgw_pkt_rx_s&p) {
#ifdef WM1302_MONITOR
    LOG_INFO("SX1302 monitor freq=%lu sf=%lu if=%u crc=%u len=%u rssi=%.1f snr=%.1f",
             (unsigned long)p.freq_hz,(unsigned long)p.datarate,p.if_chain,p.status,p.size,p.rssis,p.snr);
    return; // Monitor data NEVER enters the mesh router.
#endif
    uint8_t b=bw==125?BW_125KHZ:BW_250KHZ;
    wm_frame_view h;static_assert(sizeof(PacketHeader)==16,"wire header changed");
    bool accepted=p.status==STAT_CRC_OK&&p.modulation==MOD_LORA&&p.size>=16&&p.size<=255&&
       p.bandwidth==b&&p.datarate==sf&&p.coderate==cr-4&&p.freq_hz==(uint32_t)(savedFreq*1000.0+0.5)*1000&&
       wm_parse_frame(p.payload,p.size,&h)==0;
    const uint32_t duration=wm_rx_airtime(p,preambleLength);
    if(duration)airTime->logAirtime(accepted?RX_LOG:RX_ALL_LOG,duration);
    if(!accepted||!router)return;
    auto mp=packetPool.allocZeroed();if(!mp)return;
    mp->from=h.from;mp->to=h.to;mp->id=h.id;mp->channel=h.channel;
    mp->hop_limit=h.flags&PACKET_FLAGS_HOP_LIMIT_MASK;
    mp->hop_start=(h.flags&PACKET_FLAGS_HOP_START_MASK)>>PACKET_FLAGS_HOP_START_SHIFT;
    mp->want_ack=!!(h.flags&PACKET_FLAGS_WANT_ACK_MASK);mp->via_mqtt=!!(h.flags&PACKET_FLAGS_VIA_MQTT_MASK);
    mp->next_hop=mp->hop_start?h.next_hop:NO_NEXT_HOP_PREFERENCE;
    mp->relay_node=mp->hop_start?h.relay_node:NO_RELAY_NODE;
    mp->rx_rssi=(int32_t)p.rssis;mp->has_rx_rssi=true;mp->rx_snr=p.snr;
    mp->which_payload_variant=meshtastic_MeshPacket_encrypted_tag;
    mp->encrypted.size=h.payload_size;memcpy(mp->encrypted.bytes,h.payload,h.payload_size);
    loraRxPacketObservable.notifyObservers(mp->from);
    deliverToReceiver(mp);
}
#endif
