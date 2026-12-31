#ifdef USE_SX1302
#include "SX1302Interface.h"
#include "MeshService.h"
#include "NodeDB.h"
#include "Router.h"
#include "Throttle.h"
#include "UptimeClock.h"
#include "configuration.h"
#include "error.h"
#include "main.h"
#include "wm1302_frame.h"
#include "wm1302_rx.h"
#include <cstring>

#ifdef WM1302_MONITOR
static constexpr bool MONITOR_ONLY = true;
#else
static constexpr bool MONITOR_ONLY = false;
#endif

static uint8_t halBandwidth(float bwKhz)
{
    return bwKhz == 125 ? BW_125KHZ : bwKhz == 250 ? BW_250KHZ : 0;
}

static uint32_t halFrequency(float freqMhz)
{
    // Undo the float MHz storage. 125 kHz slots sit on half kHz (869.5875 MHz), so a whole-kHz grid would leave the band.
    return (uint32_t)(freqMhz * 10000.0 + 0.5) * 100;
}

// Must run before RadioInterface sees the setting: it would replace an unset power by the region's limit.
static void resolvePower()
{
    const int8_t requested = config.lora.tx_power;
    config.lora.tx_power = WmPower::resolve(requested);
    if (requested > WmPower::MAX_DBM)
        LOG_WARN("SX1302: %d dBm is above the supported %d dBm; using the default %d dBm", requested, WmPower::MAX_DBM,
                 WmPower::DEFAULT_DBM);
}

bool SX1302Interface::init()
{
    resolvePower();
    RadioInterface::init();
    // Always keep the interface: without one, a node whose settings this radio can't use could not be fixed from the app.
    applyConfig();
    return true;
}

bool SX1302Interface::reconfigure()
{
    resolvePower(); // not deferred: the caller saves the settings next
    pendingConfig = true;
    return true;
}

void SX1302Interface::applyConfig()
{
    RadioInterface::reconfigure();
    if (config.lora.region == meshtastic_Config_LoRaConfig_RegionCode_UNSET || disabled) {
        radio.end();
        return;
    }
    if (config.lora.region != meshtastic_Config_LoRaConfig_RegionCode_EU_868) {
        LOG_ERROR("SX1302: only region EU_868 is supported; radio stopped");
        RECORD_CRITICALERROR(meshtastic_CriticalErrorCode_INVALID_RADIO_SETTING);
        radio.end();
        return;
    }

    WmProfile p;
    p.frequency = halFrequency(savedFreq);
    p.sf = sf;
    p.bandwidth = halBandwidth(bw);
    p.coderate = cr - 4;
    p.preamble = preambleLength;
    p.monitor = MONITOR_ONLY;
    p.txEnabled = config.lora.tx_enabled && !MONITOR_ONLY;
    p.power = power;
    if (p.power < WmPower::MIN_DBM) {
        // Never round a requested low power UP to the reference LUT minimum.
        LOG_WARN("SX1302: %d dBm is below the supported %d dBm; receive only", power, WmPower::MIN_DBM);
        p.txEnabled = false;
        p.power = WmPower::MIN_DBM;
    }

    if (radio.update(p)) {
        LOG_DEBUG("SX1302: settings applied without a restart");
        return;
    }
    if (!WmRadio::valid(p)) {
        LOG_ERROR("SX1302: unsupported settings %.3f MHz bw=%.1f sf=%u cr=%u; radio stopped", savedFreq, bw, sf, cr);
        RECORD_CRITICALERROR(meshtastic_CriticalErrorCode_INVALID_RADIO_SETTING);
        radio.end();
        return;
    }
    const bool ok = radio.begin(p);
    LOG_INFO("SX1302: configure %s", ok ? "OK" : "FAILED, will retry");
}

void SX1302Interface::releaseSending()
{
    if (sendingPacket) {
        packetPool.release(sendingPacket);
        sendingPacket = nullptr;
    }
}

void SX1302Interface::flush()
{
    scheduledPacket = nullptr;
    releaseSending();
    while (!queue.empty())
        packetPool.release(queue.dequeue());
}

ErrorCode SX1302Interface::send(meshtastic_MeshPacket *p)
{
    if (p->to == NODENUM_BROADCAST_NO_LORA)
        return ERRNO_SHOULD_RELEASE;
    // A reply to the very settings change that is pending waits in the queue rather than being refused.
    if (disabled || !config.lora.tx_enabled || !(radio.canTransmit() || pendingConfig)) {
        packetPool.release(p);
        return ERRNO_DISABLED;
    }
    if (p->which_payload_variant != meshtastic_MeshPacket_encrypted_tag || p->encrypted.size > MAX_RADIO_PAYLOAD_LEN ||
        !p->from) {
        packetPool.release(p);
        return ERRNO_UNKNOWN;
    }
    if (p->tx_after) {
        const uint32_t wait = p->rx_rssi ? getTxDelayMsecWeighted(p) : getTxDelayMsec();
        // Preserve the upstream normal/late queue marker at wrap.
        p->tx_after =
            Time::skipZero(wm_tx_deadline(Time::getMillis(), p->tx_after, wait, 2 * getTxDelayMsecWeightedWorst(p->rx_snr)));
    }
    printPacket("enqueue for send", p);
    const auto previousFront = queue.getFront();
    if (!queue.enqueue(p)) {
        packetPool.release(p);
        return ERRNO_UNKNOWN;
    }
    if (queue.getFront() != previousFront)
        scheduledPacket = nullptr;
    return ERRNO_OK;
}

meshtastic_QueueStatus SX1302Interface::getQueueStatus()
{
    meshtastic_QueueStatus q = {};
    q.free = queue.getFree();
    q.maxlen = queue.getMaxLen();
    return q;
}

bool SX1302Interface::releaseCancelled(meshtastic_MeshPacket *p)
{
    if (!p)
        return false;
    if (p == scheduledPacket)
        scheduledPacket = nullptr;
    packetPool.release(p);
    return true;
}

bool SX1302Interface::cancelSending(NodeNum from, PacketId id)
{
    return releaseCancelled(queue.remove(from, id));
}

bool SX1302Interface::cancelSendingTo(NodeNum from, PacketId id, NodeNum to)
{
    return releaseCancelled(queue.remove(from, id, true, true, 0, to));
}

bool SX1302Interface::removePendingTXPacket(NodeNum from, PacketId id, uint32_t hop_limit_lt)
{
    return releaseCancelled(queue.remove(from, id, true, true, hop_limit_lt));
}

void SX1302Interface::clampToLateRebroadcastWindow(NodeNum from, PacketId id)
{
    auto p = queue.remove(from, id, true, false);
    if (!p)
        return;
    if (!shouldRebroadcastEarlyLikeRouter(p)) { // an early slot is kept, a late relay would defeat its purpose
        if (p == scheduledPacket)
            scheduledPacket = nullptr;
        p->tx_after = Time::timerEndsAtMillis(getTxDelayMsecWeightedWorst(p->rx_snr));
    }
    if (!queue.enqueue(p))
        releaseCancelled(p);
}

bool SX1302Interface::usesPin(uint32_t pin) const
{
    for (uint32_t used : {WM1302_SCK, WM1302_MISO, WM1302_MOSI, WM1302_CS, WM1302_RESET, WM1302_AUX_CS, WM1302_AUX_RESET,
                          WM1302_AUX_BUSY, WM1302_SDA, WM1302_SCL}) {
        if (used == pin)
            return true;
    }
    return false;
}

int32_t SX1302Interface::runOnce()
{
    if (sendingPacket) {
        const int done = radio.pollTx();
        if (done == 0)
            return POLL_MS;
        if (done < 0)
            LOG_ERROR("SX1302 TX fault; recovery scheduled, no replay");
        releaseSending();
    }
    if (pendingConfig) {
        pendingConfig = false;
        applyConfig();
    }
    if (!radio.active()) {
        const int recovered = radio.recover();
        if (recovered)
            LOG_WARN("SX1302 recovery attempt %u: %s", radio.recoveryAttempts(), recovered > 0 ? "OK" : "FAILED");
        if (recovered < 0 || !(radio.active() || radio.recoveryPending()))
            flush(); // a long outage: what is queued would be stale by the time it ends
        return radio.active() ? POLL_MS : OFFLINE_POLL_MS;
    }

    const int n = radio.receive(rx, sizeof(rx) / sizeof(rx[0]));
    if (n < 0) {
        LOG_ERROR("SX1302 RX fault; recovery scheduled");
        return OFFLINE_POLL_MS;
    }
    for (int i = 0; i < n; i++)
        receivePacket(rx[i]);

    if (radio.channelCheckFailing() != channelCheckFailing) {
        channelCheckFailing = !channelCheckFailing;
        if (channelCheckFailing)
            LOG_ERROR("SX1302: channel check radio (SX1262) does not answer, check BUSY/RESET/CS; receive only");
        else if (radio.canTransmit())
            LOG_INFO("SX1302: channel check radio (SX1262) is back; transmit enabled");
    }

    serviceTxQueue();
    return POLL_MS;
}

void SX1302Interface::serviceTxQueue()
{
    auto p = queue.getFront();
    if (p != scheduledPacket) {
        scheduledPacket = p;
        if (p)
            scheduledAt = p->tx_after
                              ? p->tx_after
                              : Time::getMillis() + ((p->rx_rssi || p->rx_snr) ? getTxDelayMsecWeighted(p) : getTxDelayMsec());
    }
    if (!p)
        return;
    if (disabled || !config.lora.tx_enabled || !radio.canTransmit()) {
        LOG_WARN("SX1302: transmitter unavailable, drop queued packets");
        flush();
        return;
    }
    if (!Throttle::deadlinePassed(scheduledAt) || !radio.readyToSend(p->encrypted.size + sizeof(PacketHeader)))
        return;
    if (radio.prepareToSend(p->encrypted.size + sizeof(PacketHeader)) != 1) {
        scheduledAt = Time::getMillis() + getTxDelayMsec(); // channel busy: back off again
        return;
    }

    p = queue.dequeue();
    scheduledPacket = nullptr;
    const size_t len = beginSending(p);
    // Nothing that can block, logging included, belongs between the channel check and this call.
    const bool sent = radio.send(reinterpret_cast<const uint8_t *>(&radioBuffer), len);
    if (!sent && radio.active()) { // the clearance expired before anything was keyed up: try again
        sendingPacket = nullptr;
        if (!queue.enqueue(p))
            packetPool.release(p);
        return;
    }
    // Conservative accounting at attempt, including ambiguous transport failures.
    airTime->logAirtime(TX_LOG, getPacketTime(len));
    if (!sent) {
        LOG_ERROR("SX1302 send failed; recovery scheduled");
        releaseSending();
        return;
    }
    printPacket("Started Tx", p);
}

void SX1302Interface::receivePacket(const lgw_pkt_rx_s &p)
{
    if (MONITOR_ONLY) {
        LOG_INFO("SX1302 monitor freq=%lu sf=%lu if=%u crc=%u len=%u rssi=%.1f snr=%.1f", (unsigned long)p.freq_hz,
                 (unsigned long)p.datarate, p.if_chain, p.status, p.size, p.rssis, p.snr);
        return; // Monitor data NEVER enters the mesh router.
    }
    static_assert(sizeof(PacketHeader) == 16, "wire header changed");
    wm_frame_view h;
    // Any coding rate is fine: the explicit header states it, and peers may use a custom one.
    const bool accepted = p.status == STAT_CRC_OK && p.modulation == MOD_LORA && p.bandwidth == halBandwidth(bw) &&
                          p.datarate == sf && p.freq_hz == halFrequency(savedFreq) && wm_parse_frame(p.payload, p.size, &h) == 0;
    const uint32_t duration = wm_rx_airtime(p, preambleLength);
    if (duration)
        airTime->logAirtime(accepted ? RX_LOG : RX_ALL_LOG, duration);
    if (!accepted) {
        LOG_DEBUG("SX1302: ignore rx packet, status=0x%02x len=%u rssi=%.1f snr=%.1f", p.status, p.size, p.rssis, p.snr);
        return;
    }
    if (!router)
        return;
    auto mp = packetPool.allocZeroed();
    if (!mp)
        return;
    mp->from = h.from;
    mp->to = h.to;
    mp->id = h.id;
    mp->channel = h.channel;
    mp->hop_limit = h.flags & PACKET_FLAGS_HOP_LIMIT_MASK;
    mp->hop_start = (h.flags & PACKET_FLAGS_HOP_START_MASK) >> PACKET_FLAGS_HOP_START_SHIFT;
    mp->want_ack = !!(h.flags & PACKET_FLAGS_WANT_ACK_MASK);
    mp->via_mqtt = !!(h.flags & PACKET_FLAGS_VIA_MQTT_MASK);
    mp->next_hop = mp->hop_start ? h.next_hop : NO_NEXT_HOP_PREFERENCE;
    mp->relay_node = mp->hop_start ? h.relay_node : NO_RELAY_NODE;
    mp->rx_rssi = (int32_t)p.rssis;
    mp->has_rx_rssi = true;
    mp->rx_snr = p.snr;
    mp->which_payload_variant = meshtastic_MeshPacket_encrypted_tag;
    mp->encrypted.size = h.payload_size;
    memcpy(mp->encrypted.bytes, h.payload, h.payload_size);
    printPacket("Lora RX", mp);
    loraRxPacketObservable.notifyObservers(mp->from);
    deliverToReceiver(mp);
}
#endif
