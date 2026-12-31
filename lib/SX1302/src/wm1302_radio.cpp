#include "wm1302_radio.h"
#include "wm1302_platform.h"
#include <esp_timer.h>
#include <string.h>
extern "C" {
#include "loragw_aux.h"
#include "loragw_reg.h"
}
bool WmRadio::valid(const WmProfile &p)
{
    // This experimental mesh TX profile is restricted to the EU_868 250 kHz sub-band.
    uint32_t bw = p.bandwidth == BW_125KHZ ? 125000 : p.bandwidth == BW_250KHZ ? 250000 : 0;
    return bw && p.frequency >= 869400000 + bw / 2 && p.frequency <= 869650000 - bw / 2 && p.sf >= 7 && p.sf <= 12 &&
           p.coderate >= 1 && p.coderate <= 4 && p.preamble >= 8 && p.preamble <= 32 && p.power >= WmPower::MIN_DBM &&
           p.power <= WmPower::MAX_DBM && !(p.monitor && p.txEnabled);
}
bool WmRadio::begin(const WmProfile &p)
{
    end();
    if (!valid(p))
        return false;
    profile = p;
    if (start())
        return true;
    fault();
    return false;
}
bool WmRadio::update(const WmProfile &p)
{
    if (!started || !valid(p) || p.frequency != profile.frequency || p.sf != profile.sf || p.bandwidth != profile.bandwidth ||
        p.preamble != profile.preamble || p.monitor != profile.monitor || p.txEnabled != profile.txEnabled ||
        p.channelCheck != profile.channelCheck)
        return false;
    // Both are parameters of each transmission; reception reads the coding rate from the frame header.
    profile.power = p.power;
    profile.coderate = p.coderate;
    return true;
}
bool WmRadio::start()
{
    const WmProfile &p = profile;
    if (wm_platform_begin())
        return false;
    wm_reset();
    lgw_conf_board_s b = {};
    b.com_type = LGW_COM_SPI;
    strcpy(b.com_path, "wm1302");
    b.clksrc = 0;
    if (lgw_board_setconf(&b))
        return false;
    for (uint8_t i = 0; i < 2; i++) {
        lgw_conf_rxrf_s r = {};
        r.enable = true;
        r.type = LGW_RADIO_TYPE_SX1250;
        r.freq_hz = p.monitor ? (i == 0 ? 867500000 : 868500000) : p.frequency;
        r.rssi_offset = -215.4f; // Semtech reference value, NOT calibrated for this WM1302 specimen.
        r.tx_enable = i == 0 && p.txEnabled;
        if (lgw_rxrf_setconf(i, &r))
            return false;
    }
    // Semtech's SX1250 reference table, NOT measured on this module. From 18 dBm on the external amplifier is switched in.
    lgw_tx_gain_lut_s lut = {};
    static constexpr uint8_t idx[] = {15, 16, 17, 19, 20, 22, 1, 2, 3, 4, 5, 6, 7, 9, 11};
    static_assert(sizeof(idx) == WmPower::MAX_DBM - WmPower::MIN_DBM + 1, "one setting per dBm");
    lut.size = sizeof(idx);
    for (uint8_t i = 0; i < lut.size; i++) {
        lut.lut[i].rf_power = WmPower::MIN_DBM + i;
        lut.lut[i].pa_gain = lut.lut[i].rf_power >= 18;
        lut.lut[i].mix_gain = 10;
        lut.lut[i].pwr_idx = idx[i];
    }
    if (lgw_txgain_setconf(0, &lut))
        return false;
    for (uint8_t i = 0; i < 10; i++) {
        lgw_conf_rxif_s c = {};
        if (p.monitor && i < 8) {
            const int32_t offsets[] = {-400000, -200000, 0, -400000, -200000, 0, 200000, 400000};
            c.enable = true;
            c.rf_chain = i < 3 ? 1 : 0;
            c.freq_hz = offsets[i];
            c.bandwidth = BW_125KHZ;
            c.datarate = DR_LORA_SF7;
        } else if (i == 8) {
            // Service modem supports one SF at 125/250 kHz; LongFast needs 250 kHz.
            c.enable = !p.monitor;
            c.rf_chain = 0;
            c.bandwidth = p.bandwidth;
            c.datarate = p.sf;
        }
        if (lgw_rxif_setconf(i, &c))
            return false;
    }
    lgw_conf_demod_s demod = {};
    demod.multisf_datarate = 0xfc; // SF7..12, exclude SF5/SF6 for custom syncword.
    if (lgw_demod_setconf(&demod))
        return false;
    lgw_conf_sx1261_s auxConfig = {};
    if (lgw_sx1261_setconf(&auxConfig))
        return false;
    if (lgw_start()) {
        lgw_stop();
        return false;
    }
    started = true;
    const int64_t now = esp_timer_get_time();
    recovery.started(now);
    healthDue = now + HEALTH_CHECK_US;
    rxErrors = 0;
    auxDue = now; // auxFailures carries over: only an answer from the chip clears it
    serviceAux(now);
    return true;
}
void WmRadio::end()
{
    stop();
    recovery.reset();
}
void WmRadio::stop()
{
    if (started)
        lgw_stop();
    started = false;
    transmitting = false;
    clearUntil = 0;
    aux.end();
}
void WmRadio::fault()
{
    stop();
    recovery.fault(esp_timer_get_time());
}
int WmRadio::recover()
{
    if (started || !recovery.take(esp_timer_get_time()))
        return 0;
    if (start())
        return 1;
    fault();
    return -1;
}
bool WmRadio::startAux()
{
    if (aux.begin(profile.frequency, profile.sf, profile.bandwidth, profile.coderate, profile.preamble)) {
        auxFailures = 0;
        return true;
    }
    // The concentrator keeps receiving meanwhile. An absent chip costs 0.1 s per attempt, so back off to one a minute.
    if (auxFailures < UINT8_MAX)
        ++auxFailures;
    auxDue = esp_timer_get_time() + (auxFailures <= 5 ? (int64_t)1000000 << auxFailures : 60000000);
    return false;
}
void WmRadio::serviceAux(int64_t now)
{
    if (!profile.txEnabled || !profile.channelCheck)
        return;
    if (aux.ready())
        aux.poll(now);
    else if (now >= auxDue)
        startAux();
}
bool WmRadio::configurationIntact()
{
    // A programmed register whose reset value differs: catches a dead bus and a concentrator that lost power.
    int32_t value;
    for (uint8_t i = 0; i < 2; i++) {
        if (lgw_reg_r(SX1302_REG_RX_TOP_FRAME_SYNCH1_SF7TO12_PEAK2_POS_SF7TO12, &value) == LGW_REG_SUCCESS &&
            (value & 0x1f) == 22)
            return true;
    }
    return false;
}
int WmRadio::prepareToSend(size_t size)
{
    clearUntil = 0;
    if (!readyToSend(size))
        return 0;
    if (profile.channelCheck) {
        int result = aux.assess(esp_timer_get_time());
        if (result < 0)
            startAux(); // restart the small radio only, then judge the channel afresh
        if (result != 1)
            return 0;
    }
    clearUntil = esp_timer_get_time() + 20000;
    return 1;
}
int WmRadio::receive(lgw_pkt_rx_s *p, uint8_t n)
{
    if (!started || !p || !n)
        return -1;
    if (transmitting)
        return 0;
    const int64_t now = esp_timer_get_time();
    if (now >= healthDue) {
        healthDue = now + HEALTH_CHECK_US;
        if (!configurationIntact()) {
            fault();
            return -1;
        }
    }
    serviceAux(now);
    int result = lgw_receive(n, p);
    if (result >= 0) {
        rxErrors = 0;
        return result;
    }
    // One garbled SPI read is not worth a 2.7 s restart while the chip still holds its configuration.
    if (++rxErrors < RX_ERRORS_TO_FAULT && configurationIntact())
        return 0;
    fault();
    return -1;
}
uint32_t WmRadio::airtime(size_t size) const
{
    if (size > 255)
        return 0;
    return (lora_packet_time_on_air(profile.bandwidth, profile.sf, profile.coderate, profile.preamble, false, false, size,
                                    nullptr, nullptr, nullptr) +
            999) /
           1000;
}
bool WmRadio::channelCheckFailing() const
{
    return started && profile.txEnabled && profile.channelCheck && !aux.ready() && auxFailures >= AUX_FAILURES_BLOCK_TX;
}
bool WmRadio::canTransmit() const
{
    return started && profile.txEnabled && !profile.monitor && !channelCheckFailing();
}
bool WmRadio::readyToSend(size_t size)
{
    return started && !transmitting && profile.txEnabled && !profile.monitor && (!profile.channelCheck || aux.ready()) &&
           duty.allows(esp_timer_get_time(), (int64_t)airtime(size) * 1000);
}
bool WmRadio::send(const uint8_t *data, size_t size)
{
    if (!data || size < 16 || size > 255 || !readyToSend(size))
        return false;
    if (profile.channelCheck && (!clearUntil || esp_timer_get_time() >= clearUntil))
        return false;
    clearUntil = 0;
    lgw_pkt_tx_s p = {};
    p.freq_hz = profile.frequency;
    p.tx_mode = IMMEDIATE;
    p.rf_chain = 0;
    p.rf_power = profile.power;
    p.modulation = MOD_LORA;
    p.bandwidth = profile.bandwidth;
    p.datarate = profile.sf;
    p.coderate = profile.coderate;
    p.preamble = profile.preamble;
    p.size = size;
    memcpy(p.payload, data, size);
    // Charge attempted airtime conservatively, even if the transport fails after a trigger write.
    int64_t now = esp_timer_get_time(), duration = (int64_t)airtime(size) * 1000;
    duty.charge(now, duration);
    txDeadline = now + duration + 2000000;
    if (lgw_send(&p)) {
        fault();
        return false;
    }
    transmitting = true;
    return true;
}
int WmRadio::pollTx()
{
    if (!started)
        return -1;
    if (!transmitting)
        return 1;
    uint8_t status;
    if (lgw_status(0, TX_STATUS, &status)) {
        fault();
        return -1;
    }
    if (status == TX_FREE) {
        transmitting = false;
        if (aux.ready())
            aux.discard(); // it heard us
        return 1;
    }
    // Any other state, a transitional one included, is still transmitting until the deadline says otherwise.
    if (esp_timer_get_time() > txDeadline) {
        fault();
        return -1;
    }
    return 0;
}
