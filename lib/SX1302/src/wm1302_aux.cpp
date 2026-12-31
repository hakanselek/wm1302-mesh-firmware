#include "wm1302_aux.h"
#include "wm1302_board.h"
#include "wm1302_platform.h"
extern "C" {
#include "loragw_aux.h"
#include "loragw_hal.h"
}
static bool command(uint8_t op, const uint8_t *data, size_t n)
{
    return wm_aux_command(op, data, n, nullptr, 0) == 0;
}
static bool receiving()
{
    uint8_t status = 0;
    return wm_aux_command(0xc0, nullptr, 0, &status, 1) == 0 && ((status >> 4) & 7) == 5;
}
bool WmAux::begin(uint32_t frequency, uint8_t sf, uint8_t bandwidth, uint8_t coderate, uint16_t preamble)
{
    started = false;
    if (frequency < 863000000 || frequency > 870000000 || sf < 7 || sf > 12 ||
        (bandwidth != BW_125KHZ && bandwidth != BW_250KHZ) || coderate < 1 || coderate > 4)
        return false;
    if (wm_aux_reset())
        return false;
    const uint8_t zero = 0, lora = 1, cal = 0x7f, image[] = {0xd7, 0xdb};
    if (!command(0x80, &zero, 1) || !command(0x96, &zero, 1))
        return false; // STDBY_RC, LDO
#if WM1302_AUX_TCXO_VOLTAGE >= 0
    const uint8_t tcxo[] = {WM1302_AUX_TCXO_VOLTAGE, 0, 1, 0x40}; // 5 ms at 64 ticks/ms
    if (!command(0x97, tcxo, sizeof(tcxo)))
        return false;
#endif
    const uint8_t rfSwitch = WM1302_AUX_DIO2_RF_SWITCH;
    if (!command(0x9d, &rfSwitch, 1) || !command(0x89, &cal, 1) || !command(0x98, image, 2) || !command(0x8a, &lora, 1))
        return false;
    const uint32_t frf = ((uint64_t)frequency << 25) / 32000000;
    const uint8_t f[] = {(uint8_t)(frf >> 24), (uint8_t)(frf >> 16), (uint8_t)(frf >> 8), (uint8_t)frf};
    const uint8_t mod[] = {sf, (uint8_t)(bandwidth == BW_125KHZ ? 4 : 5), coderate,
                           (uint8_t)((bandwidth == BW_125KHZ && sf >= 11) || sf == 12)};
    const uint8_t packet[] = {(uint8_t)(preamble >> 8), (uint8_t)preamble, 0, 255, 1, 0}; // explicit header, normal IQ
    const uint8_t syncWord[] = {0x07, 0x40, 0x24, 0xb4};                                  // 0x2B: headers latch for our mesh only
    const uint8_t irq[] = {0, (uint8_t)WmRxWatch::ALL, 0, 0, 0, 0, 0, 0};                 // latched, no DIO routed
    const uint8_t continuous[] = {255, 255, 255};
    if (!command(0x86, f, 4) || !command(0x8b, mod, 4) || !command(0x8c, packet, 6) || !command(0x0d, syncWord, 4) ||
        !command(0x08, irq, 8) || !command(0x82, continuous, 3))
        return false;
    wait_ms(2);
    if (!receiving())
        return false;

    const int64_t symbolUs = ((int64_t)8 << sf) / (bandwidth == BW_125KHZ ? 1 : 2);
    watch.configure(symbolUs * (preamble + 15),
                    lora_packet_time_on_air(bandwidth, sf, CR_LORA_4_8, preamble, false, false, 255, nullptr, nullptr, nullptr));
    started = true;
    return discard();
}
bool WmAux::poll(int64_t now)
{
    uint8_t irq[2] = {0, 0};
    if (!started || wm_aux_command(0x12, nullptr, 0, irq, 2)) {
        started = false;
        return false;
    }
    const uint16_t flags = ((uint16_t)irq[0] << 8 | irq[1]) & WmRxWatch::ALL;
    if (!flags)
        return true;
    if (!command(0x02, irq, 2)) {
        started = false;
        return false;
    }
    watch.note(flags, now);
    return true;
}
bool WmAux::discard()
{
    const uint8_t all[] = {0xff, 0xff};
    watch.clear();
    if (started && !command(0x02, all, 2))
        started = false;
    return started;
}
int WmAux::assess(int64_t now)
{
    if (!poll(now))
        return -1;
    if (watch.busy(now))
        return 0;
    if (!receiving()) {
        started = false;
        return -1;
    }
    peakDbm = -128;
    for (unsigned i = 0; i < 6; ++i) {
        uint8_t rssi = 0;
        // 0/255 are treated as absent/stuck bus, never as permission to transmit.
        if (wm_aux_command(0x15, nullptr, 0, &rssi, 1) || rssi == 0 || rssi == 255) {
            started = false;
            return -1;
        }
        const int16_t dbm = -(int16_t)rssi / 2;
        if (dbm > peakDbm)
            peakDbm = dbm;
        if (dbm >= WM1302_AUX_RSSI_THRESHOLD)
            return 0;
        if (i != 5)
            wait_ms(1);
    }
    // A preamble may have started while we sampled
    if (!poll(now))
        return -1;
    return watch.busy(now) ? 0 : 1;
}
