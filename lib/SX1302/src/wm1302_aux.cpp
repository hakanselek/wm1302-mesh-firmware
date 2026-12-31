#include "wm1302_aux.h"
#include "wm1302_platform.h"
#include "wm1302_board.h"
extern "C" {
#include "loragw_aux.h"
#include "loragw_hal.h"
}
static bool command(uint8_t op, const uint8_t *data, size_t n) {
    return wm_aux_command(op, data, n, nullptr, 0) == 0;
}
bool WmAux::begin(uint32_t frequency, uint8_t sf, uint8_t bandwidth, uint8_t coderate) {
    started = false;
    if (frequency < 863000000 || frequency > 870000000 || sf < 7 || sf > 12 ||
        (bandwidth != BW_125KHZ && bandwidth != BW_250KHZ) || coderate < 1 || coderate > 4) return false;
    if (wm_aux_reset()) return false;
    const uint8_t zero = 0, lora = 1, cal = 0x7f, image[] = {0xd7, 0xdb};
    if (!command(0x80, &zero, 1) || !command(0x96, &zero, 1)) return false; // STDBY_RC, LDO
#if WM1302_AUX_TCXO_VOLTAGE >= 0
    const uint8_t tcxo[] = {WM1302_AUX_TCXO_VOLTAGE, 0, 1, 0x40}; // 5 ms at 64 ticks/ms
    if (!command(0x97, tcxo, sizeof(tcxo))) return false;
#endif
    const uint8_t rfSwitch = WM1302_AUX_DIO2_RF_SWITCH;
    if (!command(0x9d, &rfSwitch, 1) || !command(0x89, &cal, 1) ||
        !command(0x98, image, 2) || !command(0x8a, &lora, 1)) return false;
    const uint32_t frf = ((uint64_t)frequency << 25) / 32000000;
    const uint8_t f[] = {(uint8_t)(frf >> 24), (uint8_t)(frf >> 16), (uint8_t)(frf >> 8), (uint8_t)frf};
    const uint8_t mod[] = {sf, (uint8_t)(bandwidth == BW_125KHZ ? 4 : 5), coderate,
                          (uint8_t)((bandwidth == BW_125KHZ && sf >= 11) || sf == 12)};
    const uint8_t packet[] = {0, 16, 0, 255, 1, 0}; // explicit header, normal IQ
    const uint8_t continuous[] = {255, 255, 255};
    if (!command(0x86, f, 4) || !command(0x8b, mod, 4) || !command(0x8c, packet, 6) ||
        !command(0x82, continuous, 3)) return false;
    wait_ms(2);
    uint8_t status = 0;
    if (wm_aux_command(0xc0, nullptr, 0, &status, 1) || ((status >> 4) & 7) != 5) return false;
    started = true;
    return true;
}
int WmAux::assess() {
    if (!started) return -1;
    uint8_t status=0;
    if(wm_aux_command(0xc0,nullptr,0,&status,1)||((status>>4)&7)!=5) {
        started=false;return -1;
    }
    peakDbm = -128;
    for (unsigned i = 0; i < 6; ++i) {
        uint8_t rssi = 0;
        if (wm_aux_command(0x15, nullptr, 0, &rssi, 1)) { started = false; return -1; }
        // 0/255 are treated as absent/stuck bus, never as permission to transmit.
        if (rssi == 0 || rssi == 255) { started = false; return -1; }
        const int16_t dbm = -(int16_t)rssi / 2;
        if (dbm > peakDbm) peakDbm = dbm;
        if (i != 5) wait_ms(1);
    }
    return peakDbm < WM1302_AUX_RSSI_THRESHOLD ? 1 : 0;
}
