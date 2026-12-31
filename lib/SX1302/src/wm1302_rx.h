#pragma once
extern "C" {
#include "loragw_aux.h"
#include "loragw_hal.h"
}
// HAL does not report received preamble length; this remains a configured estimate.
inline uint32_t wm_rx_airtime(const lgw_pkt_rx_s &p, uint16_t preamble)
{
    if (p.modulation != MOD_LORA || p.size > 255 || p.datarate < 7 || p.datarate > 12 ||
        (p.bandwidth != BW_125KHZ && p.bandwidth != BW_250KHZ && p.bandwidth != BW_500KHZ) || p.coderate < 1 || p.coderate > 4)
        return 0;
    return (lora_packet_time_on_air(p.bandwidth, p.datarate, p.coderate, preamble, false, p.status == STAT_NO_CRC, p.size,
                                    nullptr, nullptr, nullptr) +
            999) /
           1000;
}
