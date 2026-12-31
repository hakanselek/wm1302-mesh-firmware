#pragma once
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
int wm_platform_begin(void);
void wm_reset(void);
int wm_aux_reset(void);
int wm_aux_command(uint8_t opcode, const uint8_t *tx, size_t txlen, uint8_t *rx, size_t rxlen);
// Interrupt flags of the auxiliary radio in one exchange; fails unless it is receiving.
int wm_aux_irq(uint16_t *flags);
int wm_transfer(const uint8_t *header, size_t hlen, const uint8_t *tx, uint8_t *rx, size_t len);
#ifdef __cplusplus
}
#endif
