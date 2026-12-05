#ifndef BOARD_H
#define BOARD_H
#include <stdint.h>
#define _XTAL_FREQ 48000000UL
/* Schematic: RA5=VPPON, RA4=VPPLOW; RA3=MCLR (input).
 * U103/UMG9N inputs are active high. Idle: apply OFF, discharge ON.
 * Boost EN is tied to +5V; firmware cannot disable the boost rail.
 */
#define BOARD_LATA_IDLE 0x10u /* RA5 low, RA4 high: discharge via R108 (1 kohm). */
void board_initialize(void);
uint8_t board_power_status(void);
#endif
