#include <xc.h>
#include "board.h"
void board_initialize(void)
{
    INTCON = 0;
    PIE1 = 0;
    PIE2 = 0;
    LATA = BOARD_LATA_IDLE; /* Preload VPP apply OFF / discharge ON. */
    LATC = 0;
    ANSELA = 0;
    ANSELC = 0;
    TRISA = 0xFF;
    TRISC = 0xFF;         /* Target PGC/PGD/AUX remain high impedance. */
    WPUA = 0;
    TRISAbits.TRISA5 = 0; /* VPP apply off. */
    TRISAbits.TRISA4 = 0; /* VPP discharge on through R108 (1 kohm). */
    TRISCbits.TRISC4 = 0; /* Pin 6 LED; RC3 is the target clock, leave input. */
    OSCTUNE = 0;
    OSCCON = 0xFC;        /* 16 MHz HFINTOSC, 3x PLL, SCS=FOSC. */
    while (!OSCSTATbits.PLLRDY) { }
    ACTCON = 0x10;        /* Select full-speed USB as ACT source while disabled. */
    ACTCONbits.ACTEN = 1; /* Do not wait for lock: USB frames must arrive first. */
}

uint8_t board_power_status(void)
{
    /* GPIO latch state, not voltage measurement: bit1 fixed VDD, bit2 clamp,
     * bit3 VPP apply. Copy LATA once so both switch bits describe one instant.
     */
    uint8_t outputs = LATA;
    return (uint8_t)(0x02u | ((outputs & 0x10u) >> 2) | ((outputs & 0x20u) >> 2));
}
