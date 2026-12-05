/* Shared PIC16F72 ID sequencer; optional full bring-up diagnostics.
 * Timer2 is the only interrupt source: deadlines survive USB SOF/host loss
 * while the MCU and interrupt system are running. No heap or bulk buffers.
 */
#include <xc.h>
#include <string.h>
#include "../board.h"
#include "icsp.h"
#include "../protocol/pk2_commands.h"
#define REPLY_OK 0u
#define REPLY_VERSION 1u
#define REPLY_COMMAND 2u
#define REPLY_ARGS 3u
#define REPLY_BUSY 4u
#define REPLY_NOT_ARMED 5u
/* These macros have no call frame and are shared safely with the ISR. */
#define APPLY_OFF() (LATAbits.LATA5 = 0)
#define CLAMP_ON() (LATAbits.LATA4 = 1)
#define RELEASE_PINS() do { TRISCbits.TRISC2 = 1; TRISCbits.TRISC3 = 1; LATCbits.LATC3 = 0; } while (0)
typedef struct {
    uint16_t frame;
#if M3_FULL_DIAGNOSTICS
    uint16_t ticks;
    uint16_t arm_ms;
    uint16_t device_id;
    uint8_t armed;
    uint8_t serviced;
#endif
    uint8_t phase;
    uint8_t remaining;
    uint8_t settle;
    uint8_t result;
} M3_STATE;
static volatile M3_STATE state;
typedef char m3_state_budget_check[(sizeof(M3_STATE) <= (M3_FULL_DIAGNOSTICS ? 14u : 6u)) ? 1 : -1];

void __interrupt() m3_timer_interrupt(void)
{
    if (!PIE1bits.TMR2IE || !PIR1bits.TMR2IF) return;
    PIR1bits.TMR2IF = 0;
#if M3_FULL_DIAGNOSTICS
    state.ticks++;
    if (state.arm_ms != 0u) {
        state.arm_ms--;
        if (state.arm_ms == 0u) state.armed = 0;
    }
#endif
    /* Never intentionally permit both switches. This detects inconsistent
     * latch state; external rail health is not measured or inferred.
     */
    if (LATAbits.LATA5 && LATAbits.LATA4) {
        APPLY_OFF();
        RELEASE_PINS();
        state.result = M3_RESULT_INTERLOCK;
        state.phase = M3_PHASE_OFF_WAIT;
        state.remaining = M3_OFF_DEAD_MS;
#if M3_FULL_DIAGNOSTICS
        state.armed = 0;
        state.arm_ms = 0;
#endif
        return;
    }
    if (state.settle != 0u) state.settle--;
    if (state.phase == M3_PHASE_IDLE || state.remaining == 0u) return;
    state.remaining--;
    if (state.remaining != 0u) return;
    if (state.phase == M3_PHASE_POWERED) {
        APPLY_OFF();
        RELEASE_PINS();
        state.result = M3_RESULT_TIMEOUT;
        state.phase = M3_PHASE_OFF_WAIT;
        state.remaining = M3_OFF_DEAD_MS;
    } else if (state.phase == M3_PHASE_OFF_WAIT) {
        CLAMP_ON();
        state.phase = M3_PHASE_IDLE;
    }
}

void m3_initialize(void)
{
    INTCONbits.GIE = 0;
    APPLY_OFF();
    CLAMP_ON();
    RELEASE_PINS();
#if M3_FULL_DIAGNOSTICS
    state.ticks = 0;
    state.arm_ms = 0;
    state.armed = 0;
#endif
    state.frame = 0;
#if M3_FULL_DIAGNOSTICS
    state.device_id = 0;
#endif
    state.phase = M3_PHASE_IDLE;
    state.remaining = 0;
    state.settle = 0;
    state.result = M3_RESULT_NONE;
#if M3_FULL_DIAGNOSTICS
    state.serviced = 0;
#endif
    /* 48MHz/4 /16 /(249+1) /3 = 1kHz. T2OUTPS=2 -> 1:3. */
    T2CON = 0;
    TMR2 = 0;
    PR2 = 249;
    PIR1bits.TMR2IF = 0;
    PIE1bits.TMR2IE = 1;
    T2CON = 0x16;
    INTCONbits.PEIE = 1;
    INTCONbits.GIE = 1;
}

void m3_stop(uint8_t reason)
{
    uint8_t gie = INTCONbits.GIE;
    INTCONbits.GIE = 0;
#if M3_FULL_DIAGNOSTICS
    state.armed = 0;
    state.arm_ms = 0;
#endif
    if ((state.phase != M3_PHASE_IDLE && state.phase != M3_PHASE_OFF_WAIT) || LATAbits.LATA5) {
        APPLY_OFF(); /* Always remove VPP BEFORE enabling the discharge switch. */
        RELEASE_PINS();
        state.result = reason;
        state.phase = M3_PHASE_OFF_WAIT;
        state.remaining = M3_OFF_DEAD_MS;
        state.settle = 0;
    } else if (state.phase == M3_PHASE_IDLE) {
        APPLY_OFF();
        CLAMP_ON();
        RELEASE_PINS();
    }
    /* Do not restart an existing off-deadtime on every disconnected loop. */
    INTCONbits.GIE = gie;
}

bool m3_is_packet(const uint8_t *request)
{
    return request[0] == 'P' && request[1] == 'K' && request[2] == 'S' && request[3] == '3';
}

static bool id_active(void)
{
    return state.phase == M3_PHASE_POWERED;
}

static bool write_bits(uint16_t value, uint8_t count)
{
    uint8_t i;
    uint8_t gie = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    if (!id_active()) {
        INTCONbits.GIE = gie;
        return false;
    }
    TRISCbits.TRISC2 = 0;
    INTCONbits.GIE = gie;
    for (i = 0; i < count; i++) {
        if (!id_active()) return false;
        LATCbits.LATC3 = 0;
        LATCbits.LATC2 = (value & 1u) != 0u;
        __delay_us(M3_HALF_CLOCK_US);
        LATCbits.LATC3 = 1;
        __delay_us(M3_HALF_CLOCK_US);
        LATCbits.LATC3 = 0;
        __delay_us(1); /* Explicit data hold after falling edge, independent of optimization. */
        value >>= 1;
    }
    __delay_us(2); /* Command/data and command/command separation >=1us. */
    return id_active();
}

static bool load_configuration(uint8_t skip)
{
    if (!write_bits(0u, 6) || !write_bits(0u, 16)) return false;
    while (skip--) if (!write_bits(0x06u, 6)) return false;
    return true;
}

static bool read_frame(uint8_t command)
{
    uint8_t i;
    uint16_t frame = 0;
    if (!write_bits(command, 6)) return false;
    TRISCbits.TRISC2 = 1;
    __delay_us(2);
    for (i = 0; i < 16; i++) {
        if (!id_active()) return false;
        LATCbits.LATC3 = 1;
        __delay_us(M3_HALF_CLOCK_US);
        if (PORTCbits.RC2) frame |= (uint16_t)1u << i;
        LATCbits.LATC3 = 0;
        __delay_us(M3_HALF_CLOCK_US);
    }
    if (!id_active()) return false;
    state.frame = frame;
    return true;
}

static void read_device_id(void)
{
    /* Load Configuration, increment to 2006h, read; no write/erase opcode. */
    if (load_configuration(6u) && read_frame(0x04u)) {
#if M3_FULL_DIAGNOSTICS
        state.device_id = (state.frame >> 1) & 0x3FFFu;
#endif
        if (((state.frame >> 1) & 0x3FE0u) != 0x00A0u &&
            ((state.frame >> 1) & 0x3FE0u) != 0x0E20u) m3_stop(M3_RESULT_BAD_ID);
        else m3_stop(M3_RESULT_OK);
    }
    RELEASE_PINS();
    if (id_active()) m3_stop(M3_RESULT_TIMEOUT);
}

void m3_tasks(bool usb_ready)
{
    if (!usb_ready) {
        m3_stop(M3_RESULT_USB_LOST);
        return;
    }
#if M3_FULL_DIAGNOSTICS
    if (id_active() && state.settle == 0u && !state.serviced) {
        state.serviced = 1;
        read_device_id();
    }
#endif
}

#if M3_FULL_DIAGNOSTICS
static uint8_t begin_id(bool scripted)
#else
static uint8_t begin_id(void)
#endif
{
    uint8_t gie = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    if (!gie || !PIE1bits.TMR2IE || !T2CONbits.TMR2ON || PR2 != 249u) {
        INTCONbits.GIE = gie;
        return REPLY_ARGS;
    }
    if (state.phase != M3_PHASE_IDLE) { INTCONbits.GIE = gie; return REPLY_BUSY; }
#if M3_FULL_DIAGNOSTICS
    if (!scripted && (state.armed != M3_ARM_ID || state.arm_ms == 0u)) { INTCONbits.GIE = gie; return REPLY_NOT_ARMED; }
    state.armed = 0; /* Consume the one-shot arm BEFORE touching power controls. */
    state.arm_ms = 0;
#endif
    APPLY_OFF();
    state.frame = 0;
#if M3_FULL_DIAGNOSTICS
    state.device_id = 0;
#endif
    state.settle = 2u;
#if M3_FULL_DIAGNOSTICS
    state.remaining = scripted ? 250u : M3_ID_LIMIT_MS;
    state.serviced = scripted ? 2u : 0u;
#else
    state.remaining = 250u;
#endif
    state.result = M3_RESULT_RUNNING;
    LATCbits.LATC2 = 0;
    LATCbits.LATC3 = 0;
    TRISCbits.TRISC2 = 0;
    TRISCbits.TRISC3 = 0;
    LATAbits.LATA4 = 0;
    __delay_us(M3_APPLY_DEAD_US);
    if (LATAbits.LATA4) {
        CLAMP_ON();
        RELEASE_PINS();
        state.result = M3_RESULT_INTERLOCK;
        state.remaining = 0;
        state.settle = 0;
        INTCONbits.GIE = gie;
        return REPLY_ARGS;
    }
    /* Reset Timer2 prescale/postscale and phase for repeatable ID deadline. */
    TMR2 = 0;
    T2CON = 0x16;
    PIR1bits.TMR2IF = 0;
    state.phase = M3_PHASE_POWERED;
    LATAbits.LATA5 = 1;
    INTCONbits.GIE = gie;
    return REPLY_OK;
}

bool m3_pk2_active(void)
{
#if M3_FULL_DIAGNOSTICS
    return id_active() && state.serviced == 2u;
#else
    return id_active();
#endif
}

bool m3_pk2_enter(void)
{
    /* Finish any prior autonomous off-deadtime before a new entry. */
    while (state.phase == M3_PHASE_OFF_WAIT && INTCONbits.GIE && PIE1bits.TMR2IE)
        __delay_us(100);
#if M3_FULL_DIAGNOSTICS
    return begin_id(true) == REPLY_OK;
#else
    return begin_id() == REPLY_OK;
#endif
}

bool m3_pk2_read(uint16_t *frame)
{
    if (!m3_pk2_active()) return false;
    while (state.settle != 0u && m3_pk2_active()) __delay_us(100);
    if (!m3_pk2_active()) return false;
    read_device_id();
    *frame = state.frame;
    /* Return the actual bus sample even for an absent/unrecognized target.
     * The original host performs device matching, not a synthetic response. */
    return state.result == M3_RESULT_OK || state.result == M3_RESULT_BAD_ID;
}

/* Renew only a live session, atomically with respect to Timer2 cutoff. */
static bool begin_batch(void)
{
    uint8_t gie = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    if (!gie || !m3_pk2_active()) { INTCONbits.GIE = gie; return false; }
    state.remaining = 250u;
    INTCONbits.GIE = gie;
    while (state.settle && m3_pk2_active()) __delay_us(100);
    return m3_pk2_active();
}

static bool batch_complete(void)
{
    uint8_t gie = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    if (!m3_pk2_active()) { INTCONbits.GIE = gie; return false; }
    state.result = M3_RESULT_OK;
    INTCONbits.GIE = gie;
    return true;
}

/* FF: current program PC; FE: data EEPROM; 0/7: load user/config space. */
bool m3_pk2_read_words(uint8_t *destination, uint8_t count, uint8_t skip)
{
    if (!begin_batch()) return false;
    if (skip < 0xFEu && !load_configuration(skip)) goto failed;
    while (count--) {
        if (!read_frame(skip == 0xFEu ? 0x05u : 0x04u)) goto failed;
        *destination++ = (uint8_t)state.frame;
        *destination++ = (uint8_t)(state.frame >> 8);
        if ((skip >= 0xFEu || skip == 0u) && !write_bits(0x06u, 6)) goto failed;
    }
    return batch_complete();
failed:
    m3_stop(M3_RESULT_TIMEOUT);
    return false;
}

/* Rounded-up original ShortDelay operands:47/70,94/141,141/211,188/long2.
 * No interrupt mask around holds: the independent cutoff stays operational. */
static void program_hold(uint8_t kind, bool slow)
{
    switch (kind) {
    case 0:
        if (slow) { __delay_us(1494); } else { __delay_us(1003); }
        break;
    case 1:
        if (slow) { __delay_us(3008); } else { __delay_us(2006); }
        break;
    case 2:
        if (slow) { __delay_us(4502); } else { __delay_us(3008); }
        break;
    default:
        if (slow) { __delay_us(10923); } else { __delay_us(4011); }
        break;
    }
}

/* kind0=72 chip;1=877A chip;2=877A program-only;3=877A EEPROM-only. */
bool m3_pk2_erase(uint8_t kind, bool slow)
{
    uint8_t hold;
    if (!begin_batch()) goto failed;
    if (kind != 3u && !load_configuration(0u)) goto failed;
    if (!write_bits(kind == 1u ? 0x1Fu : (kind == 3u ? 0x0Bu : 0x09u), 6)) goto failed;
    if (kind >= 2u) {
        if (!write_bits(0x08u, 6)) goto failed;
        program_hold(1u, slow);
        if (!write_bits(0x17u, 6)) goto failed;
    } else {
        hold = kind == 0u ? (slow ? 50u : 33u) : (slow ? 17u : 11u);
        while (hold--) {
            if (!m3_pk2_active()) goto failed;
            __delay_ms(1);
        }
    }
    if (!m3_pk2_active()) goto failed;
    m3_stop(M3_RESULT_OK);
    return state.result == M3_RESULT_OK;
failed:
    m3_stop(M3_RESULT_TIMEOUT);
    return false;
}

/* Matched 72/877A flash, user-ID, config and EEPROM algorithms.
 * Host data is already shifted into16-clock little-endian frames. */
bool m3_pk2_program(const uint8_t *source, uint8_t count, uint8_t skip, bool slow, uint8_t mode)
{
    uint8_t i, group;
    uint16_t frame;
    if (!begin_batch()) return false;
    if (skip < 0xFEu && !load_configuration(skip)) goto failed;
    group = skip == 0xFFu ? (mode == PROGRAM_877_FLASH ? 8u : 2u) : 1u;
    while (count) {
        if (!begin_batch()) goto failed;
        for (i = 0; i < group; i++) {
            frame = *source++;
            frame |= (uint16_t)*source++ << 8;
            if (!write_bits(mode == PROGRAM_877_EEPROM ? 0x03u : 0x02u, 6) ||
                !write_bits(frame, 16)) goto failed;
            if (i + 1u < group && !write_bits(0x06u, 6)) goto failed;
        }
        if (!write_bits(mode == PROGRAM_877_FLASH ? 0x18u : 0x08u, 6)) goto failed;
        program_hold(mode == PROGRAM_877_CONFIG ? 2u :
                     (mode == PROGRAM_877_EEPROM ? 3u :
                      (mode == PROGRAM_877_FLASH && skip == 0u ? 1u : 0u)), slow);
        if (mode != PROGRAM_877_CONFIG) {
            if (!write_bits(mode == PROGRAM_72 ? 0x0Eu : 0x17u, 6)) goto failed;
            if (mode == PROGRAM_877_EEPROM) {
                if (!write_bits(0x18u, 6)) goto failed;
                program_hold(1u, slow);
                if (!write_bits(0x17u, 6)) goto failed;
            } else {
                if (slow) { __delay_us(150); } else { __delay_us(107); }
            }
        }
        if ((skip >= 0xFEu || skip == 0u) && !write_bits(0x06u, 6)) goto failed;
        count -= group;
    }
    return batch_complete();
failed:
    m3_stop(M3_RESULT_TIMEOUT);
    return false;
}

#if M3_FULL_DIAGNOSTICS
static void status_reply(uint8_t *response)
{
    uint8_t gie = INTCONbits.GIE;
    INTCONbits.GIE = 0; /* Snapshot shared multi-byte state atomically. */
    response[8] = state.phase;
    response[9] = (state.result == M3_RESULT_NONE) ? 0u : M3_JOB_ID;
    response[10] = state.remaining;
    response[11] = state.armed;
    response[12] = state.result;
    response[13] = (state.result == M3_RESULT_NONE) ? 0u :
        (state.serviced == 2u ? 250u : M3_ID_LIMIT_MS);
    response[14] = (uint8_t)state.arm_ms;
    response[15] = (uint8_t)(state.arm_ms >> 8);
    response[16] = (uint8_t)state.frame;
    response[17] = (uint8_t)(state.frame >> 8);
    response[18] = (uint8_t)state.device_id;
    response[19] = (uint8_t)(state.device_id >> 8);
    response[20] = LATA;
    response[21] = TRISC;
    response[22] = PORTC;
    response[23] = pk2_state.last_error; /* Latched protocol rejection reason. */
    /* Byte 24 reserved: pulse mode removed. */
    response[32] = (uint8_t)state.ticks;
    response[33] = (uint8_t)(state.ticks >> 8);
    INTCONbits.GIE = gie;
    response[25] = M3_APPLY_DEAD_US;
    response[26] = M3_OFF_DEAD_MS;
    response[27] = M3_HALF_CLOCK_US;
    response[28] = (uint8_t)PR2;
    response[29] = T2CON;
    response[30] = PIE1bits.TMR2IE;
    response[31] = INTCONbits.GIE;
}

void m3_process_report(const uint8_t *request, uint8_t *response)
{
    uint8_t command = request[5];
    uint8_t status = REPLY_OK;
    uint8_t used = 7;
    uint8_t i, gie;
    /* Strict envelope and zero padding prevent stale operands becoming actions. */
    if (request[4] != M3_VERSION) status = REPLY_VERSION;
    if (command == M3_CMD_ARM) used = 12;
    for (i = used; i < 64; i++) if (request[i] != 0u) status = REPLY_ARGS;
    if (status == REPLY_OK) {
        switch (command) {
        case M3_CMD_STATUS:
            break;
        case M3_CMD_STOP:
            m3_stop(M3_RESULT_STOPPED);
            break;
        case M3_CMD_ARM:
            if (request[7] != M3_ARM_ID ||
                request[8] != 'H' || request[9] != 'V' || request[10] != 'O' || request[11] != 'K') {
                status = REPLY_ARGS;
            } else {
                gie = INTCONbits.GIE;
                INTCONbits.GIE = 0;
                if (!gie || !PIE1bits.TMR2IE || !T2CONbits.TMR2ON || PR2 != 249u) status = REPLY_ARGS;
                else if (state.phase != M3_PHASE_IDLE) status = REPLY_BUSY;
                else { state.armed = request[7]; state.arm_ms = 5000; }
                INTCONbits.GIE = gie;
            }
            break;
        case M3_CMD_READ_ID:
            status = begin_id(false);
            break;
        default:
            status = REPLY_COMMAND;
            break;
        }
    }
    if (status != REPLY_OK) m3_stop(M3_RESULT_STOPPED);
    memset(response, 0, 64);
    response[0] = 'P'; response[1] = 'K'; response[2] = 'S'; response[3] = '3';
    response[4] = M3_VERSION;
    response[5] = command;
    response[6] = request[6];
    response[7] = status;
    status_reply(response);
}

#else
/* Compact wire layout: same PKS3 header/version, capability marker at 24.
 * Only phase, result, raw frame, GPIO latches/directions and protocol error.
 * The host derives the 14-bit ID; remaining response bytes are reserved zero. */
void m3_process_report(const uint8_t *request, uint8_t *response)
{
    uint8_t i, status = REPLY_OK, command = request[5];
    uint8_t gie;
    if (request[4] != M3_VERSION) status = REPLY_VERSION;
    for (i = 7; i < 64; i++) if (request[i]) status = REPLY_ARGS;
    if (status == REPLY_OK) {
        if (command == M3_CMD_STOP) m3_stop(M3_RESULT_STOPPED);
        else if (command != M3_CMD_STATUS) status = REPLY_COMMAND;
    }
    if (status != REPLY_OK) m3_stop(M3_RESULT_STOPPED);
    memset(response, 0, 64);
    response[0] = 'P'; response[1] = 'K'; response[2] = 'S'; response[3] = '3';
    response[4] = M3_VERSION; response[5] = command;
    response[6] = request[6]; response[7] = status;
    gie = INTCONbits.GIE;
    INTCONbits.GIE = 0;
    response[8] = state.phase;
    response[12] = state.result;
    response[16] = (uint8_t)state.frame;
    response[17] = (uint8_t)(state.frame >> 8);
    response[20] = LATA;
    response[21] = TRISC;
    response[23] = pk2_state.last_error;
    INTCONbits.GIE = gie;
    response[24] = M3_COMPACT_MARKER;
}
#endif
