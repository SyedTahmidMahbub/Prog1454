/* Limited PICkit 2 protocol with matched PIC16F72 ID scripts.
 * See docs/m4_test.md and docs/protocol_notes.md. Matched PIC16F72/PIC16F877A read/erase/program operations. */
#include <string.h>
#include "pk2_commands.h"
#include "../board.h"
#include "../icsp/icsp.h"
#include "script_catalog.h"
#define CMD_NO_OPERATION 0x5Au
#define CMD_FIRMWARE_VERSION 0x76u
#define CMD_SETVDD 0xA0u
#define CMD_SETVPP 0xA1u
#define CMD_READ_STATUS 0xA2u
#define CMD_READ_VOLTAGES 0xA3u
#define CMD_DOWNLOAD_SCRIPT 0xA4u
#define CMD_RUN_SCRIPT 0xA5u
#define CMD_EXECUTE_SCRIPT 0xA6u
#define CMD_CLR_DOWNLOAD 0xA7u
#define CMD_DOWNLOAD_DATA 0xA8u
#define CMD_CLR_UPLOAD 0xA9u
#define CMD_UPLOAD_DATA 0xAAu
#define CMD_CLR_SCRIPTS 0xABu
#define CMD_UPLOAD_NOLEN 0xACu
#define CMD_END_OF_BUFFER 0xADu
#define CMD_SCRIPT_CHECKSUM 0xAFu
#define CMD_SET_CALS 0xB0u
#define CMD_READ_EE 0xB2u
#define CMD_EXIT_UART 0xB4u
#define CMD_COPY_RAM_UPLOAD 0xB9u
#define SCRIPT_VDD_ON 0xFFu
#define SCRIPT_VDD_OFF 0xFEu
#define SCRIPT_VDD_GND_ON 0xFDu
#define SCRIPT_VDD_GND_OFF 0xFCu
#define SCRIPT_VPP_OFF 0xFAu
#define SCRIPT_VPP_PWM_OFF 0xF8u
#define SCRIPT_MCLR_GND_ON 0xF7u
#define SCRIPT_MCLR_GND_OFF 0xF6u
#define SCRIPT_BUSY_ON 0xF5u
#define SCRIPT_BUSY_OFF 0xF4u
#define SCRIPT_ICSP_SPEED 0xEAu
#define POWER_VDD 0x01u
#define POWER_VDD_GND 0x02u
#define POWER_MCLR 0x04u
#define POWER_BUSY 0x08u

PK2_STATE pk2_state;
/* A single physical array; upload is a read-only view, not a second buffer.
 * Only virtual PIC18 download addresses 0100..0180 can be copied. Never expose
 * real PIC16 SFR/RAM addresses through the original raw-memory command.
 */
static uint8_t workspace[PK2_WORKSPACE_SIZE];
typedef struct {
    uint16_t download_used;
    uint8_t upload_base;
    uint8_t upload_read;
    uint8_t upload_used;
} BUFFER_STATE;
static BUFFER_STATE buffers;
/* One catalog index per host slot, zero means empty; no RAM script bytes. */
static uint8_t script_slots[32];
static const uint8_t unit_id[] = "#PKS-00000001";
typedef char protocol_state_budget_check[
    (sizeof(PK2_STATE) + sizeof(BUFFER_STATE) <= 32u) ? 1 : -1];

static bool reject(uint8_t error, uint8_t command)
{
    m3_stop(M3_RESULT_STOPPED);
    pk2_state.last_error = error;
    pk2_state.last_command = command;
    return false;
}

void pk2_commands_initialize(void)
{
    memset(&pk2_state, 0, sizeof(pk2_state));
    memset(&buffers, 0, sizeof(buffers));
    memset(script_slots, 0, sizeof(script_slots));
    memset(workspace, 0, sizeof(workspace));
    /* Original neutral/default factors; do not falsely claim factory calibration. */
    pk2_state.voltage_cals[1] = 1;
    pk2_state.voltage_cals[3] = 0x80;
    pk2_state.requested_power = POWER_MCLR;
}

/* A small, explicit whitelist for GUI housekeeping. No VPP_ON, PWM_ON, clock,
 * data, delay, branch, memory, read, erase or write primitives are accepted.
 */
static bool housekeeping(const uint8_t *script, uint8_t length, bool commit)
{
    uint8_t i = 0;
    uint8_t opcode;
    while (i < length) {
        opcode = script[i++];
        switch (opcode) {
        case SCRIPT_VDD_ON:
            if (commit) pk2_state.requested_power |= POWER_VDD;
            break;
        case SCRIPT_VDD_OFF:
            if (commit) pk2_state.requested_power &= (uint8_t)~POWER_VDD;
            break;
        case SCRIPT_VDD_GND_ON:
            if (commit) pk2_state.requested_power |= POWER_VDD_GND;
            break;
        case SCRIPT_VDD_GND_OFF:
            if (commit) pk2_state.requested_power &= (uint8_t)~POWER_VDD_GND;
            break;
        case SCRIPT_MCLR_GND_ON:
            if (commit) pk2_state.requested_power |= POWER_MCLR;
            break;
        case SCRIPT_MCLR_GND_OFF:
            if (commit) pk2_state.requested_power &= (uint8_t)~POWER_MCLR;
            break;
        case SCRIPT_BUSY_ON:
            if (commit) pk2_state.requested_power |= POWER_BUSY;
            break;
        case SCRIPT_BUSY_OFF:
            if (commit) pk2_state.requested_power &= (uint8_t)~POWER_BUSY;
            break;
        case SCRIPT_VPP_OFF:
        case SCRIPT_VPP_PWM_OFF:
            break; /* Already physically off; no switching action needed. */
        case SCRIPT_ICSP_SPEED:
            if (i >= length) return false;
            if (commit) pk2_state.icsp_speed = script[i];
            i++;
            break;
        default:
            return false;
        }
    }
    return true;
}

static uint8_t upload_length(uint8_t command, uint8_t used)
{
    uint8_t maximum = (command == CMD_UPLOAD_DATA) ? 63u : 64u;
    return (used < maximum) ? used : maximum;
}

static uint8_t read_compatibility_ee(uint8_t address)
{
    if (address < 4u) return pk2_state.voltage_cals[address];
    if (address >= 0xF0u) {
        address -= 0xF0u;
        return (address < sizeof(unit_id)) ? unit_id[address] : 0u;
    }
    return 0xFFu; /* Unimplemented/erased compatibility EEPROM, not real NVM. */
}

/* Returns one-based catalog identity, or zero for unknown bytes. Length-zero
 * downloads clear a slot and do not match a runnable script. */
static uint8_t match_script(const uint8_t *bytes, uint8_t length)
{
    uint8_t n, i, meta, expected, previous;
    uint16_t offset;
    for (n = 0; n < SCRIPT_CATALOG_COUNT; n++) {
        meta = script_meta[n];
        if (length != (meta & 0x1Fu)) continue;
        offset = script_offsets[n];
        previous = 0;
        for (i = 0; i < length; i++) {
            expected = script_pool[offset + i];
            /* The generator proves this reconstructs each exact slow variant.
             * No wildcard operands or arbitrary host delays are accepted. */
            if ((meta & 0x80u) && n != SCRIPT_877_EEPROM_WRITE_SLOW - 1u &&
                (previous == 0xE7u || previous == 0xE8u)) {
                previous = expected;
                expected += expected >> 1;
            } else previous = expected;
            if (bytes[i] != expected) break;
        }
        if (i == length) return n + 1u;
    }
    return 0;
}

static uint16_t script_bytes_used(const uint8_t *slots)
{
    uint8_t i;
    uint16_t total = 0;
    for (i = 0; i < 32; i++)
        if (slots[i]) total += (script_meta[slots[i] - 1u] & 0x1Fu);
    return total;
}

static void script_checksum(const uint8_t *slots, uint8_t *response)
{
    uint8_t i, n;
    uint16_t length = 0, sum = 0;
    for (i = 0; i < 32; i++) {
        n = slots[i];
        if (!n) continue;
        n--;
        length += script_meta[n] & 0x1Fu;
        sum += (uint16_t)script_sum_lo[n] | ((uint16_t)script_sum_hi[n] << 8);
    }
    response[0] = (uint8_t)length; response[1] = (uint8_t)(length >> 8);
    response[2] = (uint8_t)sum; response[3] = (uint8_t)(sum >> 8);
}

static bool script_action(uint8_t n, uint8_t repetitions, BUFFER_STATE *view, bool *session, bool commit)
{
    uint16_t frame, consumed;
    uint8_t words = 1, skip = 6, i, mode = PROGRAM_72;
    bool programming = false;
    if (!n || !repetitions) return false;
    if (n == SCRIPT_PROGRAM_WRITE || n == SCRIPT_PROGRAM_WRITE_SLOW) {
        if (repetitions > 64u) return false;
        words = repetitions * 2u;
        skip = 0xFFu;
        programming = true;
    } else if (n == SCRIPT_877_PROGRAM_WRITE || n == SCRIPT_877_PROGRAM_WRITE_SLOW) {
        if (repetitions > 16u) return false;
        words = repetitions * 8u; skip = 0xFFu;
        mode = PROGRAM_877_FLASH; programming = true;
    } else if (n == SCRIPT_877_EEPROM_WRITE || n == SCRIPT_877_EEPROM_WRITE_SLOW) {
        if (repetitions > 128u) return false;
        words = repetitions; skip = 0xFEu;
        mode = PROGRAM_877_EEPROM; programming = true;
    } else if (n == SCRIPT_PROGRAM_READ || n == SCRIPT_877_EEPROM_READ) {
        if (repetitions > 2u) return false;
        words = 32u * repetitions;
        skip = n == SCRIPT_877_EEPROM_READ ? 0xFEu : 0xFFu;
    } else {
        if (repetitions != 1u) return false;
        if (n == SCRIPT_USER_READ) { words = 4; skip = 0; }
        else if (n == SCRIPT_CONFIG_READ) skip = 7;
        else if (n == SCRIPT_USER_WRITE || n == SCRIPT_USER_WRITE_SLOW) {
            words = 4; skip = 0; programming = true;
        } else if (n == SCRIPT_CONFIG_WRITE || n == SCRIPT_CONFIG_WRITE_SLOW) {
            skip = 7; programming = true;
        } else if (n == SCRIPT_877_USER_WRITE || n == SCRIPT_877_USER_WRITE_SLOW) {
            words = 4; skip = 0; mode = PROGRAM_877_FLASH; programming = true;
        } else if (n == SCRIPT_877_CONFIG_WRITE || n == SCRIPT_877_CONFIG_WRITE_SLOW) {
            skip = 7; mode = PROGRAM_877_CONFIG; programming = true;
        }
    }
    if (programming) {
        consumed = (uint16_t)words * 2u; /* Up to256 bytes, never an8-bit count. */
        if (!*session || view->upload_used || view->download_used < consumed) return false;
        if (commit && !m3_pk2_program(workspace, words, skip, (script_meta[n-1u] & 0x80u) != 0u, mode))
            return false;
        view->download_used -= consumed;
        /* Keep unconsumed bytes contiguous, with no second RAM buffer. Each
         * write consumes >=2 bytes, so a remaining count fits the byte loop. */
        if (commit) for (i = 0; i < view->download_used; i++)
            workspace[i] = workspace[consumed + i];
        return true;
    }
    switch ((script_meta[n - 1u] >> 5) & 3u) {
    case 1: /* Board-adapted entry: fixed VDD, existing bounded VPP sequencer. */
        if (*session) return false;
        if (commit && !m3_pk2_enter()) return false;
        *session = true;
        return true;
    case 2:
        /* A read must not overwrite a pending download or aliased upload. */
        if (!*session || view->download_used || view->upload_used) return false;
        if (commit) {
            if (skip == 6u) {
                if (!m3_pk2_read(&frame)) return false;
                workspace[0] = (uint8_t)frame;
                workspace[1] = (uint8_t)(frame >> 8);
            } else if (!m3_pk2_read_words(workspace, words, skip)) return false;
        }
        view->upload_base = 0;
        view->upload_read = 0;
        view->upload_used = words * 2u;
        if (skip == 6u) *session = false; /* ID-only read shuts down immediately. */
        return true;
    case 3:
        if (commit) m3_stop(M3_RESULT_STOPPED);
        *session = false;
        return true;
    default:
        if (n == SCRIPT_CHIP_ERASE || n == SCRIPT_CHIP_ERASE_SLOW) mode = 0;
        else if (n == SCRIPT_877_CHIP_ERASE || n == SCRIPT_877_CHIP_ERASE_SLOW) mode = 1;
        else if (n == SCRIPT_877_PROGRAM_ERASE || n == SCRIPT_877_PROGRAM_ERASE_SLOW) mode = 2;
        else if (n == SCRIPT_877_EEPROM_ERASE || n == SCRIPT_877_EEPROM_ERASE_SLOW) mode = 3;
        else return false; /* Address-set/test-memory/LVP/debug remain blocked. */
        if (!*session || view->download_used || view->upload_used) return false;
        if (commit && !m3_pk2_erase(mode, (script_meta[n-1u] & 0x80u) != 0u)) return false;
        *session = false;
        return true;
    }
}

/* One command walker is used twice: first validate against shadow metadata,
 * then replay with side effects. The HID request stays immutable throughout.
 * Return 0 on rejection, 1 for write-only, 2 when one reply was requested. */
static uint8_t report_pass(const uint8_t *request, uint8_t *response, bool commit)
{
    uint8_t cursor = 0, query = 0;
    uint8_t command, length, operands, amount, i, slot, matched, is_query;
    uint8_t slots[32];
    BUFFER_STATE view = buffers;
    bool session = m3_pk2_active();
    memcpy(slots, script_slots, sizeof(slots));
    while (cursor < PK2_REPORT_SIZE) {
        command = request[cursor++];
        if (command == CMD_END_OF_BUFFER) break;
        operands = 0;
        is_query = 0;
        switch (command) {
        case CMD_NO_OPERATION:
        case CMD_EXIT_UART:
            break;
        case CMD_CLR_SCRIPTS:
            memset(slots, 0, sizeof(slots));
            break;
        case CMD_SETVDD:
        case CMD_SETVPP:
            operands = 3;
            if (commit) memcpy(command == CMD_SETVDD ? pk2_state.requested_vdd :
                               pk2_state.requested_vpp, &request[cursor], 3);
            break;
        case CMD_SET_CALS:
            operands = 4;
            if (commit) memcpy(pk2_state.voltage_cals, &request[cursor], 4);
            break;
        case CMD_DOWNLOAD_SCRIPT:
            if (PK2_REPORT_SIZE - cursor < 2u) return reject(PK2_ERROR_MALFORMED, command);
            slot = request[cursor++];
            length = request[cursor++];
            if (slot >= 32u || length > PK2_REPORT_SIZE - cursor) return reject(PK2_ERROR_RANGE, command);
            matched = match_script(&request[cursor], length);
            if (length && !matched) return reject(PK2_ERROR_UNSUPPORTED, command);
            slots[slot] = matched;
            if (script_bytes_used(slots) > 768u) return reject(PK2_ERROR_RANGE, command);
            operands = length;
            break;
        case CMD_RUN_SCRIPT:
            if (PK2_REPORT_SIZE - cursor < 2u) return reject(PK2_ERROR_MALFORMED, command);
            slot = request[cursor];
            if (slot >= 32u ||
                !script_action(slots[slot], request[cursor + 1u], &view, &session, commit))
                return reject(PK2_ERROR_UNSUPPORTED, command);
            operands = 2;
            break;
        case CMD_EXECUTE_SCRIPT:
        case CMD_DOWNLOAD_DATA:
            if (cursor >= PK2_REPORT_SIZE) return reject(PK2_ERROR_MALFORMED, command);
            length = request[cursor++];
            if (length > PK2_REPORT_SIZE - cursor) return reject(PK2_ERROR_MALFORMED, command);
            if (command == CMD_EXECUTE_SCRIPT) {
                matched = match_script(&request[cursor], length);
                if (matched) {
                    if (!script_action(matched, 1u, &view, &session, commit))
                        return reject(PK2_ERROR_UNSUPPORTED, command);
                } else if (!housekeeping(&request[cursor], length, commit))
                    return reject(PK2_ERROR_UNSUPPORTED, command);
            } else {
                if (length && view.upload_used) return reject(PK2_ERROR_BUFFER_CONFLICT, command);
                if (view.download_used + length > PK2_WORKSPACE_SIZE) return reject(PK2_ERROR_RANGE, command);
                if (commit && length) memcpy(&workspace[view.download_used], &request[cursor], length);
                view.download_used += length;
            }
            operands = length;
            break;
        case CMD_CLR_DOWNLOAD:
            view.download_used = 0;
            break; /* Clearing metadata preserves bytes referenced by upload. */
        case CMD_CLR_UPLOAD:
            view.upload_base = 0;
            view.upload_read = 0;
            view.upload_used = 0;
            break;
        case CMD_COPY_RAM_UPLOAD:
            if (PK2_REPORT_SIZE - cursor < 2u) return reject(PK2_ERROR_MALFORMED, command);
            if (request[cursor + 1u] != 1u || request[cursor] > 128u)
                return reject(PK2_ERROR_RANGE, command);
            if (view.upload_used) return reject(PK2_ERROR_BUFFER_CONFLICT, command);
            view.upload_base = request[cursor];
            view.upload_read = 0;
            view.upload_used = 128;
            operands = 2;
            break;
        case CMD_UPLOAD_DATA:
        case CMD_UPLOAD_NOLEN:
            is_query = 1;
            amount = upload_length(command, view.upload_used);
            if (commit) {
                i = 0;
                if (command == CMD_UPLOAD_DATA) response[i++] = amount;
                if (amount) memcpy(&response[i],
                    &workspace[(uint16_t)view.upload_base + view.upload_read], amount);
            }
            view.upload_used -= amount;
            view.upload_read += amount;
            break;
        case CMD_READ_EE:
            if (PK2_REPORT_SIZE - cursor < 2u) return reject(PK2_ERROR_MALFORMED, command);
            length = request[cursor + 1u];
            if (!length || length > 32u || (uint16_t)request[cursor] + length > 256u)
                return reject(PK2_ERROR_RANGE, command);
            operands = 2;
            is_query = 1;
            if (commit) for (i = 0; i < length; i++)
                response[i] = read_compatibility_ee((uint8_t)(request[cursor] + i));
            break;
        case CMD_FIRMWARE_VERSION:
            is_query = 1;
            if (commit) {
                response[0] = PK2_FW_MAJOR; response[1] = PK2_FW_MINOR; response[2] = PK2_FW_DOT;
            }
            break;
        case CMD_READ_STATUS:
            is_query = 1;
            if (commit) response[0] = board_power_status();
            break;
        case CMD_READ_VOLTAGES:
            is_query = 1;
            if (commit) {
                response[0] = (uint8_t)PK2_VDD_ADC;
                response[1] = (uint8_t)(PK2_VDD_ADC >> 8);
            }
            break;
        case CMD_SCRIPT_CHECKSUM:
            is_query = 1;
            if (commit) script_checksum(slots, response);
            break;
        default:
            return reject(PK2_ERROR_UNSUPPORTED, command);
        }
        if (operands > PK2_REPORT_SIZE - cursor) return reject(PK2_ERROR_MALFORMED, command);
        cursor += operands;
        if (is_query) {
            if (query) return reject(PK2_ERROR_MULTIPLE_REPLIES, command);
            query = 1;
        }
    }
    if (commit) {
        buffers = view;
        memcpy(script_slots, slots, sizeof(slots));
    }
    return query ? 2u : 1u;
}

bool pk2_process_report(const uint8_t *request, uint8_t *response)
{
    uint8_t result = report_pass(request, response, false);
    if (!result) return false;
    if (result == 2u) memset(response, 0, PK2_REPORT_SIZE);
    return report_pass(request, response, true) == 2u;
}
