#ifndef PK2_COMMANDS_H
#define PK2_COMMANDS_H
#include <stdbool.h>
#include <stdint.h>
#define PK2_REPORT_SIZE 64u
#define PK2_FW_MAJOR 2u
#define PK2_FW_MINOR 32u
#define PK2_FW_DOT 0u
/* Synthetic board model, not ADC measurements. Recognized PIC16F72 entry/ID
 * scripts can enable VPP under the independent sequencer deadline. */
#define PK2_NOMINAL_VDD_MV 4700UL
#define PK2_VDD_ADC ((uint16_t)((PK2_NOMINAL_VDD_MV * 65536UL) / 5000UL))
#define PK2_STATUS_FIXED_VDD 0x0002u
#define PK2_STATUS_VPP_CLAMP 0x0004u
#define PK2_WORKSPACE_SIZE 256u
#define PK2_ERROR_NONE 0u
#define PK2_ERROR_UNSUPPORTED 1u
#define PK2_ERROR_MALFORMED 2u
#define PK2_ERROR_MULTIPLE_REPLIES 3u
#define PK2_ERROR_BUFFER_CONFLICT 4u
#define PK2_ERROR_RANGE 5u
/* Persistent intent/diagnostics. Errors stay latched until USB reconfigure.
 * Voltage requests record intent only: no voltage adjustment or switching exists.
 */
typedef struct {
    uint8_t requested_vdd[3];
    uint8_t requested_vpp[3];
    uint8_t last_error;
    uint8_t last_command;
    uint8_t voltage_cals[4]; /* Volatile compatibility settings, not ADC calibration. */
    uint8_t requested_power; /* bit0 VDD, bit1 VDD ground, bit2 MCLR ground, bit3 busy */
    uint8_t icsp_speed;      /* Stored; M4 ID uses the tested fixed clock delays. */
} PK2_STATE;
typedef char pk2_state_budget_check[(sizeof(PK2_STATE) <= 32u) ? 1 : -1];
extern PK2_STATE pk2_state;
void pk2_commands_initialize(void);
/* Validate the entire report before committing state. At most one query/report.
 * true: response contains one 64-byte IN report; false: no IN report is queued.
 * Housekeeping records intent; recognized ID scripts use the M3 sequencer.
 * Unsupported commands do not produce a fabricated PICkit 2 error packet.
 */
bool pk2_process_report(const uint8_t *request, uint8_t *response);
#endif
