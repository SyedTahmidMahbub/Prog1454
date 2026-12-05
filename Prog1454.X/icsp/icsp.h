#ifndef M3_DIAGNOSTICS_H
#define M3_DIAGNOSTICS_H
#include <stdbool.h>
#include <stdint.h>
/* Set to 1 (or define through XC8 -D) for the historical direct checker,
 * arm lease, heartbeat and detailed register snapshot. Default is status/STOP. */
#ifndef M3_FULL_DIAGNOSTICS
#define M3_FULL_DIAGNOSTICS 0
#endif
#define M3_COMPACT_MARKER 0xC1u
#define M3_VERSION 1u
#define M3_CMD_STATUS 0u
#define M3_CMD_STOP 1u
#define M3_CMD_ARM 2u
/* Command IDs 3/4 and arm kind 1 are retired; never reuse for actions. */
#define M3_CMD_READ_ID 5u
#define M3_PHASE_IDLE 0u
#define M3_PHASE_POWERED 1u
#define M3_PHASE_OFF_WAIT 2u
#define M3_JOB_ID 3u
#define M3_ARM_ID 2u
#define M3_RESULT_NONE 0u
#define M3_RESULT_RUNNING 1u
#define M3_RESULT_OK 2u
#define M3_RESULT_STOPPED 3u
#define M3_RESULT_TIMEOUT 4u
#define M3_RESULT_BAD_FRAME 5u
#define M3_RESULT_BAD_ID 6u
#define M3_RESULT_INTERLOCK 7u
#define M3_RESULT_USB_LOST 8u
#define M3_RESULT_PK2_TRAFFIC 9u
#define M3_ID_LIMIT_MS 40u
/* Initial bench parameters, not a guarantee of the assembled transistor timing.
 * Scope break-before-make and actual MCLR rise time before attaching a target.
 */
#define M3_APPLY_DEAD_US 2
#define M3_OFF_DEAD_MS 2u
#define M3_HALF_CLOCK_US 10
void m3_initialize(void);
void m3_tasks(bool usb_ready);
void m3_stop(uint8_t reason);
bool m3_is_packet(const uint8_t *request);
void m3_process_report(const uint8_t *request, uint8_t *response);
/* Recognized PICkit 2 read scripts share the sequencer. ID reads remove VPP
 * immediately; memory reads retain the session with a bounded batch deadline. */
bool m3_pk2_active(void);
bool m3_pk2_enter(void);
bool m3_pk2_read(uint16_t *frame);
bool m3_pk2_read_words(uint8_t *destination, uint8_t count, uint8_t skip);
/* Programming algorithm selection comes from exact matched scripts. */
#define PROGRAM_72 0u
#define PROGRAM_877_FLASH 1u
#define PROGRAM_877_CONFIG 2u
#define PROGRAM_877_EEPROM 3u
bool m3_pk2_erase(uint8_t kind, bool slow);
bool m3_pk2_program(const uint8_t *source, uint8_t count, uint8_t skip, bool slow, uint8_t mode);
#endif
