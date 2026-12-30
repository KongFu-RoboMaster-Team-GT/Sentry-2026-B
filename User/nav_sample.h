#ifndef NAV_SAMPLE_H
#define NAV_SAMPLE_H

#include <stdint.h>
#include "board_config.h"

/* v5 only. All multi-byte CAN fields are big endian. */
#define NAV_SAMPLE_ID        0x323u
#define NAV_SELECT_ID        0x325u
#define NAV_CHALLENGE_ID     0x326u
#define NAV_RESPONSE_ID      0x327u
#define NAV_BEACON_ID        0x328u
#define NAV_PC               0x0010u
#define NAV_GIMBAL           0x0020u
#define NAV_SELECT           0x0040u
#define NAV_PAIR             0x0080u
#define NAV_REPEAT           0x0100u
#define NAV_FAST             0x0200u /* with bit4 clear: revoke, brake */
#define NAV_CONFIRMED        0x40u
#define NAV_EXECUTABLE       0x80u

typedef enum {
    NAV_OK, NAV_DISABLED, NAV_NO_SESSION, NAV_CLOCK, NAV_INCOMPLETE,
    NAV_CRC, NAV_ORDER, NAV_STALE, NAV_ANGLE, NAV_WHEELS, NAV_ROTATING,
    NAV_RATE, NAV_PHASE, NAV_MISSED, NAV_DUPLICATE, NAV_TASK_GAP,
    NAV_UNVERIFIED, NAV_BLOCKED, NAV_NOT_READY, NAV_RC, NAV_BUS, NAV_STOP
} nav_reason_t;

typedef struct {
    uint32_t rx, target, usb_ms, effective_ms, latch_ms, control_ms;
    float theta_deg, tx, ty, ax, ay, body_rate;
    int16_t rpm[4];
    uint8_t wheel_mask, saturated, reason, ready, angle_valid, inhibit;
} nav_trace_t;

typedef struct {
    uint32_t upper_session, lower_session;
    uint32_t rx_count, target_count, transform_count, commit_count, repeat_count;
    uint32_t crc_fail, old_seq, pair_lost, no_session, stale, coalesced;
    uint32_t sync_good, sync_bad, last_rtt, max_rtt, session_changes;
    uint32_t rejected, brake_count, last_fault_ms, trace_count;
    uint32_t fault_events[NAV_STOP + 1];
    uint32_t offset_ms;
    uint8_t offset_half;
    uint8_t selected, confirmed, ready, sync_locked, fault, last_fault, inhibit;
    uint8_t angle_valid, stable_rate, neutral_required, high, raw_repeat;
    nav_trace_t live, trace[32];
} nav_diag_t;

extern volatile nav_diag_t nav_diag;

/* IRQ or caller holding the existing board-link critical section. */
uint8_t nav_transmit(uint32_t id, uint8_t data[8]);
uint8_t nav_receive(uint32_t id, const uint8_t data[8]);
void nav_service(void);
void nav_reset(nav_reason_t reason);

#if BOARD_ROLE == BOARD_UPPER
void nav_upper_select(uint8_t selected, uint8_t gimbal, uint8_t rotation);
/* Nonzero USB overrun: reject the later command while retaining the
 * previously accepted unsent sample. Zero always has priority. */
#define NAV_KEEP_PENDING 2u
uint8_t nav_upper_cmd(float x, float y, float w, uint32_t usb_ms,
                      uint8_t autonomous, uint32_t *effective_ms);
uint8_t nav_upper_usable(void);
uint16_t nav_upper_flags(uint8_t active);
void nav_upper_sent(const uint8_t data[8]);
uint8_t nav_upper_status(void);
void nav_upper_expired(void);
void nav_upper_record_rx(uint32_t usb_ms);
#elif BOARD_ROLE == BOARD_LOWER
typedef struct {
    float x, y, w;
    uint8_t selected, valid;
} nav_cycle_t;
extern nav_cycle_t nav_cycle;
void nav_lower_input(const uint8_t data[8], uint16_t flags, uint8_t continuous);
void nav_lower_feedback(uint8_t index, const uint8_t data[8], uint32_t tick);
void nav_lower_cycle(uint8_t enabled);
void nav_lower_output(float x, float y, uint8_t saturated);
void nav_slew(float tx, float ty, float *x, float *y, uint32_t tick);
#endif
#endif
