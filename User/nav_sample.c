/* Paired autonomous samples, CAN v5. The 100 Hz input sequence is never a
 * velocity timestamp. All local time differences use uint32_t wrap arithmetic.
 * All state below is accessed in an ISR or with the board-link IRQ lock held. */
#include "nav_sample.h"
#include "control_config.h"
#if BOARD_ROLE == BOARD_LOWER && (NAV_BENCH_3MPS || NAV_BRIDGE_VERIFIED)
#include "nav_body_gyro.h"
#endif
#include "board_link.h"
#include "motion.h"
#include "control_geometry.h"
#include <string.h>

#if BOARD_ROLE != BOARD_SINGLE
#if defined(NAV_OFFLINE_FIXTURE) && defined(STM32F407xx)
#error The simulator may not be used in an STM32 build
#endif

#define NAV_HELLO_MS       40u
#define NAV_SYNC_MS        20u
#define NAV_SYNC_AGE_MS    65u
#define NAV_RTT_MS          2u
#define NAV_PAIR_MS         8u
#define NAV_MAX_LATENCY_MS 20u
#if NAV_BENCH_3MPS
/* Both images must explicitly select the bench profile. */
#define NAV_CAP          0xB0u
#else
#define NAV_CAP          0xA0u
#endif
#define NAV_COORD        0x01u
#define NAV_SYNCED       0x02u
#define NAV_READY        0x04u
#define NAV_FAULT        0x08u
#define NAV_FAST_AGE_MS (NAV_SAMPLE_PERIOD_MS + NAV_PERIOD_ERROR_MS + NAV_MAX_LATENCY_MS)

volatile nav_diag_t nav_diag;
static uint32_t upper_id, lower_id;
static uint8_t selected, nav_gimbal;
static uint8_t challenge[8];

static uint16_t n16(const uint8_t *p)
{
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}
static uint32_t n32(const uint8_t *p)
{
    return ((uint32_t)n16(p) << 16) | n16(p + 2);
}
static void nput16(uint8_t *p, uint16_t n)
{
    p[0] = (uint8_t)(n >> 8); p[1] = (uint8_t)n;
}
static void nput32(uint8_t *p, uint32_t n)
{
    nput16(p, (uint16_t)(n >> 16)); nput16(p + 2, (uint16_t)n);
}
static uint8_t nav_next(uint8_t n, uint8_t last)
{
    return n != last && (uint8_t)(n - last) < 128u;
}
static uint32_t nav_nonce(void)
{
#ifdef NAV_OFFLINE_FIXTURE
    extern uint32_t nav_fixture_seed;
    return ++nav_fixture_seed;
#else
    /* MX_RNG_Init has run before the scheduler. Never block a control task. */
    if ((RNG->SR & (RNG_SR_DRDY | RNG_SR_CECS | RNG_SR_SECS)) != RNG_SR_DRDY) return 0;
    return RNG->DR;
#endif
}

/* CRC-16/CCITT-FALSE for accidental corruption, including cross-frame mixups.
 * The ID, version, session(s) and context are part of the checksum. */
static uint16_t nav_crc(uint16_t crc, const uint8_t *p, unsigned count)
{
    while (count--)
    {
        unsigned i;
        crc ^= (uint16_t)(*p++) << 8;
        for (i = 0; i < 8; ++i)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000u) ? 0x1021u : 0u));
    }
    return crc;
}
static uint16_t nav_tag(uint32_t id, const uint8_t *d, const uint8_t *snapshot, uint32_t usb)
{
    uint8_t prefix[15];
    uint16_t c;
    prefix[0] = BOARD_PROTOCOL_VERSION;
    nput16(prefix + 1, (uint16_t)id);
    nput32(prefix + 3, id == NAV_BEACON_ID ? 0u : lower_id);
    nput32(prefix + 7, (id == NAV_BEACON_ID || id == NAV_SELECT_ID) ? 0u : upper_id);
    nput32(prefix + 11, usb);
    c = nav_crc(0xffffu, prefix, sizeof(prefix));
    if (snapshot) c = nav_crc(c, snapshot, 8);
    return nav_crc(c, d, 6);
}
static uint8_t nav_check(uint32_t id, const uint8_t *d, const uint8_t *snapshot, uint32_t usb)
{
    if (n16(d + 6) == nav_tag(id, d, snapshot, usb)) return 1;
    ++nav_diag.crc_fail;
    return 0;
}
static void nav_fault(nav_reason_t why)
{
    if (why && why != nav_diag.fault)
    {
        ++nav_diag.fault_events[why];
        nav_diag.last_fault = (uint8_t)why;
        nav_diag.last_fault_ms = HAL_GetTick();
    }
    nav_diag.fault = (uint8_t)why;
}
static void nav_sessions(void)
{
    nav_diag.upper_session = upper_id;
    nav_diag.lower_session = lower_id;
    nav_diag.selected = selected;
    ++nav_diag.session_changes;
}

#if BOARD_ROLE == BOARD_UPPER
typedef struct {
    uint32_t ack_ms, hello_ms, beacon_ms, response_ms, pair_ms;
    uint8_t ack, rotation, hello_sent, response_due, pair_due;
    uint8_t dirty, valid, high, repeat, zero, revoke, raw_seq;
#if NAV_BENCH_3MPS
    uint8_t periods;
#endif
    uint8_t pair[8];
    int16_t wz;
    uint32_t usb_ms, effective_ms;
} nav_sender_t;
static nav_sender_t sender;
#if NAV_BENCH_3MPS
/* Require four consecutive USB observations (zeros count). Do not use the
 * 100 Hz CAN heartbeat or promote repeats into new targets. */
static uint8_t nav_cadence_ok(uint32_t now)
{
    return sender.periods >= 3u &&
           now - sender.usb_ms <= NAV_SAMPLE_PERIOD_MS + NAV_PERIOD_ERROR_MS + NAV_MAX_LATENCY_MS;
}
#endif
/* Preserve the last raw nonzero image across cancellations. A repeat cannot
 * resurrect an expired target even after a safety stop or a mode toggle. */
static uint32_t previous_raw[3];
static uint8_t previous_valid;
static uint32_t rx_serial, target_serial;
/* A cold boot loses the previous_raw image. Quarantine the bridge's entire
 * 500 ms resend tail plus one publication tolerance. Never re-arm this
 * interlock on the ordinary HAL tick wrap. */
static uint8_t boot_quiet_done;
static uint8_t nav_boot_clear(void)
{
    if (HAL_GetTick() > 500u + NAV_PERIOD_ERROR_MS) boot_quiet_done = 1;
    return boot_quiet_done;
}

static uint8_t nav_confirmed(void)
{
    return selected && upper_id && lower_id && sender.ack && board_lower_online() &&
           HAL_GetTick() - sender.ack_ms <= NAV_SYNC_AGE_MS &&
           HAL_GetTick() - sender.beacon_ms <= BOARD_LINK_TIMEOUT_MS;
}
uint8_t nav_upper_status(void)
{
    uint8_t ok = nav_confirmed() && board_motion_enabled() && board_autonomy_enabled();
    uint8_t ready = ok && nav_boot_clear() && nav_gimbal && !sender.rotation && !sender.revoke &&
                    board_yaw_enabled() && board_remote_motor_mask == 0x1fu &&
                    (!sender.valid || !sender.wz) &&
                    (sender.ack & (NAV_READY | NAV_SYNCED | NAV_FAULT)) == (NAV_READY | NAV_SYNCED);
#if NAV_BENCH_3MPS
    if (!nav_cadence_ok(HAL_GetTick())) ready = 0;
#elif !defined(NAV_OFFLINE_FIXTURE)
    /* A different peer image cannot certify local bridge timing. */
    if (!NAV_BRIDGE_VERIFIED) ready = 0;
#endif
    nav_diag.confirmed = ok;
    nav_diag.ready = ready;
    return (uint8_t)((ok && nav_gimbal ? NAV_CONFIRMED : 0u) | (ready ? NAV_EXECUTABLE : 0u));
}
static void nav_forget(void)
{
    sender.dirty = sender.valid = sender.pair_due = sender.high = sender.repeat = 0;
#if NAV_BENCH_3MPS
    sender.periods = 0;
#endif
    sender.wz = 0;
}
void nav_upper_record_rx(uint32_t usb_ms)
{
    nav_diag.live.rx = nav_diag.rx_count = ++rx_serial;
    nav_diag.live.usb_ms = usb_ms;
}
void nav_upper_expired(void)
{
    nav_forget();
    nav_fault(NAV_STALE);
    ++nav_diag.stale;
}
void nav_reset(nav_reason_t reason)
{
    memset(&sender, 0, sizeof(sender));
    selected = nav_diag.confirmed = nav_diag.ready = nav_diag.sync_locked = 0;
    upper_id = lower_id = 0;
    nav_fault(reason);
    nav_sessions();
}
void nav_upper_select(uint8_t enable, uint8_t frame, uint8_t rotation)
{
    (void)nav_boot_clear();
    if (selected && (!enable || frame != nav_gimbal ||
        (sender.ack && !nav_confirmed())))
        nav_reset(!enable ? NAV_DISABLED : NAV_NO_SESSION);
    if (enable && !selected)
    {
        selected = 1;
        nav_gimbal = frame;
        nav_sessions();
    }
    sender.rotation = rotation;
    (void)nav_upper_status();
}
static uint8_t nav_reject(nav_reason_t why, uint8_t brake)
{
    ++nav_diag.rejected;
    if (brake) sender.revoke = 1;
    nav_forget();
    nav_fault(why);
    return 0;
}
uint8_t nav_upper_cmd(float x, float y, float w, uint32_t usb_ms,
                      uint8_t autonomous, uint32_t *effective_ms)
{
    uint32_t raw[3];
    uint8_t zero = (x == 0.0f && y == 0.0f && w == 0.0f);
    uint8_t same, high;
    memcpy(raw, &x, 4); memcpy(raw + 1, &y, 4); memcpy(raw + 2, &w, 4);
    same = !zero && previous_valid && raw[0] == previous_raw[0] &&
           raw[1] == previous_raw[1] && raw[2] == previous_raw[2];
    /* Never silently overwrite a distinct command awaiting its first
     * snapshot. A zero may always supersede it. A high-speed burst fails
     * closed instead of changing direction without a valid sample interval. */
    if (autonomous && !zero && (sender.dirty || sender.pair_due) && !same)
    {
        if (sender.high) return nav_reject(NAV_MISSED, 1);
        ++nav_diag.rejected;
        return NAV_KEEP_PENDING;
    }
    memcpy(previous_raw, raw, sizeof(raw));
    previous_valid = !zero;
    nav_upper_record_rx(usb_ms);
    nav_diag.raw_repeat = same;
    *effective_ms = usb_ms;
    if (!autonomous)
    {
        nav_diag.live.target = nav_diag.target_count = ++target_serial;
        nav_diag.live.effective_ms = usb_ms;
        return 1;
    }
    if (!zero && !nav_boot_clear()) return nav_reject(NAV_STALE, 0);
    high = x*x + y*y > NAV_ORDINARY_MPS * NAV_ORDINARY_MPS + 0.00000036f;
    if (!nav_confirmed() || nav_gimbal != pc_get_velocity_frame() ||
        (!zero && (!(sender.ack & NAV_SYNCED) || (sender.ack & NAV_FAULT))))
        return nav_reject(NAV_NO_SESSION, 0);
    if (!zero && (HAL_GetTick() - usb_ms > NAV_MAX_LATENCY_MS ||
                  (sender.valid && (int32_t)(usb_ms - sender.usb_ms) <= 0)))
        return nav_reject(NAV_STALE, high || sender.high);
#if NAV_BENCH_3MPS
    {
        uint32_t dt = usb_ms - sender.usb_ms;
        if (!sender.valid || dt < NAV_SAMPLE_PERIOD_MS - NAV_PERIOD_ERROR_MS ||
            dt > NAV_SAMPLE_PERIOD_MS + NAV_PERIOD_ERROR_MS)
        {
            sender.periods = 0;
            if (!zero && (high || sender.high)) return nav_reject(NAV_MISSED, 1);
        }
        else if (sender.periods < 3u) ++sender.periods;
    }
#endif
    if (high && (!(nav_upper_status() & NAV_EXECUTABLE) || w != 0.0f))
        return nav_reject(NAV_NOT_READY, 1);
    if (!zero && sender.revoke) return nav_reject(NAV_BLOCKED, 1);
    if (same)
    {
        ++nav_diag.repeat_count;
        if (!sender.valid || HAL_GetTick() - sender.effective_ms > PC_COMMAND_TIMEOUT_MS)
            return nav_reject(NAV_STALE, sender.high);
        /* No first copy on the wire yet: keep the older time and raw seq. */
        if (sender.dirty)
        {
            *effective_ms = sender.effective_ms;
            ++nav_diag.coalesced;
            return 1;
        }
    }
    else
    {
        if (sender.dirty) ++nav_diag.coalesced;
        sender.effective_ms = usb_ms;
        nav_diag.live.target = nav_diag.target_count = ++target_serial;
    }
    if (zero)
    {
        /* Do not finish queueing an older nonzero after a new stop. */
        sender.revoke = sender.pair_due = 0;
    }
    sender.raw_seq = (uint8_t)rx_serial;
    sender.zero = zero;
    sender.high = high;
    sender.repeat = same;
    sender.usb_ms = usb_ms;
    sender.wz = (int16_t)(w * 1000.0f);
    sender.dirty = sender.valid = 1;
    *effective_ms = sender.effective_ms;
    nav_diag.live.effective_ms = sender.effective_ms;
    nav_fault(NAV_OK);
    return 1;
}
uint8_t nav_upper_usable(void)
{
    if (!sender.valid || !nav_confirmed()) return 0;
    if (sender.high && !(nav_upper_status() & NAV_EXECUTABLE))
        return nav_reject(NAV_NOT_READY, 1);
    if (!sender.zero && (!(sender.ack & NAV_SYNCED) || (sender.ack & NAV_FAULT)))
        return nav_reject(NAV_BLOCKED, 0);
    return 1;
}
uint16_t nav_upper_flags(uint8_t active)
{
    uint16_t f;
    if (!selected) return 0;
    f = NAV_SELECT | (nav_gimbal ? NAV_GIMBAL : 0u);
    if (!active) return f | (sender.revoke ? NAV_FAST : 0u);
    /* The two unused switch bits identify a missing marked snapshot even
     * if the next command changed only wz or quantized to identical counts. */
    f |= sender.raw_seq & 3u;
    if (sender.dirty) f |= NAV_PAIR | (sender.repeat ? NAV_REPEAT : 0u);
    if (sender.high) f |= NAV_FAST;
    return f;
}
void nav_upper_sent(const uint8_t d[8])
{
    uint8_t *p = sender.pair;
    if (!(n16(d + 4) & NAV_PAIR)) return;
    p[0] = sender.raw_seq;
    p[1] = (uint8_t)target_serial;
    nput16(p + 2, (uint16_t)sender.usb_ms);
    nput16(p + 4, (uint16_t)sender.wz);
    nput16(p + 6, nav_tag(NAV_SAMPLE_ID, p, d, sender.usb_ms));
    sender.pair_ms = HAL_GetTick();
    sender.pair_due = 1;
    sender.dirty = 0;
    nav_diag.live.control_ms = HAL_GetTick();
    nav_diag.live.reason = nav_diag.fault;
    nav_diag.live.ready = nav_diag.ready;
    nav_diag.trace[nav_diag.trace_count & 31u] = nav_diag.live;
    ++nav_diag.trace_count;
}
uint8_t nav_receive(uint32_t id, const uint8_t d[8])
{
    uint32_t now = HAL_GetTick();
    if (id != NAV_BEACON_ID && id != NAV_CHALLENGE_ID) return 0;
    if (!selected || !board_lower_online()) return 1;
    if (id == NAV_BEACON_ID)
    {
        if (d[0] != BOARD_PROTOCOL_VERSION || d[1] != NAV_CAP || !n32(d + 2) ||
            !nav_check(id, d, 0, 0)) return 1;
        if (lower_id != n32(d + 2))
        {
            nav_forget();
            sender.hello_sent = sender.ack = sender.response_due = 0;
            sender.revoke = 0;
            upper_id = 0; lower_id = n32(d + 2);
            nav_sessions();
        }
        sender.beacon_ms = now;
    }
    else if (upper_id && lower_id && (d[5] & 0xf1u) == (NAV_CAP | nav_gimbal) &&
             nav_check(id, d, 0, 0))
    {
        if (sender.ack && (!nav_next(d[4], challenge[4]) ||
            (int32_t)(n32(d) - n32(challenge)) <= 0))
        { ++nav_diag.old_seq; return 1; }
        memcpy(challenge, d, 8);
        sender.ack = d[5];
        sender.response_due = 1;
        sender.ack_ms = sender.response_ms = now;
        nav_diag.sync_locked = (d[5] & NAV_SYNCED) != 0;
    }
    return 1;
}
void nav_service(void)
{
    uint8_t d[8];
    uint32_t now = HAL_GetTick();
    if (!selected || !lower_id || !board_lower_online()) return;
    if (!upper_id)
    {
        upper_id = nav_nonce();
        if (!upper_id) return;
        nav_sessions();
    }
    if (sender.pair_due)
    {
        if (now - sender.pair_ms > NAV_PAIR_MS)
        {
            ++nav_diag.pair_lost;
            (void)nav_reject(NAV_INCOMPLETE, sender.high);
        }
        else if (nav_transmit(NAV_SAMPLE_ID, sender.pair)) sender.pair_due = 0;
    }
    if (sender.response_due)
    {
        uint32_t turn = now - sender.response_ms;
        nput32(d, sender.response_ms); d[4] = challenge[4]; d[5] = (uint8_t)turn;
        nput16(d + 6, nav_tag(NAV_RESPONSE_ID, d, challenge, 0));
        if (turn > NAV_RTT_MS || nav_transmit(NAV_RESPONSE_ID, d)) sender.response_due = 0;
    }
    if (!sender.hello_sent || now - sender.hello_ms >= NAV_HELLO_MS)
    {
        d[0] = BOARD_PROTOCOL_VERSION; d[1] = NAV_CAP | nav_gimbal;
        nput32(d + 2, upper_id);
        nput16(d + 6, nav_tag(NAV_SELECT_ID, d, 0, 0));
        if (nav_transmit(NAV_SELECT_ID, d))
        { sender.hello_sent = 1; sender.hello_ms = now; }
    }
}
#elif BOARD_ROLE == BOARD_LOWER

#include "arm_math.h"
#include "../Task/chassis_task.h"

typedef struct {
    uint32_t tick;
    uint16_t ecd;
    int16_t rpm;
    uint8_t seen;
} nav_angle_t;
typedef struct {
    uint32_t first;
    int16_t low, high;
    int32_t ecd_low, ecd_high;
    uint8_t seen;
} nav_rate_bin_t;
typedef struct {
    uint8_t beacon_sent, sync_seq, challenge_sent, waiting, good, ack_flags;
    uint32_t beacon_ms, hello_ms, sync_ms, last_good_ms;
    uint32_t offset_ms;
    uint8_t offset_half;
    uint8_t pending, paired, seen, valid, high, rotation, braking, wz_permitted;
    uint8_t input[8], sample[8], last_rx, last_target;
    uint16_t ch0, ch1;
    uint32_t pair_ms, usb_ms, mapped_ms, last_usb_ms, captured_ms;
    uint8_t half_ms;
    float x, y, w;
} nav_receiver_t;
static nav_receiver_t receiver;
nav_cycle_t nav_cycle;
static nav_angle_t history[128];
static nav_rate_bin_t rates[9];
static uint8_t rate_bin, yaw_seen_once, wheel_seen, yaw_healthy;
static uint32_t last_yaw_ms, steady_since, wheel_ms[4];
static uint32_t last_cycle_ms, last_trace_ms;
static uint8_t cycle_started;
static float applied_x, applied_y;

static float nav_sqrt(float x)
{
#if defined(__CC_ARM)
    return __sqrtf(x);
#else
    return sqrtf(x);
#endif
}
static int32_t nav_delta(uint16_t to, uint16_t from)
{
    int32_t d = (int32_t)to - from;
    if (d >= 4096) d -= 8192;
    if (d < -4096) d += 8192;
    return d;
}
static const nav_angle_t *nav_angle_at(uint32_t tick)
{
    const nav_angle_t *a = &history[tick & 127u];
    return a->seen && a->tick == tick && a->ecd < 8192u ? a : 0;
}
void nav_lower_feedback(uint8_t i, const uint8_t d[8], uint32_t now)
{
    int16_t rpm = (int16_t)n16(d + 2);
    if (i < 4)
    {
        wheel_ms[i] = now;
        nav_diag.live.rpm[i] = rpm;
        if (n16(d) >= 8192u) wheel_seen &= (uint8_t)~(1u << i);
        else wheel_seen |= 1u << i;
    }
    else if (i == 4)
    {
        uint16_t ecd = n16(d);
        uint32_t gap = now - last_yaw_ms;
        nav_angle_t *a = &history[now & 127u];
        const nav_angle_t *last = nav_angle_at(last_yaw_ms);
        const nav_angle_t *back = nav_angle_at(now - 20u);
        nav_rate_bin_t *b = &rates[rate_bin];
        int32_t measured = 0;
        int32_t step = last ? nav_delta(ecd, last->ecd) : 0;
        /* A discontinuity invalidates this observation even if the raw
         * encoder is nominally in range. 20 counts/ms exceeds 15 rad/s. */
        yaw_healthy = ecd < 8192u && rpm >= -150 && rpm <= 150 &&
            (!last || gap > NAV_ANGLE_MAX_GAP_MS ||
             (step <= (int32_t)(20u * gap + 4u) && step >= -(int32_t)(20u * gap + 4u)));
        if (!yaw_seen_once || !yaw_healthy || !last || gap > NAV_ANGLE_MAX_GAP_MS)
            steady_since = now;
        /* 20 ms encoder check against measured RPM, in milliradians/s.
         * No float/trig, searching or unbounded loops inside the CAN ISR. */
        if (!back) back = nav_angle_at(now - 21u);
        if (back && yaw_healthy && now - back->tick <= 21u)
        {
            measured = nav_delta(ecd, back->ecd) * 76699 / (int32_t)(100u * (now - back->tick));
            int32_t diff = measured - rpm * 10472 / 100;
            if (diff > 130 || diff < -130) steady_since = now;
        }
        else steady_since = now;
        if (!b->seen || now - b->first >= 10u)
        {
            rate_bin = (uint8_t)((rate_bin + 1u) % 9u);
            b = &rates[rate_bin];
            b->first = now; b->seen = 1; b->low = b->high = rpm;
            b->ecd_low = b->ecd_high = measured;
        }
        if (measured < b->ecd_low) b->ecd_low = measured;
        if (measured > b->ecd_high) b->ecd_high = measured;
        if (rpm < b->low) b->low = rpm;
        if (rpm > b->high) b->high = rpm;
        a->tick = now; a->ecd = ecd; a->rpm = rpm; a->seen = yaw_healthy;
        last_yaw_ms = now; yaw_seen_once = 1;
    }
}

/* Interpolate only between actual CAN2 observations, across 8191 -> 0 too.
 * +1 means the next observation may still arrive. -1 means unrecoverable. */
static int nav_interpolate(uint32_t tick, uint8_t half, float *theta)
{
    unsigned l, r;
    const nav_angle_t *a = 0, *b = 0;
    float f;
    for (l = 0; l <= NAV_ANGLE_MAX_GAP_MS; ++l)
        if ((a = nav_angle_at(tick - l)) != 0) break;
    if (!a) return -1;
    for (r = half; r <= NAV_ANGLE_MAX_GAP_MS; ++r)
        if ((b = nav_angle_at(tick + r)) != 0) break;
    if (!b) return HAL_GetTick() - a->tick < NAV_ANGLE_MAX_GAP_MS ? 1 : -1;
    if (l + r > NAV_ANGLE_MAX_GAP_MS) return -1;
    f = l + r ? ((float)l + (half ? 0.5f : 0.0f)) / (float)(l + r) : 0.0f;
    *theta = control_wrap_deg(control_encoder_yaw(a->ecd, CHASSIS_YAW_ZERO_ECD,
                                CHASSIS_YAW_ECD_SIGN) + f * (float)nav_delta(b->ecd, a->ecd)
                                * CHASSIS_YAW_ECD_SIGN * (360.0f / 8192.0f));
    return 0;
}
static uint8_t nav_stable(uint32_t now)
{
    int16_t low = 32767, high = -32767;
    int32_t ecd_low = 1000000, ecd_high = -1000000;
    uint8_t i;
    if (!nav_diag.angle_valid || now - steady_since < NAV_RATE_WINDOW_MS) return 0;
    /* Nine 10 ms bins cover at least 80 ms at 1 kHz. Include the boundary
     * bin, conservatively. One RPM is ~0.10472 rad/s. */
    for (i = 0; i < 9; ++i)
    {
        const nav_rate_bin_t *b = &rates[i];
        if (!b->seen || now - b->first > NAV_RATE_WINDOW_MS + 12u) continue;
        if (b->ecd_low < ecd_low) ecd_low = b->ecd_low;
        if (b->ecd_high > ecd_high) ecd_high = b->ecd_high;
        if (b->low < low) low = b->low;
        if (b->high > high) high = b->high;
    }
    /* Integer RPM alone can hide changes near 0.13 rad/s. Also compare
     * all measured encoder rates, never just the two window endpoints. */
    return low <= high && (high - low) * 0.104719755f <= NAV_MAX_RATE_CHANGE &&
           (float)(ecd_high - ecd_low) <= NAV_MAX_RATE_CHANGE * 1000.0f &&
           !(low < 0 && high >= 0) && !(low <= 0 && high > 0);
}
static uint8_t nav_rotating(void)
{
    const nav_angle_t *a = nav_angle_at(last_yaw_ms);
    return a && a->rpm != 0;
}
static void nav_measure(uint32_t now)
{
    uint8_t i, mask = wheel_seen;
    int32_t sum = 0;
    for (i = 0; i < 4; ++i)
    {
        if (now - wheel_ms[i] > NAV_WHEEL_MAX_AGE_MS) mask &= (uint8_t)~(1u << i);
        sum += nav_diag.live.rpm[i];
    }
    nav_diag.live.wheel_mask = mask;
    /* Forward kinematics: common wheel speed measures the spin component.
     * Slip makes this a veto, never proof that the body is stationary. */
    nav_diag.live.body_rate = -(float)sum * (0.104719755f * WHEEL_RADIUS /
                                  (4.0f * GEAR_RATIO * WHEEL_TO_CORE_DISTANCE));
    nav_diag.angle_valid = yaw_seen_once && yaw_healthy && now - last_yaw_ms <= NAV_ANGLE_MAX_GAP_MS;
    nav_diag.stable_rate = nav_stable(now);
}
static uint8_t nav_independent_yaw_ok(void)
{
#ifdef NAV_OFFLINE_FIXTURE
    extern uint8_t nav_fixture_qualified;
    extern float nav_fixture_body_rate;
    return nav_fixture_qualified && control_abs(nav_fixture_body_rate) <= NAV_MAX_BODY_RATE;
#elif NAV_BENCH_3MPS || NAV_BRIDGE_VERIFIED
    return nav_body_gyro_ok(HAL_GetTick());
#else
    return 0;
#endif
}
static uint8_t nav_timing_ok(void)
{
#ifdef NAV_OFFLINE_FIXTURE
    extern uint8_t nav_fixture_qualified;
    return nav_fixture_qualified;
#elif NAV_BENCH_3MPS
    /* Bench only: UPPER checks incoming cadence before dispatch. LOWER
     * independently checks clock, consecutive samples and original age. */
    return nav_diag.sync_locked;
#else
    return NAV_BRIDGE_VERIFIED;
#endif
}
static uint8_t nav_sync_ok(uint32_t now)
{
    return upper_id && lower_id && receiver.good >= 3 &&
           now - receiver.last_good_ms <= NAV_SYNC_AGE_MS &&
           now - receiver.hello_ms <= BOARD_LINK_TIMEOUT_MS;
}
static nav_reason_t nav_health(uint32_t now)
{
    if (!selected || !board_motion_enabled()) return NAV_DISABLED;
    if (!nav_sync_ok(now)) return NAV_CLOCK;
    if (nav_gimbal && (!nav_diag.angle_valid || !board_yaw_enabled())) return NAV_ANGLE;
    if (nav_diag.live.wheel_mask != 15u) return NAV_WHEELS;
    if (!nav_gimbal || receiver.rotation || (receiver.wz_permitted && receiver.w != 0.0f) ||
        control_abs(lower_diag.omega_applied) > NAV_MAX_BODY_RATE ||
        control_abs(nav_diag.live.body_rate) > NAV_MAX_BODY_RATE) return NAV_ROTATING;
    if (!nav_diag.stable_rate) return NAV_RATE;
    if (!nav_timing_ok() || !nav_independent_yaw_ok()) return NAV_UNVERIFIED;
    if (nav_diag.neutral_required || receiver.braking) return NAV_BLOCKED;
    return NAV_OK;
}
static void nav_brake(nav_reason_t why, uint8_t require_zero)
{
    if (receiver.valid || receiver.pending || receiver.paired) ++nav_diag.brake_count;
    receiver.valid = receiver.pending = receiver.paired = receiver.high = 0;
    receiver.x = receiver.y = receiver.w = 0.0f;
    receiver.braking = applied_x != 0.0f || applied_y != 0.0f;
    if (require_zero) nav_diag.neutral_required = 1;
    nav_diag.high = nav_diag.ready = 0;
    nav_diag.live.tx = nav_diag.live.ty = 0.0f;
    nav_fault(why);
}
void nav_reset(nav_reason_t why)
{
    nav_brake(why, 0);
    memset(&receiver, 0, sizeof(receiver));
    upper_id = lower_id = 0;
    selected = nav_diag.sync_locked = nav_diag.confirmed = 0;
    nav_diag.neutral_required = 0;
    nav_sessions();
}
void nav_lower_input(const uint8_t d[8], uint16_t f, uint8_t continuous)
{
    uint8_t request = (f & (0x0c00u | NAV_SELECT)) == (0x0800u | NAV_SELECT);
    uint8_t frame = (f & NAV_GIMBAL) != 0;
    if (selected && (!continuous || !request || frame != nav_gimbal))
        nav_reset(!continuous ? NAV_BUS : NAV_DISABLED);
    if (!request) return;
    if (!selected)
    {
        selected = 1; nav_gimbal = frame;
        nav_sessions();
    }
    receiver.rotation = (f & (BOARD_CHASSIS_SPIN_FLAG | BOARD_CHASSIS_FOLLOW_FLAG)) != 0;
    /* An old PC yaw rate cannot resume after explicit spin. A raw repeat
     * does not count as a new selection. Preserve translation separately. */
    if (receiver.rotation) receiver.wz_permitted = 0;
    if (receiver.pending || receiver.paired)
    {
        ++nav_diag.pair_lost;
        nav_brake(NAV_INCOMPLETE, receiver.high || (n16(receiver.input + 4) & NAV_FAST));
    }
    if (!(f & NAV_PC))
    {
        /* Do not overwrite the first local fault with its echoed revoke. */
        if ((f & NAV_FAST) && !nav_diag.neutral_required) nav_brake(NAV_NOT_READY, 1);
        else if (receiver.valid) nav_brake(NAV_STALE, receiver.high);
        return;
    }
    if (!upper_id || !lower_id || (f & BOARD_CHASSIS_FOLLOW_FLAG))
    { ++nav_diag.no_session; nav_brake(NAV_NO_SESSION, 0); return; }
    if (f & NAV_PAIR)
    {
        memcpy(receiver.input, d, 8);
        receiver.pending = 1;
        receiver.pair_ms = HAL_GetTick();
        /* A zero planar request can always start stopping. Its wz still
         * needs a valid companion. No unverified nonzero is ever applied. */
        if (!(f & NAV_REPEAT) && n16(d) == RC_CH_CENTER_CNT && n16(d + 2) == RC_CH_CENTER_CNT)
        {
            receiver.x = receiver.y = receiver.w = 0.0f;
            nav_diag.live.tx = nav_diag.live.ty = 0.0f;
        }
    }
    else if (receiver.valid && ((f & 3u) != (receiver.last_rx & 3u) ||
                               n16(d) != receiver.ch0 || n16(d + 2) != receiver.ch1 ||
                               ((f & NAV_FAST) != 0) != receiver.high))
        nav_brake(NAV_INCOMPLETE, receiver.high || (f & NAV_FAST));
}

static void nav_pair(const uint8_t *p, uint32_t now)
{
    uint16_t f = n16(receiver.input + 4);
    uint8_t high = receiver.high || (f & NAV_FAST);
    /* Recover the nearest 32-bit USB timestamp before checking CRC. A
     * 16-bit wrap or an old packet with the same low word cannot renew it. */
    uint32_t whole = receiver.offset_ms;
    uint32_t estimate, usb;
    int32_t age;
    if (!receiver.pending) { ++nav_diag.old_seq; return; }
    if (!nav_sync_ok(now) || now - receiver.pair_ms > NAV_PAIR_MS)
    { ++nav_diag.pair_lost; nav_brake(NAV_INCOMPLETE, high); return; }
    estimate = now - (uint32_t)whole;
    usb = estimate + (int16_t)(n16(p + 2) - (uint16_t)estimate);
    if (!nav_check(NAV_SAMPLE_ID, p, receiver.input, usb))
    { nav_brake(NAV_CRC, high); return; }
    receiver.mapped_ms = usb + (uint32_t)whole;
    receiver.half_ms = receiver.offset_half;
    age = (int32_t)(now - receiver.mapped_ms);
    if (age < 0 || age > (int32_t)NAV_MAX_LATENCY_MS)
    { ++nav_diag.stale; nav_brake(NAV_STALE, high); return; }
    if (receiver.seen && !receiver.valid && now - receiver.captured_ms > PC_COMMAND_TIMEOUT_MS &&
        !(f & NAV_REPEAT) && (int32_t)(usb - receiver.last_usb_ms) > 0)
        receiver.seen = 0; /* safe sequence resync: full time + current session verified */
    if ((f & 3u) != (p[0] & 3u))
    { ++nav_diag.old_seq; nav_brake(NAV_ORDER, high); return; }
    if (receiver.seen && (!nav_next(p[0], receiver.last_rx) ||
        (int32_t)(usb - receiver.last_usb_ms) <= 0 ||
        ((f & NAV_REPEAT) ? p[1] != receiver.last_target : !nav_next(p[1], receiver.last_target))))
    { ++nav_diag.old_seq; nav_brake(NAV_ORDER, high); return; }
    if ((int16_t)n16(p + 4) < -10000 || (int16_t)n16(p + 4) > 10000)
    { nav_brake(NAV_ORDER, high); return; }
    receiver.usb_ms = usb;
    memcpy(receiver.sample, p, 8);
    receiver.pending = 0;
    receiver.paired = 1;
}

/* A new nonzero pair has one opportunity to rotate. Holding a target or
 * receiving another 0x320 without a marker can never call this transform. */
static void nav_commit(uint32_t now, nav_reason_t health)
{
    uint16_t f = n16(receiver.input + 4);
    uint16_t c0 = n16(receiver.input), c1 = n16(receiver.input + 2);
    const uint8_t *p = receiver.sample;
    uint8_t high = (f & NAV_FAST) != 0;
    int16_t wz = (int16_t)n16(p + 4);
    uint8_t zero = c0 == RC_CH_CENTER_CNT && c1 == RC_CH_CENTER_CNT && wz == 0;
    float theta = 0.0f, x, y;
    uint32_t dt = receiver.usb_ms - receiver.last_usb_ms;
    uint8_t phase = receiver.valid && (receiver.high || high) && nav_rotating();
#if NAV_BENCH_3MPS
    if (high && (!receiver.valid || dt < NAV_SAMPLE_PERIOD_MS - NAV_PERIOD_ERROR_MS ||
        dt > NAV_SAMPLE_PERIOD_MS + NAV_PERIOD_ERROR_MS ||
        (uint8_t)(p[0] - receiver.last_rx) != 1u))
    { nav_brake(NAV_MISSED, 1); return; }
#endif
    if (now - receiver.mapped_ms > NAV_MAX_LATENCY_MS)
    { ++nav_diag.stale; nav_brake(NAV_STALE, high || receiver.high); return; }
    if (!zero && (nav_diag.neutral_required || (receiver.braking && high)))
    { nav_brake(NAV_BLOCKED, 1); return; }
    if (!zero && (high || receiver.high) && (health != NAV_OK || wz != 0))
    { nav_brake(health == NAV_OK ? NAV_ROTATING : health, 1); return; }
    if (!zero && phase && (dt < NAV_SAMPLE_PERIOD_MS - NAV_PERIOD_ERROR_MS ||
        dt > NAV_SAMPLE_PERIOD_MS + NAV_PERIOD_ERROR_MS ||
        (uint8_t)(p[0] - receiver.last_rx) != 1u))
    { nav_brake(NAV_MISSED, 1); return; }
    if (f & NAV_REPEAT)
    {
        ++nav_diag.repeat_count;
        if (!receiver.valid || !receiver.seen || receiver.last_target != p[1] ||
            c0 != receiver.ch0 || c1 != receiver.ch1 || high != receiver.high ||
            (float)wz * 0.001f != receiver.w || (high && nav_rotating()))
        { nav_brake(NAV_DUPLICATE, high || receiver.high); return; }
        /* Only the transport sequence moves; no refresh of captured_ms. */
        receiver.last_usb_ms = nav_diag.live.usb_ms = receiver.usb_ms;
        receiver.last_rx = p[0]; nav_diag.live.rx = p[0];
        receiver.paired = 0;
        ++nav_diag.rx_count;
        return;
    }
    pc_velocity_decode(c0, c1, &x, &y);
    if (!high && x*x + y*y > NAV_ORDINARY_MPS * NAV_ORDINARY_MPS)
    {
        float m = nav_sqrt(x*x + y*y);
        /* Allow at most the codec's half-count-per-axis rounding error. */
        if (m > NAV_ORDINARY_MPS + 0.0021f)
        { nav_brake(NAV_NOT_READY, 1); return; }
        x *= NAV_ORDINARY_MPS / m;
        y *= NAV_ORDINARY_MPS / m;
    }
    if (nav_gimbal && (x != 0.0f || y != 0.0f))
    {
        float s, c, x0 = x;
        int result = nav_interpolate(receiver.mapped_ms, receiver.half_ms, &theta);
        if (result > 0) return;
        if (result < 0) { nav_brake(NAV_ANGLE, high || receiver.high); return; }
        arm_sin_cos_f32(theta, &s, &c);
        x = c * x0 - s * y;
        y = s * x0 + c * y;
        ++nav_diag.transform_count;
        if (phase)
        {
            float dx = x - receiver.x, dy = y - receiver.y;
            float rate = control_abs((float)history[last_yaw_ms & 127u].rpm * 0.104719755f);
            float speed = nav_sqrt(x*x + y*y);
            /* Two endpoint timing errors (2 ms each), encoder rounding,
             * both vector quantizations and the authorized acceleration. */
            float budget = NAV_ACCEL_MPS2 * (0.001f * (float)dt) + 0.005f +
                           speed * (0.004f * rate + 0.0016f);
            if (dx*dx + dy*dy > budget*budget)
            { nav_brake(NAV_PHASE, 1); return; }
        }
    }
    if (zero)
    {
        nav_diag.neutral_required = 0;
        receiver.braking = (applied_x != 0.0f || applied_y != 0.0f);
    }
    receiver.x = nav_diag.live.tx = x;
    receiver.y = nav_diag.live.ty = y;
    receiver.w = (float)wz * 0.001f;
    receiver.wz_permitted = !receiver.rotation;
    receiver.ch0 = c0; receiver.ch1 = c1;
    receiver.last_rx = p[0]; receiver.last_target = p[1];
    receiver.last_usb_ms = receiver.usb_ms;
    receiver.captured_ms = receiver.mapped_ms;
    receiver.valid = receiver.seen = 1;
    receiver.high = nav_diag.high = high;
    receiver.paired = 0;
    nav_diag.live.rx = p[0]; nav_diag.live.target = p[1];
    nav_diag.live.effective_ms = nav_diag.live.usb_ms = receiver.usb_ms;
    nav_diag.live.theta_deg = theta;
    nav_diag.live.latch_ms = now;
    ++nav_diag.rx_count; ++nav_diag.target_count; ++nav_diag.commit_count;
    nav_fault(NAV_OK);
}
void nav_lower_cycle(uint8_t enabled)
{
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - last_cycle_ms;
    uint8_t stalled = cycle_started && elapsed > 2u;
    nav_reason_t health;
    last_cycle_ms = now; cycle_started = 1;
    nav_cycle.selected = nav_cycle.valid = 0;
    nav_cycle.x = nav_cycle.y = nav_cycle.w = 0.0f;
    if (!enabled && selected) nav_reset(NAV_DISABLED);
    if (!selected) return;
    nav_cycle.selected = 1;
    nav_measure(now);
    if (receiver.braking && applied_x == 0.0f && applied_y == 0.0f) receiver.braking = 0;
    nav_diag.sync_locked = nav_sync_ok(now);
    health = nav_health(now);
    nav_diag.inhibit = (uint8_t)health;
    if (nav_diag.fault == NAV_CLOCK && nav_diag.sync_locked) nav_fault(NAV_OK);
    if (stalled)
    {
        steady_since = now;
        nav_brake(NAV_TASK_GAP, receiver.high);
        health = NAV_TASK_GAP;
    }
    else if (receiver.pending && now - receiver.pair_ms > NAV_PAIR_MS)
    {
        ++nav_diag.pair_lost;
        nav_brake(NAV_INCOMPLETE, receiver.high || (n16(receiver.input + 4) & NAV_FAST));
    }
    else if (health == NAV_DISABLED || health == NAV_CLOCK || health == NAV_WHEELS ||
             health == NAV_ANGLE || (receiver.high && health != NAV_OK))
    {
        nav_brake(health, receiver.high);
    }
    else if (receiver.valid && !receiver.braking && health != NAV_OK &&
             applied_x*applied_x + applied_y*applied_y > 1.000002f)
    {
        /* A smaller target does not instantly remove actual slew energy. */
        nav_brake(health, 1);
    }
    else if (receiver.paired) nav_commit(now, health);
    if (receiver.valid && now - receiver.captured_ms > PC_COMMAND_TIMEOUT_MS)
    { ++nav_diag.stale; nav_brake(NAV_STALE, receiver.high); }
#if NAV_BENCH_3MPS
    /* A stationary repeat may advance the link beat, never target age. */
    if (receiver.high && ((nav_rotating() && now - receiver.captured_ms > NAV_FAST_AGE_MS) ||
        now - (receiver.last_usb_ms + receiver.offset_ms) > NAV_FAST_AGE_MS))
#else
    if (receiver.high && nav_rotating() && now - receiver.captured_ms > NAV_FAST_AGE_MS)
#endif
        nav_brake(NAV_MISSED, 1);
    nav_diag.ready = health == NAV_OK && !nav_diag.neutral_required && !receiver.braking &&
                     receiver.w == 0.0f;
    if (receiver.valid)
    {
        nav_cycle.valid = 1;
        nav_cycle.x = receiver.x; nav_cycle.y = receiver.y;
        nav_cycle.w = receiver.wz_permitted ? receiver.w : 0.0f;
    }
}
void nav_slew(float tx, float ty, float *x, float *y, uint32_t tick)
{
    static uint32_t last;
    static uint8_t started;
    float dx, dy, ds, scale;
    const float step = NAV_ACCEL_MPS2 * 0.001f;
    /* A repeated scheduler tick gets no second increment. Discard missed
     * ticks rather than banking a larger step on the next iteration. */
    if (started && tick == last) return;
    started = 1; last = tick;
    dx = tx - *x; dy = ty - *y;
    ds = dx*dx + dy*dy;
    if (ds <= step*step) { *x = tx; *y = ty; return; }
    scale = step / nav_sqrt(ds);
    *x += dx * scale; *y += dy * scale;
}
void nav_lower_output(float x, float y, uint8_t saturated)
{
    uint32_t now = HAL_GetTick();
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    applied_x = nav_diag.live.ax = x;
    applied_y = nav_diag.live.ay = y;
    nav_diag.live.control_ms = now;
    nav_diag.live.saturated = saturated;
    nav_diag.live.angle_valid = nav_diag.angle_valid;
    nav_diag.live.reason = nav_diag.fault;
    nav_diag.live.ready = nav_diag.ready;
    nav_diag.live.inhibit = nav_diag.inhibit;
    if (selected && (now - last_trace_ms >= 10u || now == nav_diag.live.latch_ms ||
                     now == nav_diag.last_fault_ms))
    {
        uint32_t index = nav_diag.trace_count & 31u;
        nav_diag.trace[index] = nav_diag.live;
        ++nav_diag.trace_count;
        last_trace_ms = now;
    }
    __set_PRIMASK(mask);
}

static void nav_bad_clock(void)
{
    receiver.good = nav_diag.sync_locked = nav_diag.ready = 0;
    ++nav_diag.sync_bad;
    nav_brake(NAV_CLOCK, receiver.high);
}
static void nav_response(const uint8_t *d, uint32_t now)
{
    uint32_t total = now - receiver.sync_ms;
    uint32_t turn = d[5];
    uint32_t rtt, offset;
    uint8_t half;
    int32_t change;
    if (!receiver.waiting || d[4] != challenge[4])
    { ++nav_diag.old_seq; return; }
    if (!nav_check(NAV_RESPONSE_ID, d, challenge, 0)) return;
    receiver.waiting = 0;
    if (turn > NAV_RTT_MS) { nav_bad_clock(); return; }
    offset = receiver.sync_ms - n32(d);
    if (total < turn)
    {
        /* Independent 1 ms ticks can count one more edge on UPPER than
         * LOWER. For a -1 tick sample retain the signed midpoint (-0.5 ms)
         * as -1 + 0.5, even at wrap. Only the diagnostic RTT saturates. */
        if (turn - total != 1u) { nav_bad_clock(); return; }
        rtt = 0u;
        offset -= 1u;
        half = 1u;
    }
    else
    {
        rtt = total - turn;
        offset += rtt / 2u;
        half = (uint8_t)(rtt & 1u);
    }
    nav_diag.last_rtt = rtt;
    if (rtt > nav_diag.max_rtt) nav_diag.max_rtt = rtt;
    if (rtt > NAV_RTT_MS) { nav_bad_clock(); return; }
    change = (int32_t)(offset - receiver.offset_ms);
    if (receiver.good && (change < -1 || change > 1 ||
        control_abs((float)change + 0.5f * (float)((int32_t)half - receiver.offset_half)) > 1.0f))
    { nav_bad_clock(); return; }
    receiver.offset_ms = nav_diag.offset_ms = offset;
    receiver.offset_half = nav_diag.offset_half = half;
    if (receiver.good < 3) ++receiver.good;
    ++nav_diag.sync_good;
    receiver.last_good_ms = now;
}
uint8_t nav_receive(uint32_t id, const uint8_t d[8])
{
    uint32_t now = HAL_GetTick();
    if (id != NAV_SELECT_ID && id != NAV_SAMPLE_ID && id != NAV_RESPONSE_ID) return 0;
    if (!selected || !board_motion_enabled() || !lower_id)
    { ++nav_diag.no_session; return 1; }
    if (id == NAV_SELECT_ID)
    {
        if (d[0] != BOARD_PROTOCOL_VERSION || d[1] != (NAV_CAP | nav_gimbal) ||
            !n32(d + 2) || !nav_check(id, d, 0, 0)) return 1;
        if (upper_id && upper_id != n32(d + 2))
        {
            /* Rotate our nonce too. Neither a delayed old SELECT nor a peer
             * reset can revive a pair bound to the previous conversation. */
            nav_reset(NAV_NO_SESSION);
            return 1;
        }
        if (!upper_id)
        {
            upper_id = n32(d + 2);
            nav_diag.confirmed = 1;
            nav_sessions();
        }
        receiver.hello_ms = now;
    }
    else if (!upper_id) ++nav_diag.no_session;
    else if (id == NAV_SAMPLE_ID) nav_pair(d, now);
    else nav_response(d, now);
    return 1;
}
void nav_service(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t d[8], flags;
    if (!selected) return;
    if (!board_motion_enabled() || (upper_id && now - receiver.hello_ms > BOARD_LINK_TIMEOUT_MS))
    { nav_reset(NAV_NO_SESSION); return; }
    if (!lower_id)
    {
        lower_id = nav_nonce();
        if (!lower_id) return;
        nav_sessions();
    }
    if (receiver.good && now - receiver.last_good_ms > NAV_SYNC_AGE_MS) nav_bad_clock();
    if (upper_id)
    {
        uint8_t timely = cycle_started && now - last_cycle_ms <= 2u;
        flags = NAV_CAP | nav_gimbal;
        if (nav_sync_ok(now)) flags |= NAV_SYNCED;
        if (nav_diag.ready && timely && (flags & NAV_SYNCED) && !receiver.rotation &&
            board_yaw_enabled() && !nav_diag.neutral_required) flags |= NAV_READY;
        if (nav_diag.neutral_required || !timely) flags |= NAV_FAULT;
        if (!receiver.challenge_sent || now - receiver.sync_ms >= NAV_SYNC_MS ||
            ((receiver.ack_flags & NAV_READY) && !(flags & NAV_READY)) ||
            (flags != receiver.ack_flags && now - receiver.sync_ms >= 5u))
        {
            nput32(d, now); d[4] = receiver.sync_seq + 1u; d[5] = flags;
            nput16(d + 6, nav_tag(NAV_CHALLENGE_ID, d, 0, 0));
            if (nav_transmit(NAV_CHALLENGE_ID, d))
            {
                receiver.ack_flags = flags;
                receiver.sync_seq = d[4]; receiver.sync_ms = now;
                receiver.challenge_sent = receiver.waiting = 1;
                memcpy(challenge, d, 8);
            }
        }
    }
    if (!receiver.beacon_sent || now - receiver.beacon_ms >= NAV_HELLO_MS)
    {
        d[0] = BOARD_PROTOCOL_VERSION; d[1] = NAV_CAP;
        nput32(d + 2, lower_id);
        nput16(d + 6, nav_tag(NAV_BEACON_ID, d, 0, 0));
        if (nav_transmit(NAV_BEACON_ID, d))
        { receiver.beacon_sent = 1; receiver.beacon_ms = now; }
    }
}
#endif
#endif
