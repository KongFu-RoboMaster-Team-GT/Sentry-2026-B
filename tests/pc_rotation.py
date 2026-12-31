"""Offline CMD05 / CMD08 rotation study.

    python -B tests/pc_rotation.py

Feed a constant world vector (+V, 0) from rest. The UPPER board samples it
in the selected frame every 10 ms. LOWER holds that sample, slews the vector
in the input frame every 1 ms, then rotates it into the chassis frame.
The pre-slew column applies the same rotation to the held target for comparison.
Both vectors are reported back in world coordinates at the current tick.

Rates are prescribed absolute frame rates in rad/s, independent of CMD05 wz.
Ideal sampling, zero transport delay, no dropouts. Float32 codec and slew,
nearest-count yaw encoder, ideal trigonometry. No motor or navigation model.
All speeds are references before wheel mixing and power limiting. A physical
CMD06 response with fault_flags & 0x40 provides no speed measurement.

For u = R(-psi) v_world, du/dt = R(-psi) a_world - psi_dot J u, where J
rotates by +90 degrees. Navigation's 0.8 m/s^2 bounds only the world term.
The existing LOWER slew scales both deltas by the same factor so the largest
component changes by at most 1.5 m/s^2. Its Euclidean limit depends on angle.
"""

import math
import struct


DT = 0.001
HOLD = 10
WARMUP = 10_000
END = 30_000
ACCEL = 1.5
COUNTS = 340
RADIUS = 1020
RATES = (0.0, 1.0, -1.0, 2.53, -2.53)
FLOAT = struct.Struct("<f")


def f32(value):
    return FLOAT.unpack(FLOAT.pack(value))[0]


STEP = f32(ACCEL * f32(DT))
EDGE = f32(0.99999988)
# Rounding costs at most half a count per axis. An outward point may need
# one additional count on one axis. Include 2 um/s for float roundoff.
QERR = math.hypot(1.5, 0.5) / COUNTS + 2e-6


def codec(x, y):
    """Model the PC-only disk in signed count space after undoing axis signs."""
    def nearest(a):
        return int(f32(f32(abs(f32(a)) * COUNTS) + 0.5))

    a, b = nearest(x), nearest(y)
    if a * a + b * b > RADIUS ** 2:
        if a >= b:
            a -= 1
        else:
            b -= 1
    r2 = a * a + b * b
    assert r2 <= RADIUS ** 2
    k = EDGE if r2 == RADIUS ** 2 and a and b else 1.0
    u = math.copysign(f32(f32(a / COUNTS) * k), x)
    v = math.copysign(f32(f32(b / COUNTS) * k), y)
    assert math.hypot(u, v) <= 3.0
    assert math.hypot(u - x, v - y) <= QERR
    return u, v


def slew(x, y, u, v):
    """User/control_geometry.h control_slew_vector at the nominal task period."""
    dx, dy = f32(u - x), f32(v - y)
    largest = max(abs(dx), abs(dy))
    if largest <= STEP:
        return u, v
    k = f32(STEP / largest)
    return f32(x + f32(dx * k)), f32(y + f32(dy * k))


def trial(mode, rate, speed):
    x = y = 0.0
    pre = pre_peak = post = forward = bias = peak = 0.0
    # CMD08=1 with a rotating gimbal and stationary chassis, CMD08=0
    # with a rotating chassis, or CMD08=1 with a world-stabilized gimbal
    # and a spinning chassis. The last case rotates only after the slew.
    gimbal_rate = rate if mode == "gimbal" else 0.0
    body_rate = 0.0 if mode == "gimbal" else rate
    input_rate = body_rate if mode == "body" else gimbal_rate
    ecd_step = math.tau / 8192
    for i in range(END):
        t = i * DT
        if i % HOLD == 0:
            psi = input_rate * t
            u, v = codec(speed * math.cos(psi), -speed * math.sin(psi))
        old_x, old_y = x, y
        x, y = slew(x, y, u, v)
        assert max(abs(x - old_x), abs(y - old_y)) <= STEP + 2e-7
        if i < WARMUP:
            continue
        relative = (gimbal_rate - body_rate) * t
        theta = 0.0 if mode == "body" else round(relative / ecd_step) * ecd_step
        # R(body_yaw) R(theta) = R(body_yaw + theta).
        angle = body_rate * t + theta
        c, s = math.cos(angle), math.sin(angle)
        before = math.atan2(s * u + c * v, c * u - s * v)
        wx, wy = c * x - s * y, s * x + c * y
        after = math.atan2(wy, wx)
        pre += math.hypot(u, v)
        pre_peak = max(pre_peak, abs(before))
        post += math.hypot(wx, wy)
        forward += wx
        bias += after
        peak = max(peak, abs(after))
        assert math.hypot(wx, wy) <= 3.0 + 1e-6

    n = END - WARMUP
    # Separate sample hold, codec angle error and encoder quantization.
    assert pre_peak <= abs(input_rate) * (HOLD - 1) * DT + math.asin(QERR / speed) + ecd_step / 2
    if input_rate == 0:
        assert abs(forward / n - speed) < 1e-6 and peak <= ecd_step / 2 + 1e-12
    elif speed == 3:
        # Regression bands for the original slew. Rotating input components
        # cannot track 3 m/s without substantial lag at these two rates.
        if abs(rate) == 1:
            assert 1.65 < post / n < 1.72 and 54 < math.degrees(abs(bias) / n) < 58
        else:
            assert 0.63 < post / n < 0.70 and 75 < math.degrees(abs(bias) / n) < 80
        assert bias * rate > 0
    return pre / n, math.degrees(pre_peak), post / n, forward / n, math.degrees(bias / n), math.degrees(peak)


def main():
    if not __debug__:
        raise RuntimeError("Run without -O to enable regression assertions")
    print("CMD08 gimbal=1 (body fixed), body=0 (body turning), fixed=1 (gimbal fixed, body turning)")
    print("30 s per case, last 20 s measured. Speed in m/s, input/body rate in rad/s, angles in deg.")
    print("mode      rate req  pre_avg pre_peak  post_avg  world_x  bias_deg peak_deg")
    for mode in ("gimbal", "body", "fixed"):
        for speed in ((1, 2, 3) if mode == "gimbal" else (3,)):
            for rate in RATES:
                pre, pre_peak, post, vx, bias, peak = trial(mode, rate, speed)
                print(f"{mode:7} {rate:+5.2f} {speed:3d} {pre:8.4f} {pre_peak:8.3f} "
                      f"{post:9.4f} {vx:8.4f} {bias:+9.3f} {peak:8.3f}")
    print("Conservative continuous input tracking budget (m/s), ignoring sampling and rounding")
    for rate in (0.0, 1.0, 2.53):
        limits = [min(3.0, (ACCEL - a) / rate) if rate else 3.0 for a in (0.0, 0.8)]
        print(f"|rate|={rate:.2f}  constant world speed {limits[0]:.3f}  reserving 0.8 m/s^2 {limits[1]:.3f}")
    print("PASS  Offline reference vectors only. Vehicle speed and safety require separate checks.")


if __name__ == "__main__":
    main()
