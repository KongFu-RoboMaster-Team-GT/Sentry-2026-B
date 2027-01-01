"""Offline CAN v5 tick-boundary regressions on the two production Keil images.

Run with python -B tests/run_nav_clock.py after building both targets.
Only the emulated peripherals, HAL ticks and CAN delivery are controlled.
"""
from binascii import crc_hqx
import struct

from run_nav_axf import Board, DATA, cmd, vel

CLOCK, ECHO = 0x326, 0x327
MASK = 0xffffffff
# Byte offsets in the production nav_diag_t (User/nav_sample.h).
UPPER_ID, LOWER_ID, COMMIT, CRC, OLD, STALE = 0, 4, 20, 28, 32, 44
GOOD, BAD, RTT, MAX_RTT, OFFSET, HALF, LOCK = 52, 56, 60, 64, 176, 180, 184


class Pair:
    def __init__(self, upper_start=1000, lower_start=1013):
        self.up, self.lo = Board('UPPER'), Board('LOWER')
        self.u0, self.l0 = upper_start, lower_start
        self.diag = self.lo.sym['nav_diag']

    def word(self, field):
        return self.lo.read(self.diag + field)

    def byte(self, field):
        return self.lo.cpu.mem_read(self.diag + field, 1)[0]

    def valid(self):
        return self.lo.cpu.mem_read(self.lo.sym['nav_cycle'] + 13, 1)[0]

    def begin(self, i, shift=0):
        u, l = self.up, self.lo
        assert not u.sent and not l.sent
        self.lt, self.ut = self.l0 + i, self.u0 + i
        l.prepare(self.lt, u)
        for index in range(5):
            l.cpu.mem_write(DATA, struct.pack('>HhhBB', 148 if index == 4 else 0, 0, 0, 30, 0))
            l.call('board_capture_feedback', index, DATA)
        l.call('board_link_poll')
        l.call('board_prepare_chassis_input')
        self.request = next((d for key, d in l.sent if key == CLOCK), None)
        u.prepare(self.ut + shift, l)
        u.write(u.sym['uwTick'], self.ut + max(0, shift))
        u.call('board_set_yaw_command', 0)
        if not i:
            reply = u.usb(cmd(9, b'\1') + cmd(8, b'\1'))
            assert reply[8] == reply[9] == b'\0'

    def poll(self, send_shift=0):
        self.up.write(self.up.sym['uwTick'], self.ut + send_shift)
        self.up.call('board_link_poll')
        return next((d for key, d in self.up.sent if key == ECHO), None)

    def deliver(self, delay=0):
        self.lo.prepare(self.lt + delay, self.up)


def replay(count, crossing):
    p = Pair()
    responses, crosses = [], 0
    for i in range(170 + (count - 1)*50 + 15):
        edge = int(crossing(i))
        p.begin(i, -edge)
        if i >= 170 and (i - 170) % 50 == 0:
            responses.append(p.up.usb(vel(.12 + i*(.0001 if count == 5 else .00001)))[5][0])
        echo = p.poll()
        p.deliver()
        if echo:
            assert echo[5] == edge
            crosses += edge
            assert p.word(OFFSET) == 13 and p.byte(HALF) == edge
        if i >= 170:
            assert p.byte(LOCK) and not p.word(BAD), (i, p.word(BAD), responses[-5:])
    assert responses == [0]*count and p.word(COMMIT) == count and p.valid()
    assert p.word(STALE) == p.word(MAX_RTT) == 0
    assert p.word(CRC) == p.word(OLD) == 0
    print(f'PASS {count} synthetic CMD05 accepted and committed, {crosses} crossings, '
          f'{p.word(GOOD)} valid sync replies, 0 bad')
    return crosses


def exchange(total, turn, shift, valid, wrap_at=None):
    """One reply after stable lock, with independently scheduled t2/t3/t4."""
    wrap = wrap_at is not None
    p = Pair(MASK-wrap_at, MASK-wrap_at) if wrap else Pair()
    for i in range(220):
        p.begin(i, shift if i >= 180 else 0)
        if i >= 180 and p.request:
            break
        p.poll(shift if i >= 180 else 0)
        p.deliver()
    assert p.request and p.byte(LOCK) and not p.word(BAD)
    if wrap:
        assert (p.lt & MASK) == MASK and (p.ut & MASK) == MASK
    good = p.word(GOOD)
    echo = p.poll(shift + turn)
    if turn > 2:
        # UPPER discards late replies. Also exercise LOWER with a valid
        # checksum and a prohibited processing interval.
        assert echo is None
        prefix = struct.pack('>BHIII', 5, ECHO, p.word(LOWER_ID), p.word(UPPER_ID), 0)
        body = struct.pack('>IBB', (p.ut + shift) & MASK, p.request[4], turn)
        tag = crc_hqx(prefix + p.request + body, 0xffff)
        p.up.sent.append((ECHO, body + struct.pack('>H', tag)))
    else:
        assert echo and echo[5] == turn
    p.deliver(total)
    case = total, turn, shift, wrap
    assert not p.word(CRC) and not p.word(OLD), case
    assert p.word(GOOD) == good + valid and p.word(BAD) == int(not valid), case
    assert p.byte(LOCK) == valid, case
    if valid:
        twice = 2*(p.lt - p.ut - shift) + total - turn
        assert (p.word(OFFSET), p.byte(HALF)) == ((twice // 2) & MASK, twice % 2), case
        assert p.word(RTT) == max(0, total - turn), case
    print(f'PASS total={total} turn={turn} shift={shift} wrap={wrap} locked={valid}')
    return i


def recovery():
    p = Pair()
    last = good = None
    for i in range(400):
        p.begin(i)
        if i == 170:
            assert p.up.usb(vel(.3))[5] == b'\0'
        reply = p.poll()
        if reply and i < 190:
            last = i
        if i >= 190:
            age = i - last
            if age <= 65:
                assert p.byte(LOCK) and p.valid()
            elif age == 66:
                assert not p.byte(LOCK) and not p.valid() and p.word(BAD) == 1
                good = p.word(GOOD)
            else:
                # No held motion may come back, even after three good replies.
                assert not p.valid() and p.word(COMMIT) == 1
                assert p.byte(LOCK) == (p.word(GOOD) >= good + 3)
            if reply and age < 75:
                p.up.sent = [(k, d) for k, d in p.up.sent if k != ECHO]
            elif reply and p.word(GOOD) == good:
                # Bad checksum and mismatched seq must not count as replies.
                corrupt = reply[:-1] + bytes([reply[-1] ^ 1])
                old = reply[:4] + bytes([reply[4] ^ 1]) + reply[5:]
                p.up.sent[:0] = [(ECHO, corrupt), (ECHO, old)]
                p.up.sent.append((ECHO, reply))  # replay after the valid frame
        p.deliver()
    assert p.byte(LOCK) and p.word(BAD) == 1 and p.word(CRC) == 1 and p.word(OLD) == 2
    print('PASS 65/66 ms expiry, CRC, sequence, replay, three good replies to relock, no revival')


def main():
    if not __debug__:
        raise RuntimeError('Assertions must be enabled')
    assert replay(5, lambda i: False) == 0
    assert replay(5, lambda i: 180 <= i < 260) > 0
    tick = exchange(0, 1, 0, True)
    exchange(1, 2, 0, True, wrap_at=tick)
    exchange(0, 2, 0, False)
    exchange(2, 3, 0, False)
    exchange(1, 0, 0, True)
    exchange(4, 2, 1, True)
    exchange(2, 0, 0, True)     # +1 ms offset change, exactly at the limit
    exchange(3, 0, 1, False)    # RTT alone out of bounds
    exchange(MASK, 0, 0, False)  # huge elapsed time must not alias to -1
    exchange(0, 1, 1, False)    # -1.5 ms jump including the negative half
    exchange(1, 0, -1, False)   # +1.5 ms jump
    recovery()
    assert replay(498, lambda i: (i // 40) % 2) > 500


if __name__ == '__main__':
    main()
