"""Classical CAN1 scheduling envelope, not a measured bus trace.
At 1 Mbit/s time in us equals bits. All messages standard 11-bit, DLC 8.
The model deliberately makes no guesses about real electrical errors.
"""
from collections import Counter, defaultdict
from heapq import heappop, heappush
from itertools import count

UP = (0x1fe, 0x200, 0x320, 0x321, 0x322, 0x323, 0x325, 0x327)
LOW = (0x324, 0x326, 0x328, 0x32f)
STATUS = 0x32f
assert not set(UP) & set(LOW)


def traffic(v5, overload=False):
    # Standalone feedback senders. Rates are stress assumptions, not claims.
    rates = {i: 1000 for i in [0x201, 0x202, 0x203, 0x207, 0x1fe, 0x200]}
    rates.update({0x320: 100, 0x321: 500, 0x324: 50, STATUS: 50})
    rates.update({0x323: 20, 0x325: 25, 0x326: 50, 0x327: 50, 0x328: 25}
                 if v5 else {0x322: 50})
    if overload:
        rates.update({0x210: 1000, 0x211: 1000})
    return rates


def simulate(v5, bits, phase, overload=False, duration=2_000_000):
    """Two 3-mailbox controllers with ID priority, one per individual motor.
    Fixed phase approximation for steady-state sync requests/replies. Firmware
    backpressure, electrical faults, IRQ jitter and RTT are tested separately.
    """
    rates = traffic(v5, overload)
    events, serial = [], count()
    waiting = defaultdict(list)
    queued, busy, done, lost, expired = (Counter() for _ in range(5))
    status, delay = [], defaultdict(list)
    priority = [0x320, 0x321, 0x323, 0x327, 0x325, STATUS, 0x324, 0x326, 0x328] if v5 else [
        0x320, 0x322, 0x321, 0x324, STATUS]

    def post(t, i, first):
        rank = priority.index(i) if i in priority else 20
        heappush(events, (t, rank, next(serial), i, first))

    for i, hz in rates.items():
        start = phase if i in LOW else 0
        if v5:
            start += {0x324: 10000, 0x325: 2000, 0x326: 3000, 0x327: 4000,
                      0x328: 1000}.get(i, 0)
        if i in (0x1fe, 0x200):
            start = 180 if i == 0x1fe else 400
        for t in range(start, duration, 1_000_000 // hz):
            post(t, i, t)
    now = 0
    while events or any(waiting.values()):
        if not any(waiting.values()):
            now = max(now, events[0][0])
        while events and events[0][0] <= now:
            t, _, _, i, first = heappop(events)
            owner = 'upper' if i in UP else ('lower' if i in LOW else i)
            if isinstance(owner, str) and len(waiting[owner]) >= 3:
                busy[i] += 1
                if v5 and i in (STATUS, 0x324, 0x320, 0x321, 0x323, 0x325, 0x326, 0x327, 0x328):
                    if t-first < (8000 if i == 0x323 else 9000):
                        post(t+1000, i, first)
                continue
            heappush(waiting[owner], (i, t, first))
            queued[i] += 1
        for owner in ('upper', 'lower'):
            q = waiting[owner]
            for slot in q[:]:
                if now-slot[1] >= 10000 and (v5 or owner == 'upper'):
                    expired[slot[0]] += 1
                    q.remove(slot)
            q.sort()
        contenders = [(q[0][0], owner) for owner, q in waiting.items() if q]
        if not contenders:
            continue
        i, owner = min(contenders)
        # bxCAN one-shot: only the mailbox that entered arbitration can lose.
        if not v5 and owner != 'lower' and waiting['lower']:
            lost[heappop(waiting['lower'])[0]] += 1
        _, _, first = heappop(waiting[owner])
        now += bits
        done[i] += 1
        delay[i].append(now-first)
        if i == STATUS:
            status.append(now)
    gaps = [b-a for a, b in zip([0]+status, status+[duration])]
    return (done[STATUS], max(gaps), lost[STATUS], busy[STATUS], expired[STATUS],
            max(delay[0x320], default=0), max(delay[0x323], default=0))


def main():
    assert __debug__
    assert sum(traffic(False).values()) == 6750 and sum(traffic(True).values()) == 6870
    print('1 Mbit/s, 2 s per phase, 10 LOWER phases 0..900 us; 4 feedback streams assumed at 1 kHz')
    for v5 in (False, True):
        hz = sum(traffic(v5).values())
        print(f'v{4+v5} steady {hz} frames/s {hz*111/10000:.3f}..{hz*135/10000:.3f}%')
        for bits in (111, 121, 135):
            samples = [simulate(v5, bits, phase) for phase in range(0, 1000, 100)]
            received = sum(x[0] for x in samples)
            gap = max(x[1] for x in samples)
            print(f'{bits} bits: 32F completed {received}/1000 max gap {gap/1000:.3f} ms '
                  f'one-shot losses {sum(x[2] for x in samples)} '
                  f'max latency 320 {max(x[5] for x in samples)/1000:.3f} ms '
                  f'323 {max(x[6] for x in samples)/1000:.3f} ms')
            if v5:
                assert received == 1000 and gap < 100000
            else:
                assert received < 1000
    s = simulate(True, 135, 0, True)
    assert s[0] < 100 and s[1] > 100000 and s[4] > 0, s
    print(f'overload 2 additional 1 kHz streams: offered {sum(traffic(True, True).values())*135/10000:.3f}%, '
          f'32F completed {s[0]}/100, expired {s[4]}, gap {s[1]/1000:.3f} ms; cannot guarantee status')
    print('PASS deterministic arbitration stress model; results are not vehicle loss probabilities')


if __name__ == '__main__':
    main()
