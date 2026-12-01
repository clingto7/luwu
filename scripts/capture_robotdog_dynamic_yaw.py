#!/usr/bin/env python3
"""Sample yaw around bounded motion: one second, or a fixed four-second profile.

Dry-run by default. Import probe_robotdog_feedback alongside this script.
Construction resets the dog. Serial reads and writes share one thread;
short read timeouts and deadline margins bound ordinary polling delays.
This is not an independent hardware watchdog.
"""
import argparse
import json
import math
import signal
import time

from probe_robotdog_feedback import read_register


def record(rows, event, **fields):
    rows.append(dict(event=event, time_ns=time.time_ns(), **fields))


def sample_until(dog, rows, deadline, clock=time, reader=read_register):
    while clock.monotonic() < deadline:
        remaining = deadline - clock.monotonic()
        if remaining < 0.025:
            clock.sleep(max(0, remaining))
            break
        start = clock.monotonic()
        requested_ns = time.time_ns()
        reply = reader(dog.ser, 0x64, 4, timeout_s=0.012)
        yaw = reply['floats_le'][0]
        if not math.isfinite(yaw) or abs(yaw) > 360:
            raise ValueError('Invalid yaw reply; aborting motion')
        record(rows, 'yaw', yaw_deg=yaw, request_ns=requested_ns,
               response_ns=reply['time_ns'], latency_ms=reply['latency_ms'])
        clock.sleep(max(0, min(deadline, start + 0.05) - clock.monotonic()))


def capture(dog, rows, clock=time, reader=read_register, speed=10, forward=0,
            profile='single'):
    if profile not in ('single', 'steady-left'):
        raise ValueError('Unknown motion profile')
    if profile == 'steady-left':
        duration = 4.0
        times = sorted({round(i*.2, 6) for i in range(20)} | {2.5})
        schedule = [(t, 10, 0 if t < 1 else 7 if t < 2.5 else 10) for t in times]
    else:
        duration = 1.0
        schedule = [(i*.2, forward, speed) for i in range(5)]
    sample_until(dog, rows, clock.monotonic()+1, clock, reader)
    start = clock.monotonic()
    record(rows, 'motion_start')
    try:
        for tick, (offset, vx, yaw) in enumerate(schedule):
            if clock.monotonic() >= start + duration:
                break
            if vx:
                dog.move_x(vx)
            dog.turn(yaw)
            record(rows, 'command', tick=tick, vx=vx, yaw=yaw,
                   elapsed_s=clock.monotonic()-start, scheduled_s=offset)
            next_offset = schedule[tick+1][0] if tick+1 < len(schedule) else duration
            sample_until(dog, rows, start+next_offset, clock, reader)
    finally:
        dog.stop()
        record(rows, 'stop_sent', elapsed_s=clock.monotonic()-start)
    sample_until(dog, rows, clock.monotonic()+4, clock, reader)


def interrupted(signum, frame):
    raise InterruptedError(f'signal {signum}')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--direction', choices=('left', 'right'), default='left')
    parser.add_argument('--turn-speed', type=int, choices=(6, 7, 8, 10), default=10)
    parser.add_argument('--forward', type=int, choices=(0, 10), default=0)
    parser.add_argument('--profile', choices=('single', 'steady-left'), default='single')
    args = parser.parse_args()
    speed = args.turn_speed if args.direction == 'left' else -args.turn_speed
    if args.profile != 'single' and (args.forward != 0 or args.turn_speed != 10 or args.direction != 'left'):
        parser.error('steady-left has fixed settings; do not combine with axis options')
    print(json.dumps(dict(event='plan', execute=args.execute, speed=speed, vx=args.forward,
                          profile=args.profile, duration_s=4 if args.profile=='steady-left' else 1,
                          phases=[{'duration_s':1,'vx':10,'yaw':0},
                                  {'duration_s':1.5,'vx':10,'yaw':7},
                                  {'duration_s':1.5,'vx':10,'yaw':10}] if args.profile=='steady-left' else None,
                          yaw_poll_hz=20)), flush=True)
    if not args.execute:
        return
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP, signal.SIGALRM):
        signal.signal(sig, interrupted)
    from xgolib import XGO
    dog = XGO.__new__(XGO)
    rows = []
    try:
        signal.alarm(15)
        XGO.__init__(dog, port='/dev/ttyAMA0')
        dog.ser.timeout = 0.003
        dog.ser.write_timeout = 0.05
        dog.stop()
        capture(dog, rows, speed=speed, forward=args.forward, profile=args.profile)
    finally:
        signal.alarm(0)
        try:
            if getattr(dog, 'ser', None) is not None:
                try:
                    if dog.ser.is_open:
                        dog.stop()
                finally:
                    dog.ser.close()
        finally:
            record(rows, 'closed')
            for row in rows:
                print(json.dumps(row), flush=True)


if __name__ == '__main__':
    main()
