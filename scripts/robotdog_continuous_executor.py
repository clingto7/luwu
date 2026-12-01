#!/usr/bin/env python3
"""Continuous-command state machine and shadow-only JSONL worker.

CLI never imports XGO, opens a serial port, or moves hardware. Commands use
vendor units, NOT m/s or rad/s. A hardware adapter and transport-age checks
must be validated before deployment. Receive-time leases are not a hardware
watchdog and cannot protect against process death or a blocked driver.

Input: {"seq":1,"vx":10,"yaw":0,"ttl_s":0.25}, or {"stop":true}.
No automatic resume after expiry/fault: start a fresh worker explicitly.
"""
import argparse
import json
import math
import os
import select
import signal
import sys
import time


class ContinuousExecutor:
    def __init__(self, driver, now, max_session_s=10):
        self.driver = driver
        self.session_deadline = now + max_session_s
        self.last_time = now
        self.deadline = None
        self.last_seq = -1
        self.target = (0, 0)
        self.closed = False
        self.reason = None

    def stop(self, reason):
        if not self.closed:
            self.closed, self.reason, self.target = True, reason, (0, 0)
            self.driver.stop()

    def tick(self, now):
        if self.closed:
            return False
        if not math.isfinite(now) or now < self.last_time:
            self.stop('clock_error')
        elif now >= self.session_deadline:
            self.stop('session_expired')
        elif self.deadline is not None and now >= self.deadline:
            self.stop('command_expired')
        self.last_time = now
        return not self.closed

    def accept(self, message, now):
        if not self.tick(now):
            return False
        if isinstance(message, dict) and message.get('stop') is True:
            self.stop('requested'); return False
        try:
            seq, vx, yaw, ttl = (message[k] for k in ('seq', 'vx', 'yaw', 'ttl_s'))
            if type(seq) is not int or seq <= self.last_seq:
                raise ValueError('sequence must increase')
            if any(type(v) not in (int, float) or not math.isfinite(v) for v in (vx, yaw, ttl)):
                raise ValueError('nonfinite or nonnumeric input')
            if abs(vx) > 10 or abs(yaw) > 10 or not .05 <= ttl <= .25:
                raise ValueError('command outside probe bounds')
        except (KeyError, TypeError, ValueError):
            self.stop('invalid_command'); return False
        try:
            if (vx, yaw) != self.target:
                self.driver.apply(vx, yaw)
        except Exception:
            self.stop('driver_error')
            raise
        self.target, self.last_seq, self.deadline = (vx, yaw), seq, now + ttl
        return True


class ShadowDriver:
    def __init__(self, records):
        self.records = records

    def apply(self, vx, yaw):
        self.records.append(dict(event='would_apply', time_s=time.monotonic(), vx=vx, yaw=yaw))

    def stop(self):
        self.records.append(dict(event='would_stop', time_s=time.monotonic(), vx=0, yaw=0))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session-seconds', type=float, default=10)
    args = parser.parse_args()
    if not math.isfinite(args.session_seconds) or not .1 <= args.session_seconds <= 15:
        parser.error('session-seconds must be 0.1..15')
    records = []
    executor = ContinuousExecutor(ShadowDriver(records), time.monotonic(), args.session_seconds)

    def interrupted(signum, frame):
        raise InterruptedError(f'signal {signum}')

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupted)
    print(json.dumps(dict(event='ready', mode='shadow', hardware=False)), flush=True)
    buf = b''
    try:
        while executor.tick(time.monotonic()):
            readable, _, _ = select.select([sys.stdin.fileno()], [], [], .01)
            if not readable:
                continue
            chunk = os.read(sys.stdin.fileno(), 4096)
            if not chunk:
                executor.stop('truncated_input' if buf else 'eof'); break
            buf += chunk
            if len(buf) > 4096 or buf.count(b'\n') > 16:
                executor.stop('input_overflow'); break
            while b'\n' in buf and not executor.closed:
                line, buf = buf.split(b'\n', 1)
                try:
                    message = json.loads(line)
                except (ValueError, UnicodeError):
                    executor.stop('invalid_json'); break
                now = time.monotonic()
                accepted = executor.accept(message, now)
                records.append(dict(event='received', time_s=now, accepted=accepted,
                                    seq=message.get('seq') if isinstance(message, dict) else None))
                if len(records) > 5000:
                    executor.stop('input_overflow')
    except InterruptedError:
        executor.stop('signal')
    finally:
        executor.stop('shutdown')
        # Avoid stdout backpressure delaying lease expiry while running.
        for row in records:
            print(json.dumps(row), flush=True)
        print(json.dumps(dict(event='closed', reason=executor.reason, hardware=False)), flush=True)


if __name__ == '__main__':
    main()
