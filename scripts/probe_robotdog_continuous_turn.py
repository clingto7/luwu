#!/usr/bin/env python3
"""Supervised 1-second motion or 2-second forward-to-arc transition, then stop.

Dry-run by default. Stream to the Pi with python3 - --execute.
XGO construction resets the robot. This is not a hardware watchdog.
"""
import argparse
import json
import signal
import time


def emit(event, **fields):
    print(json.dumps(dict(event=event, time_ns=time.time_ns(), **fields)), flush=True)


def interrupted(signum, frame):
    raise InterruptedError(f"signal {signum}")


def sample_sensors(dog, event):
    yaw = dog.read_yaw()
    imu = dog.read_imu()
    emit(event, yaw=yaw, imu=imu,
         imu_rx_addr=getattr(dog, 'rx_ADDR', None),
         imu_rx_count=getattr(dog, 'rx_COUNT', None),
         imu_buffer_hex=bytes(dog.rx_data[:24]).hex())


def run_motion(dog, mode='turn', clock=time, trace=None):
    start = clock.monotonic()
    ticks = 10 if mode == 'transition' else 5
    deadline = start + ticks * 0.2
    sent = 0
    for tick in range(ticks):
        if clock.monotonic() >= deadline:
            break
        if mode in ('forward', 'arc', 'transition'):
            dog.move_x(10)
        if mode in ('turn', 'arc'):
            dog.turn(10)  # runtime=0: no intermediate zero command
        if mode == 'transition':
            dog.turn(0 if tick < 5 else 10)
        if trace is not None:
            trace.append(dict(tick=tick, elapsed_s=clock.monotonic()-start,
                              yaw=(0 if tick < 5 else 10) if mode == 'transition'
                              else (10 if mode in ('turn', 'arc') else 0)))
        sent += 1
        remaining = min(deadline, start + (tick + 1) * 0.2) - clock.monotonic()
        if remaining > 0:
            clock.sleep(remaining)
    return sent


def run_turn(dog, clock=time):
    return run_motion(dog, 'turn', clock)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--mode', choices=('turn', 'forward', 'arc', 'transition'), default='turn')
    args = parser.parse_args()
    emit('plan', mode=args.mode, speed=10,
         duration_s=2 if args.mode == 'transition' else 1, refresh_period_s=0.2,
         execute=args.execute, constructor_resets=True)
    if not args.execute:
        return
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP, signal.SIGALRM):
        signal.signal(sig, interrupted)
    # Allocate before __init__ so cleanup can still access an opened serial port
    # if initialization is interrupted after resetting the dog.
    from xgolib import XGO
    dog = XGO.__new__(XGO)
    try:
        signal.alarm(12)
        emit('connecting')
        XGO.__init__(dog, port='/dev/ttyAMA0')
        emit('ready', firmware=dog.version)
        dog.stop()
        sample_sensors(dog, 'sensors_before')
        emit('motion_start')
        trace = []
        count = run_motion(dog, args.mode, trace=trace)
        dog.stop()
        emit('stop_sent', command_updates=count, updates=trace)
        time.sleep(1.0)
        sample_sensors(dog, 'sensors_after')
    finally:
        signal.alarm(0)
        if getattr(dog, 'ser', None) is not None:
            try:
                if dog.ser.is_open:
                    dog.stop()
            finally:
                dog.ser.close()
        emit('closed')


if __name__ == '__main__':
    main()
