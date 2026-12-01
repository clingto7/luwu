#!/usr/bin/env python3
"""Bounded read-only XGO protocol probe. Never constructs XGO or writes settings.

Stream to the Pi with python3 -; requires serial port to be unused.
"""
import json
import struct
import time


def read_register(port, address, size, timeout_s=0.4):
    port.reset_input_buffer()
    packet = [0x55, 0, 9, 2, address, size]
    packet += [255 - ((9 + 2 + address + size) % 256), 0, 0xAA]
    start = time.monotonic()
    port.write(bytes(packet))
    buf = bytearray()
    while time.monotonic() - start < timeout_s:
        buf.extend(port.read(port.in_waiting or 1))
        while len(buf) >= 3:
            if buf[:2] != b'\x55\x00':
                del buf[0]
                continue
            length = buf[2]
            if not 8 <= length <= 64:
                del buf[0]
                continue
            if len(buf) < length:
                break
            frame = bytes(buf[:length])
            del buf[:length]
            if frame[-2:] != b'\x00\xaa' or sum(frame[2:-2]) % 256 != 255:
                continue
            if frame[4] != address or len(frame[5:-3]) != size:
                continue
            payload = frame[5:-3]
            result = dict(address=hex(address), size=size, frame_hex=frame.hex(),
                          payload_hex=payload.hex(), latency_ms=1000*(time.monotonic()-start),
                          time_ns=time.time_ns())
            if size % 4 == 0:
                result['floats_le'] = struct.unpack('<'+'f'*(size//4), payload)
            return result
    raise TimeoutError(f'No valid reply for {address:#x}, {size} bytes')


def main():
    import serial
    with serial.Serial('/dev/ttyAMA0', 115200, timeout=0.02, write_timeout=0.2,
                       exclusive=True) as port:
        for repeat in range(2):
            for addr, size in ((0x64, 4), (0x65, 24), (0x62, 4), (0x65, 24),
                               (0x63, 4), (0x65, 24), (0x07, 10), (0x65, 24)):
                result = read_register(port, addr, size)
                print(json.dumps(dict(repeat=repeat, **result)), flush=True)
                time.sleep(0.05)


if __name__ == '__main__':
    main()
