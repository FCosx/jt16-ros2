#!/usr/bin/python3
"""Read one JT16's stored correction using the two Hesai kit adapters.

Run with the point-cloud viewer closed and specify both ports by role.
Protocol reference: HesaiLidar_SDK_2.0 SerialClient::GetCorrectionInfo.
Does not write calibration or firmware. Temporarily switches the output mode.
"""
import argparse
import os
from pathlib import Path
import select
import struct
import time

import numpy as np
import serial
from jt16_cloud import FACTORY, MAGIC, crc32_mpeg2, crc_ok, decode_factory, serial_input

HEADER = b'$LDACK,'
END = b'\xee\xff'
PAUSE = b'\x03\x01\x00'
RESUME = b'\x03\x00\x00'
GET = b'\x02\x07\x00'

def checksum(payload):
    v = crc32_mpeg2(payload + bytes((-len(payload)) % 4))
    return struct.pack('<I', v)

def incoming(fd, timeout):
    until = time.monotonic() + timeout
    while (remaining := until - time.monotonic()) > 0:
        if select.select([fd], [], [], remaining)[0]:
            chunk = os.read(fd, 16384)
            if not chunk:
                raise OSError("JT16 data adapter disconnected")
            yield chunk

def streaming(fd, timeout=2):
    buf = bytearray()
    good = 0
    for chunk in incoming(fd, timeout):
        buf.extend(chunk)
        while len(buf) >= 80:
            start = buf.find(MAGIC)
            if start == -1:
                del buf[:-5]
                break
            del buf[:start]
            if len(buf) < 80:
                break
            if crc_ok(buf[:80]):
                good += 1
                if good == 4:
                    return True
                del buf[:80]
            else:
                del buf[:1]
    return False

def query(fd, uart, command, timeout):
    if command not in (GET, PAUSE, RESUME):
        raise ValueError("Unsupported command")
    body = bytes([len(command)]) + command + os.urandom(4)
    uart.write(b'$LDCMD,' + body + checksum(body) + END)
    uart.flush()
    buf = bytearray()
    for chunk in incoming(fd, timeout):
        buf.extend(chunk)
        while len(buf) >= 8:
            i = buf.find(HEADER)
            if i < 0:
                del buf[:-6]
                break
            del buf[:i]
            if len(buf) < 8:
                break
            total = 19 + buf[7]
            if len(buf) < total:
                break
            response = bytes(buf[:total])
            del buf[:total]
            if response[-2:] != END or checksum(response[7:-6]) != response[-6:-2]:
                continue
            payload = response[7:-10]
            if payload[1:4] != command:
                continue
            if payload[-1]:
                raise RuntimeError(f'JT16 rejected {command.hex()} with code {payload[-1]}')
            return payload[4:-1]
    raise TimeoutError(f'No valid JT16 response to {command.hex()}')

def read_device(fd, uart):
    readings = []
    try:
        try:
            query(fd, uart, PAUSE, 2)
        except TimeoutError:
            print('No pause acknowledgement, checking for a correction response.')
        for _ in range(2):
            info = query(fd, uart, GET, 5)
            if not info or len(info) != info[0]+1:
                raise ValueError('Invalid correction data length')
            raw = info[1:]
            decode_factory(raw)
            readings.append(raw)
    finally:
        for _ in range(2):
            try:
                query(fd, uart, RESUME, 1.5)
            except (TimeoutError, RuntimeError):
                pass
            if streaming(fd):
                print('Live JT16 packets confirmed after query.')
                break
        else:
            raise RuntimeError('Could not verify return to scanning mode. Check power and USB.')
    if readings[0] != readings[1]:
        raise ValueError('The two calibration reads differ. Refusing to install.')
    return readings[0]

def save(raw, path):
    az, el = np.rad2deg(decode_factory(raw))
    lines = ['LaserID,Elevation,Azimuth'] + [
        f'{i+1},{el[i]:.2f},{az[i]:.2f}' for i in range(16)]
    table = ('\n'.join(lines)+'\n').encode()
    out = [(path.with_suffix('.csv'), table), (path, raw)]
    for f, data in out:
        if f.exists() and f.read_bytes() != data:
            raise FileExistsError(f'{f} contains a different calibration. Keep the units separate.')
    for f, data in out:
        if not f.exists():
            with f.open('xb') as stream:
                stream.write(data)
    print('Verified both reads and saved',path,'and',path.with_suffix('.csv'))

if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--data', type=Path, required=True, help='JT16 RS485 point cloud input')
    p.add_argument('--uart', type=Path, required=True, help='JT16 USB-to-UART command dongle')
    p.add_argument('--baud', type=int, default=3125000)
    args = p.parse_args()
    if args.data.samefile(args.uart):
        p.error('Two separate ports are required.')
    with serial_input(args.data, args.baud) as fd:
        if not streaming(fd):
            raise RuntimeError("No valid JT16 data. No commands sent.")
        with serial.Serial(str(args.uart), 9600, timeout=0.2, write_timeout=1, exclusive=True) as uart:
            raw = read_device(fd, uart)
    save(raw, FACTORY)
