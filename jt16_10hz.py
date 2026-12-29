#!/usr/bin/python3
"""Check actual scan speed and, only at 5 Hz, request 10 Hz on this JT16.
Hesai Serial API 2.2, CMD 03 0A 01. No save, reset, or calibration command.
"""
from collections import deque
import os
from pathlib import Path
import statistics
import struct
import subprocess
import sys

import serial
from jt16_cloud import extract, serial_input
from read_jt16_factory import incoming, checksum, HEADER, END

UART = '/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A50285BI-if00-port0'
SPEED10 = bytes.fromhex('03 0a 01')


def observe(fd, timeout, target=None):
    """Wait for eight complete turns with consistent timestamps and packet counts."""
    buf = bytearray()
    turns = deque(maxlen=8)
    last_angle = last_time = None
    count = 0
    for chunk in incoming(fd, timeout):
        buf.extend(chunk)
        for packet in extract(buf):
            if packet[5] != 0:
                continue
            angle = struct.unpack_from('<H', packet, 16)[0]
            if last_angle is not None and angle + 18000 < last_angle:
                sec = packet[11] if packet[6] else int.from_bytes(packet[8:12], 'big') % 60
                stamp = sec * 1000000 + struct.unpack_from('<I', packet, 12)[0]
                if last_time is not None:
                    turns.append((count, ((stamp-last_time) % 60000000)/1e6))
                last_time, count = stamp, 0
                if len(turns) == turns.maxlen:
                    for hz in (5, 10):
                        if target and hz != target:
                            continue
                        if all(abs(dt*hz-1)<.06 and abs(n*hz-3000)<120 for n,dt in turns):
                            rate = len(turns)/sum(dt for _,dt in turns)
                            print(f'实测 {rate:.3f} Hz，每圈约 {statistics.median(n for n,_ in turns):.0f} 包。')
                            return hz
            count += 1
            last_angle = angle
    raise TimeoutError('无法确认稳定转速。请检查供电、串口及波特率。')


def request(fd, port):
    check_id = os.urandom(4)
    body = bytes([len(SPEED10)]) + SPEED10 + check_id
    with serial.Serial(str(port), 9600, timeout=.2, write_timeout=1, exclusive=True) as uart:
        uart.write(b'$LDCMD,' + body + checksum(body) + END)
        uart.flush()
        buf = bytearray()
        for chunk in incoming(fd, 2):
            buf.extend(chunk)
            while len(buf) >= 8:
                idx = buf.find(HEADER)
                if idx < 0:
                    del buf[:-6]
                    break
                del buf[:idx]
                if len(buf) < 8:
                    break
                size = 19 + buf[7]
                if len(buf) < size:
                    break
                ack = bytes(buf[:size])
                del buf[:size]
                if (ack[8:11] != SPEED10 or ack[-10:-6] != check_id
                        or ack[-2:] != END or checksum(ack[7:-6]) != ack[-6:-2]):
                    continue
                if ack[-11]:
                    raise RuntimeError(f'雷达拒绝 10 Hz 指令，故障码 {ack[-11]}。')
                print('雷达已确认 10 Hz 指令，正在等待转速稳定。')
                return
    print('未收到有效回执，直接测量转速，不重复发送。')


def main():
    data = Path(os.environ['JT16_PORT'])
    port = Path(os.environ.get('JT16_UART', UART))
    with serial_input(data, int(os.getenv('JT16_BAUD','3125000'))) as fd:
        if observe(fd, 15) == 10:
            print('当前已经是 10 Hz，未发送指令。')
            return
        if not port.exists() or port.samefile(data):
            raise RuntimeError('切换到 10 Hz 需要单独连接 FTDI 命令线，请检查 JT16_UART。')
        if subprocess.run(['fuser',str(port)],capture_output=True).returncode != 1:
            raise RuntimeError('命令串口已占用或无法检查。')
        request(fd, port)
        observe(fd, 15, target=10)


if __name__ == '__main__':
    try:
        main()
    except (OSError, RuntimeError, ValueError, KeyError) as err:
        sys.exit(f'10 Hz 启动检查失败：{err} 如需按当前转速查看，请使用 show-jt16.sh。')
