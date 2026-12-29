#!/usr/bin/python3
"""Live JT16 serial point cloud for ROS 2 Jazzy or Humble (Linux, read-only).
Hesai JT16 User Manual J03-en-251210, section 3.1 and Appendix A.
Uses per-unit angles and a shared relative device clock. No motion compensation.
"""
import array
import csv
import calendar
import math
from pathlib import Path
import fcntl
import os
import select
import struct
import termios
import time
import tty
from contextlib import contextmanager

import numpy as np
import rclpy
from sensor_msgs.msg import PointCloud2, PointField, Imu
from builtin_interfaces.msg import Time

NOMINAL_AZ = np.array([193.49,193.56,193.53,193.56,193.64,193.67,193.73,193.82,
                 188.10,188.08,188.21,188.20,188.23,188.26,188.29,188.31])
NOMINAL_EL = np.array([0.01,2.68,5.41,8.09,10.73,13.39,16.04,18.71,
                 21.37,24.02,26.69,29.35,32.01,34.70,37.42,40.21])
MAGIC = bytes.fromhex('ee ff 01 08 00 00')
TCGETS2, TCSETS2, BOTHER = 0x802C542A, 0x402C542B, 0x1000
FACTORY = Path(__file__).resolve().with_name("JT16_factory.bin")

def validated_angles(az, el):
    # Sanity checks for swapped columns, wrong sensor, or misordered channels.
    if (az.shape != (16,) or el.shape != (16,) or
            not np.all(np.isfinite([az, el])) or np.any(np.diff(el) <= 0) or
            np.max(np.abs(az - NOMINAL_AZ)) > 5 or
            np.max(np.abs(el - NOMINAL_EL)) > 5):
        raise ValueError("Invalid JT16 channel angles or channel order")
    return np.deg2rad(az), np.deg2rad(el)

def decode_factory(raw):
    # Hesai SDK Udp1_8Parser::LoadCorrectionString, 16 AZ then 16 EL.
    if len(raw) not in (64, 68):
        raise ValueError("Unexpected JT16 correction payload length")
    if len(raw) == 68 and crc32_mpeg2(raw[:64]) != int.from_bytes(raw[64:], 'little'):
        raise ValueError("JT16 factory angle checksum failed")
    deg = np.frombuffer(raw, dtype='<i2', count=32).astype(float) / 100
    return validated_angles(deg[:16], deg[16:])

def load_angles(path):
    if path.suffix.lower() in ('.bin', '.dat'):
        return decode_factory(path.read_bytes())
    if path.suffix.lower() != '.csv':
        raise ValueError("Expected a JT16 .bin, .dat or .csv file")
    with path.open(encoding='utf-8-sig', newline='') as f:
        rows = csv.reader(f)
        header = [k.lower().replace(' ', '') for k in next(rows)]
        if header != ['laserid', 'elevation', 'azimuth']:
            raise ValueError("Expected LaserID,Elevation,Azimuth")
        values = sorted((int(i), float(el), float(az)) for i,el,az in rows)
    if [v[0] for v in values] != list(range(1,17)):
        raise ValueError("Expected exactly one row for each JT16 laser (1 to 16)")
    return validated_angles(np.array([v[2] for v in values]), np.array([v[1] for v in values]))

@contextmanager
def serial_input(path, baud):
    fd = os.open(path, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        saved = array.array('I', [0]*11)
        fcntl.ioctl(fd, TCGETS2, saved)
        try:
            # Python 3.10 on Ubuntu 22.04 supports setraw. Preserve pending input.
            tty.setraw(fd, when=termios.TCSANOW)
            cfg = termios.tcgetattr(fd)
            cfg[0] &= ~(termios.IXOFF | termios.IXANY | termios.INPCK | termios.IGNPAR)
            cfg[2] |= termios.CLOCAL | termios.CREAD
            cfg[2] &= ~(termios.CRTSCTS | termios.CSTOPB)
            cfg[4] = cfg[5] = termios.B3000000
            termios.tcsetattr(fd, termios.TCSANOW, cfg)
            opts = saved[:]
            fcntl.ioctl(fd, TCGETS2, opts)
            opts[2] = (opts[2] & ~termios.CBAUD) | BOTHER
            opts[9] = opts[10] = baud
            fcntl.ioctl(fd, TCSETS2, opts)
            yield fd
        finally:
            if os.path.exists(path):
                fcntl.ioctl(fd, TCSETS2, saved)
    finally:
        os.close(fd)

def crc_entry(i):
    n = i << 24
    for _ in range(8):
        n = ((n << 1) ^ (0x04C11DB7 if n & 0x80000000 else 0)) & 0xffffffff
    return n

TABLE = tuple(crc_entry(i) for i in range(256))

def crc32_mpeg2(data):
    value = 0xffffffff
    for b in data:
        value = ((value << 8) & 0xffffffff) ^ TABLE[(value >> 24) ^ b]
    return value

def crc_ok(packet):
    if len(packet) == 34:
        return crc32_mpeg2(packet[:30]+bytes(2)) == struct.unpack_from('<I',packet,30)[0]
    if len(packet) != 80:
        return False
    return crc32_mpeg2(packet[:76]) == struct.unpack_from('<I', packet, 76)[0]

def extract(buf):
    """Consume complete packets, preserving any trailing partial header or packet."""
    prefix = MAGIC[:5]
    while len(buf) >= 6:
        start = buf.find(prefix)
        if start < 0:
            del buf[:-4]
            break
        del buf[:start]
        if len(buf) < 6:
            break
        size = {0:80, 1:34}.get(buf[5])
        if not size:
            del buf[0]
            continue
        if len(buf) < size:
            break
        packet = buf[:size]
        if not crc_ok(packet):
            del buf[0]
            continue
        del buf[:size]
        yield packet

def imu_values(packet):
    # JT16 00.B0.1 uses fixed scales (manual 3.1.3). Recheck for >=00.B0.C.
    ax,ay,az,gx,gy,gz,seq = struct.unpack_from('<6hH',packet,16)
    a = 9.80665/8192
    w = math.pi/(180*32.8)
    return (ax*a,ay*a,az*a), (gx*w,gy*w,gz*w), seq

def imu_message(packet,stamp):
    acc,omega,seq = imu_values(packet)
    msg = Imu()
    msg.header.frame_id = 'jt16_imu'
    msg.header.stamp = stamp
    msg.orientation_covariance[0] = -1.0  # no attitude measurement
    msg.orientation.w = 1.0
    a, w = msg.linear_acceleration, msg.angular_velocity
    a.x,a.y,a.z = acc
    w.x,w.y,w.z = omega
    return msg,seq

class SensorClock:
    """Map device elapsed time to ROS time without trusting the unsynced date."""
    def __init__(self,node):
        self.node = node
        self.offset = None
        self.last = {}

    def stamp(self,packet):
        now = self.node.get_clock().now().nanoseconds
        y,m,d,h,mi,s,us = struct.unpack_from('<6BI',packet,6)
        if y == 0:
            sec = int.from_bytes(packet[8:12],'big')
        else:
            sec = calendar.timegm((1900+y,m,d,h,mi,s))
        ns = sec*1_000_000_000+us*1000
        if self.offset is None or abs((ns+self.offset)-now)>500_000_000:
            self.offset = now-ns
        self.offset = min(self.offset,now-ns)
        kind = packet[5]
        t = max(self.last.get(kind,0)+1,ns+self.offset)
        self.last[kind] = t
        return Time(sec=t//1_000_000_000,nanosec=t%1_000_000_000)

def packets(fd):
    buf = bytearray()
    last = time.monotonic()
    while rclpy.ok():
        if time.monotonic() - last > 5:
            raise RuntimeError('No valid JT16 packets for five seconds. Check power, port and baud rate.')
        if not select.select([fd], [], [], 0.2)[0]:
            continue
        data = os.read(fd, 16384)
        if not data:
            raise RuntimeError('USB adapter disconnected')
        buf.extend(data)
        for packet in extract(buf):
            last = time.monotonic()
            yield packet

def cloud(scan, stamp, angles_rad):
    az, el = angles_rad
    data = b''.join(scan)
    angles = np.ndarray((len(scan),1), '<u2', data, 16, (80,2))
    distance = np.ndarray((len(scan),16), '<u2', data, 18, (80,3)) * .004
    intensity = np.ndarray((len(scan),16), 'u1', data, 20, (80,3))
    azimuth = np.deg2rad(angles * .01) + az
    xy = distance * np.cos(el)
    xyz_i = np.stack((xy*np.sin(azimuth), xy*np.cos(azimuth),
                      distance*np.sin(el), intensity), axis=-1)
    points = xyz_i[(distance >= .15) & (distance <= 100)].astype('<f4')
    msg = PointCloud2()
    msg.header.frame_id = 'jt16'
    msg.header.stamp = stamp
    msg.width, msg.height = len(points), 1
    msg.fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
                  for i,name in enumerate(('x','y','z','intensity'))]
    msg.point_step, msg.row_step = 16, points.nbytes
    msg.is_dense = True
    msg.data = array.array('B', points.tobytes())
    return msg

def main():
    rclpy.init()
    node = rclpy.create_node('jt16_serial')
    pub = node.create_publisher(PointCloud2, '/jt16/points', 2)
    imu_pub = node.create_publisher(Imu, '/jt16/imu', 100)
    clock = SensorClock(node)
    prev_seq = None
    path = os.environ.get('JT16_PORT','/dev/ttyUSB0')
    baud = int(os.environ.get('JT16_BAUD','3125000'))
    try:
        chosen = os.environ.get('JT16_CORRECTION')
        if chosen or FACTORY.exists():
            path_angles = Path(chosen).expanduser().resolve() if chosen else FACTORY
            angles_rad = load_angles(path_angles)
            node.get_logger().info(f'Using 16 channel corrections from {path_angles}')
        else:
            angles_rad = validated_angles(NOMINAL_AZ, NOMINAL_EL)
            node.get_logger().warning('Using nominal JT16 angles. No unit calibration installed.')
        with serial_input(path, baud) as fd:
            scan, prev, frames, synced = [], 0, 0, False
            for packet in packets(fd):
                if packet[5] == 1:
                    imu,seq = imu_message(packet,clock.stamp(packet))
                    if prev_seq is None:
                        node.get_logger().info('JT16 IMU active on /jt16/imu (m/s^2, rad/s)')
                    elif (seq-prev_seq) % 65536 != 1:
                        node.get_logger().warning(f'IMU sequence gap: {prev_seq} to {seq}',throttle_duration_sec=2.)
                    prev_seq = seq
                    imu_pub.publish(imu)
                    continue
                angle = struct.unpack_from('<H',packet,16)[0]
                if angle + 18000 < prev:
                    if synced and scan:
                        msg = cloud(scan, clock.stamp(scan[-1]), angles_rad)
                        pub.publish(msg)
                        frames += 1
                        if frames == 1 or frames % 150 == 0:
                            node.get_logger().info(f'Scan {frames}: {msg.width} points, {len(scan)} packets')
                    scan, synced = [], True
                scan.append(packet)
                prev = angle
                if len(scan) > 1800:
                    raise RuntimeError('No azimuth wrap detected')
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()
