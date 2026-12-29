#!/usr/bin/python3
"""JT16 gyro-only bias compensation. ROS units are m/s² and rad/s.

Initialize at rest, then track slow drift only in confirmed quiet windows.
Very slow uniform yaw is indistinguishable from bias with this IMU alone.
"""
from collections import deque
import math

import numpy as np
import rclpy
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Vector3Stamped
from std_msgs.msg import String

SECONDS = 20
CONFIRM_SECONDS = 5
TIME_CONSTANT = 30.0
MAX_RESIDUAL = math.radians(0.025)
MAX_SHIFT = math.radians(0.05)  # bound drift from this startup's estimate


MOTOR_HZ = 10.
IMU_HZ = 202.55  # fallback for offline arrays without timestamps


def cycle_means(x, width):
    """Sliding ~100 ms means. Overlap also checks motion across cycle edges."""
    sums = np.vstack((np.zeros(x.shape[1]), np.cumsum(x, axis=0)))
    return (sums[width:] - sums[:-width]) / width


def motor_cycle(w, times=None):
    """Test one second of gyro data (deg/s) for the JT16's 10 Hz vibration.

    The fit only classifies rest. Never subtract it from published samples.
    Work on short windows to avoid phase drift across the 20 s calibration.
    """
    if not 180 <= len(w) <= 225:
        return False
    t = np.arange(len(w))/IMU_HZ if times is None else np.asarray(times)-times[0]
    if not .85 < t[-1] < 1.15 or np.any(np.diff(t) <= 0):
        return False
    phase = (2*np.pi*MOTOR_HZ)*t
    basis = np.column_stack((np.ones(len(t)), np.cos(phase), np.sin(phase)))
    fit = np.linalg.lstsq(basis, w, rcond=None)[0]
    amplitude = np.linalg.norm(fit[1:,:2], axis=0)
    # Both horizontal axes must have a bounded, dominant motor component.
    if np.any(amplitude < .055) or np.any(amplitude > .26):
        return False
    residual = w - basis @ fit
    noise = residual.std(0)
    power = w[:,:2].var(0)
    if (np.any(noise[:2] > .065) or noise[2] > .11 or
            np.any(noise[:2]**2 > .5*power)):
        return False
    # Check all axes for slower motion, including movement superposed on
    # rotor vibration. A physical turn should still be present after averaging.
    width = round((len(t)-1) / (t[-1]*MOTOR_HZ))
    slow = cycle_means(residual, width)
    # Allow a small margin for a strong, coherent rotor signature only.
    # Independent peak, gravity, rate-step and bias checks remain active.
    strong = np.all(noise[:2]**2 < .3*power)
    rms_limit, peak_limit = (.030, .070) if strong else (.016, .055)
    return bool(slow.std(0).max() < rms_limit and np.abs(slow).max() < peak_limit)


def still(samples, bias=None, times=None):
    """Classify one second, retaining absolute motion and acceleration vetoes."""
    if not 180 <= len(samples) <= 225 or not np.isfinite(samples).all():
        return False
    a = samples[:, :3]
    w = np.rad2deg(samples[:, 3:])
    avg = w.mean(0)
    if bias is not None and np.linalg.norm(avg - np.rad2deg(bias)) > math.degrees(MAX_RESIDUAL):
        return False
    if not (9.4 < np.linalg.norm(a.mean(0)) < 10.2
            and np.abs(avg).max() < .35
            and a.std(0).max() < (.035 if bias is None else .020)
            and np.abs(a-a.mean(0)).max() < .18
            and np.abs(w-avg).max() < .45):
        return False
    # Preserve the quiet path for 5 Hz and only invoke the vibration
    # classifier when ordinary gyro limits would reject the block.
    if w.std(0).max() < (.09 if bias is None else .070):
        return True
    return motor_cycle(w, times)


def consistent(blocks):
    """Every block already passed its own vibration test. Reject changes of
    orientation or sustained changes in rate between the accepted seconds."""
    means = np.array([b.mean(0) for b in blocks])
    deviation = np.abs(means - means.mean(0))
    return (deviation[:,:3].max() < .015 and
            deviation[:,3:].max() < math.radians(.018))


class Bias:
    def __init__(self):
        self.block = []
        self.times = []
        self.blocks = deque(maxlen=SECONDS)
        self.prev = None
        self.start = None
        self.value = self.initial = None
        self.peak_limit = math.radians(.35)
        self.state = 'initializing'

    def reject(self):
        self.block.clear()
        self.times.clear()
        self.blocks.clear()
        if self.value is not None:
            self.state = 'hold'

    def update(self, t, sample):
        if self.prev is not None:
            gap = t - self.prev
            if gap <= 0 or gap > 1:
                self.__init__()
            elif gap > 0.02:
                self.reject()
        self.prev = t
        if self.value is not None:
            # Immediately discard partial windows on clear motion. A full
            # block must also pass the tighter checks before any bias change.
            if (math.dist(sample[3:], self.value) > self.peak_limit
                    or (self.block and math.dist(sample[:3], self.block[0][:3]) > .15)):
                self.reject()
                return self.value
        if not self.block:
            self.start = t
        self.block.append(tuple(sample))
        self.times.append(t)
        span = t - self.start
        if span < 1.0:
            return self.value
        values = np.asarray(self.block)
        self.block.clear()
        times, self.times = self.times, []
        if not still(values, self.value, times):
            self.reject()
            return self.value
        self.blocks.append(values)
        count = SECONDS if self.value is None else CONFIRM_SECONDS
        if len(self.blocks) < count:
            if self.value is not None:
                self.state = 'checking'
            return self.value
        if not consistent(self.blocks):
            self.reject()
            return self.value
        data = np.vstack(self.blocks)
        if self.value is None:
            self.initial = self.value = data[:, 3:].mean(0)
            if motor_cycle(np.rad2deg(values[:,3:]), times):
                self.peak_limit = math.radians(.45)
            self.blocks = deque(maxlen=CONFIRM_SECONDS)
            self.state = 'checking'
        else:
            # One bounded step per accepted second, never catch up for time in motion.
            alpha = -math.expm1(-span / TIME_CONSTANT)
            candidate = self.value + alpha * (data[:, 3:].mean(0) - self.value)
            if np.linalg.norm(candidate - self.initial) <= MAX_SHIFT:
                self.value = candidate
                self.state = 'tracking'
            else:
                self.reject()
        return self.value


def main():
    rclpy.init()
    node = rclpy.create_node('jt16_gyro_bias')
    output = node.create_publisher(Imu, '/jt16/imu_corrected', 100)
    bias_pub = node.create_publisher(Vector3Stamped, '/jt16/gyro_bias', 2)
    status = node.create_publisher(String, '/jt16/gyro_bias_state', 2)
    estimator = Bias()
    node.get_logger().info(f'Keep JT16 still for {SECONDS} consecutive seconds to initialize gyro bias.')
    last_status = None
    last_stamp = None

    def process(msg):
        nonlocal last_status, last_stamp
        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        a, w = msg.linear_acceleration, msg.angular_velocity
        previous = estimator.value
        b = estimator.update(t, (a.x,a.y,a.z,w.x,w.y,w.z))
        state = estimator.state
        if b is None:
            state = f'initializing {len(estimator.blocks)}/{SECONDS}'
        if (state != last_status or last_stamp is None or t < last_stamp
                or t-last_stamp >= 1 or b is not previous):
            status.publish(String(data=state))
            if state != last_status:
                node.get_logger().info(f'Gyro bias: {state}')
            last_status, last_stamp = state, t
            if b is not None:
                msg_b = Vector3Stamped()
                msg_b.header = msg.header
                msg_b.vector.x,msg_b.vector.y,msg_b.vector.z = map(float,b)
                bias_pub.publish(msg_b)
        if b is None:
            return
        if previous is None:
            node.get_logger().info(f'Initial gyro bias in deg/s: {np.rad2deg(b)}')
        # Subtract from a deserialized copy. The raw topic is never modified.
        w.x,w.y,w.z = float(w.x-b[0]),float(w.y-b[1]),float(w.z-b[2])
        output.publish(msg)

    node.create_subscription(Imu, '/jt16/imu', process, 500)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
