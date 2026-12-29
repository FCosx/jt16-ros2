#!/usr/bin/python3
"""ROS 2 JT16 filter experiment. Input is the calibrated XYZ + intensity cloud.
Outputs use the source timestamp and frame. No IMU or device commands.
"""
from array import array
from collections import deque
import numpy as np
from scipy.spatial import cKDTree
import rclpy
from rcl_interfaces.msg import SetParametersResult
from rclpy.parameter import Parameter
from sensor_msgs.msg import PointCloud2, PointField

DEFAULTS = dict(min_m=0.2, max_m=20.0, voxel_m=0.03, k=20, sigma=2.0,
                sor_mode='scaled')
PROFILES = {
    5: dict(voxel_m=0.03, k=20, sigma=2.0),
    10: dict(voxel_m=0.02, k=12, sigma=3.0),
}


class ScanRate:
    """Switch only on consistent source timestamps, independent of ROS delivery jitter."""
    def __init__(self):
        self.last = None
        self.periods = deque(maxlen=5)
        self.hz = None

    def observe(self, stamp):
        t = stamp.sec * 10**9 + stamp.nanosec
        prev, self.last = self.last, t
        if prev is None or t <= prev:
            self.periods.clear()
            return None
        self.periods.append((t-prev)*1e-9)
        if len(self.periods) == self.periods.maxlen:
            for hz in PROFILES:
                if hz != self.hz and sum(abs(p*hz - 1.) < .12 for p in self.periods) >= 4:
                    self.hz = hz
                    return hz
        return None


def validate(p):
    if not (0 <= p['min_m'] < p['max_m'] <= 100):
        return 'Require 0 <= min_m < max_m <= 100.'
    if not (p['voxel_m'] == 0 or .001 <= p['voxel_m'] <= 1):
        return 'voxel_m must be 0 (off) or 0.001 to 1.'
    if not (2 <= p['k'] <= 100 and 0 < p['sigma'] <= 20):
        return 'k must be 2 to 100, sigma must be positive and <= 20.'
    if p['sor_mode'] not in ('global','scaled','off'):
        return 'sor_mode must be global, scaled or off.'
    return ''


def voxelize(xyzi, size):
    """One centroid and mean reflectivity per occupied cubic cell."""
    if not size or not len(xyzi):
        return xyzi
    cell = np.floor(xyzi[:,:3].astype(float)/size).astype(np.int64)
    cell -= cell.min(axis=0)
    key = np.ravel_multi_index(cell.T, cell.max(axis=0)+1)
    _, idx, n = np.unique(key, return_inverse=True, return_counts=True)
    idx = idx.ravel()
    return np.column_stack([np.bincount(idx, weights=v)/n for v in xyzi.T]).astype('<f4')


def inliers(cloud, k, sigma, mode):
    if mode == 'off' or len(cloud) <= k:
        return np.ones(len(cloud), bool)
    xyz = cloud[:,:3].astype(float)
    dist,_ = cKDTree(xyz).query(xyz, k=k+1, workers=1)
    score = dist[:,1:].mean(axis=1)
    if mode == 'scaled':
        # Compensate for angular sampling becoming sparser with range.
        # Prevent close-range centroid spacing from dominating the threshold.
        score /= np.maximum(1., np.linalg.norm(xyz, axis=1))
    return score <= score.mean() + sigma * score.std(ddof=1)


def filter_points(points, p):
    d = np.linalg.norm(points[:,:3].astype(float),axis=1)
    keep = (np.isfinite(points).all(axis=1) & (d >= p['min_m']-1e-6)
            & (d <= p['max_m']+1e-6))
    ranged = points[keep]
    voxels = voxelize(ranged, p['voxel_m'])
    mask = inliers(voxels, p['k'], p['sigma'], p['sor_mode'])
    return ranged, voxels, voxels[mask], voxels[~mask]


def make_msg(source, data):
    m = PointCloud2()
    m.header = source.header
    m.fields = source.fields
    m.width, m.height = len(data), 1
    m.is_bigendian, m.is_dense = False, True
    m.point_step, m.row_step = 16, len(data)*16
    m.data = array('B', data.astype('<f4', copy=False).tobytes())
    return m


def main():
    rclpy.init()
    node = rclpy.create_node('jt16_filter')
    def params():
        return {n: node.get_parameter(n).value for n in DEFAULTS}
    for n,v in DEFAULTS.items():
        node.declare_parameter(n,v)
    node.declare_parameter('auto_rate', True)
    rate = ScanRate()
    def on_change(changes):
        p = params()
        p.update({c.name:c.value for c in changes if c.name in DEFAULTS})
        error = validate(p)
        return SetParametersResult(successful=not error,reason=error)
    if validate(params()):
        raise ValueError(validate(params()))
    node.add_on_set_parameters_callback(on_change)
    node.get_logger().info(f'JT16 filter settings {params()}')
    pubs = [node.create_publisher(PointCloud2,'/jt16/points_'+name,2)
            for name in ('range','voxel','filtered','rejected')]
    expected=[(name,i*4,PointField.FLOAT32,1) for i,name in enumerate(('x','y','z','intensity'))]
    def receive(msg):
        fields=[(v.name,v.offset,v.datatype,v.count) for v in msg.fields]
        if (fields != expected or msg.is_bigendian or msg.height!=1 or
                msg.point_step!=16 or len(msg.data)!=16*msg.width):
            node.get_logger().error('Expected JT16 packed XYZ intensity float32.',throttle_duration_sec=10.)
            return
        if node.get_parameter('auto_rate').value:
            previous = rate.hz or 5
            hz = rate.observe(msg.header.stamp)
            if hz is not None:
                current = params()
                # Leave manually tuned values alone. Only change the three
                # sampling-related parameters when leaving a stock profile.
                if all(current[k] == v for k,v in PROFILES[previous].items()):
                    changes = [Parameter(k, value=v) for k,v in PROFILES[hz].items()]
                    result = node.set_parameters_atomically(changes)
                    if not result.successful:
                        node.get_logger().error(result.reason)
                node.get_logger().info(f'{hz} Hz scan rate, filter settings {params()}')
        points = np.frombuffer(msg.data,dtype='<f4').reshape(-1,4)
        stages = filter_points(points,params())
        for i,(pub,data) in enumerate(zip(pubs,stages)):
            if i==2 or pub.get_subscription_count():
                pub.publish(make_msg(msg,data))
        node.get_logger().info('Raw %d / range %d / voxel %d / filtered %d / SOR rejected %d'
                               % (len(points),*map(len,stages)),throttle_duration_sec=30.)
    node.create_subscription(PointCloud2,'/jt16/points',receive,2)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__=='__main__':
    main()
