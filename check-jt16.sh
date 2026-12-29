#!/bin/bash
# Offline preflight. Does not open serial ports or send commands.
set -e
cd "$(dirname "$(readlink -f "$0")")"
source ./jt16-env.sh
command -v rviz2 >/dev/null || { echo "缺少 rviz2，请运行 bash setup-jt16.sh" >&2; exit 1; }
command -v fuser >/dev/null || { echo "缺少 fuser，请运行 bash setup-jt16.sh" >&2; exit 1; }
bash -n show-jt16.sh
bash -n show-jt16-10hz.sh
/usr/bin/python3 -B - <<'PY'
from pathlib import Path
import numpy as np
from builtin_interfaces.msg import Time
from jt16_cloud import load_angles, FACTORY
from jt16_filter import ScanRate, DEFAULTS, PROFILES, filter_points
import jt16_gyro_bias, jt16_imu_panel, read_jt16_factory, jt16_10hz
az,el=load_angles(FACTORY)
assert len(az)==len(el)==16 and np.allclose((az,el),load_angles(FACTORY.with_suffix('.csv')))
print('OK   16 通道出厂校准文件，二进制与 CSV 一致')
assert jt16_imu_panel.layout().size and jt16_imu_panel.status_strip('tracking').size
for name in ('JT16-filter.rviz','JT16.rviz'):
    assert '/jt16/points' in Path(name).read_text()
print('OK   ROS 2、RViz、IMU 显示依赖与字体')
r=ScanRate()
t=0
x=np.array([[1.,i*.02,0.,1.] for i in range(60)],dtype=np.float32)
for hz in (5,10,5):
    for i in range(8):
        t+=1000000000//hz
        r.observe(Time(sec=t//10**9,nanosec=t%10**9))
    assert r.hz==hz
    _,v,f,q=filter_points(x,dict(DEFAULTS,**PROFILES[hz]))
    assert len(f)>0 and len(v)==len(f)+len(q)
print('OK   5 Hz / 10 Hz 自动识别及点云滤波')
print('离线检查完成。未打开串口，未更改雷达设置。')
PY
