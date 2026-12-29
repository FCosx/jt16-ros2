#!/usr/bin/python3
"""Native RViz Image display for /jt16/imu. Raw and bias-corrected rates shown side by side."""
from collections import deque
from functools import lru_cache
import math
import time
import cv2
import numpy as np
from PIL import Image as Canvas, ImageDraw, ImageFont
import rclpy
from sensor_msgs.msg import Imu, Image
from std_msgs.msg import String

W,H=660,820
BG=(12,19,31)
FG=(230,239,249)
DIM=(160,184,210)
GRID=(46,63,85)
COLORS=[(255,155,100),(65,225,186),(98,186,255)]
def layout():
    pic=Canvas.new('RGB',(W,H),BG)
    pen=ImageDraw.Draw(pic)
    def label(x,y,text,size,color=FG,bold=False):
        style='Bold' if bold else 'Regular'
        font=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-'+style+'.ttc',size,index=2)
        pen.text((x,y),text,fill=color,font=font,anchor='lm')
    label(26,41,'JT16    /    六轴 IMU',34,FG,True)
    for i,(title,unit) in enumerate([('加速度','m/s²'),('角速度','°/s')]):
        y=112+336*i
        label(26,y,title,29,FG,True)
        label(144,y,unit,26,DIM)
        if i==0:
            label(410,y,'最近 5 秒 · 波动',23,DIM)
        else:
            label(238,y,'原始',25,FG)
            label(441,y,'补偿后',25,COLORS[1])
        for k,axis in enumerate('XYZ'):
            mid=y+69+k*89
            label(26,mid,axis,29,COLORS[k],True)
            if i:continue
            pen.line([(226,mid),(632,mid)],fill=GRID,width=2)
            for col in range(6):
                x=226+81*col
                pen.line([(x,mid-31),(x,mid+31)],fill=GRID,width=1)
        pen.line([(24,y-40),(636,y-40)],fill=GRID,width=2)
    pen.line([(24,746),(636,746)],fill=GRID,width=2)
    label(26,780,'角速度 · 0.5 秒均值',24,DIM)
    return np.asarray(pic)

@lru_cache(maxsize=32)
def status_strip(state):
    pic=Canvas.new('RGB',(390,70),BG)
    font=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Bold.ttc',26,index=2)
    text,color={
        'checking': ('补偿中 · 确认静止',COLORS[2]),
        'tracking': ('静止 · 更新零偏',COLORS[1]),
        'hold': ('补偿中 · 保持零偏',COLORS[0]),
    }.get(state,('等待补偿数据',DIM))
    if state.startswith('initializing '):
        text,color='请静止 · '+state.split()[1]+' 秒',COLORS[0]
    ImageDraw.Draw(pic).text((362,33),text,fill=color,font=font,anchor='rm')
    return np.asarray(pic)

def draw(base,history,stale,corrected,state=''):
    img=base.copy()
    if stale or not history:
        cv2.putText(img,'NO DATA',(440,50),0,1.,COLORS[0],2,cv2.LINE_AA)
        return img
    a=np.array(history)
    t=a[:,0]
    if len(t)>1 and t[-1]>t[0]:
        rate=(len(t)-1)/(t[-1]-t[0])
        cv2.putText(img,f'{rate:5.1f} Hz',(446,51),0,1.,COLORS[1],2,cv2.LINE_AA)
    xs=np.rint(631+(t-t[-1])*81).astype(np.int32)
    for k in range(3):
        mid=181+(k//3)*336+(k%3)*89
        col=COLORS[k%3]
        v=a[:,1+k]
        text=f'{v[-1]:+.3f}'
        size=min(.98,143/cv2.getTextSize(text,0,1.,2)[0][0])
        cv2.putText(img,text,(65,mid+10),0,size,FG,2,cv2.LINE_AA)
        # Shared scale within each group; peaks auto-expand the three axes together.
        group=a[:,1+k//3*3:4+k//3*3]
        amp=max(.04 if k<3 else .2,np.max(np.abs(group-group.mean(0))))
        ys=np.rint(mid-30*(v-v.mean())/amp).astype(np.int32)
        cv2.polylines(img,[np.column_stack([xs,ys])],False,col,1,cv2.LINE_AA)
        cv2.circle(img,(631,int(ys[-1])),4,col,-1,cv2.LINE_AA)
    recent=a[t>t[-1]-.5,4:7].mean(0)
    active=corrected and abs(corrected[-1][0]-t[-1])<.2
    if active:
        c=np.array(corrected)
        corr=c[c[:,0]>t[-1]-.5,1:].mean(0)
    for i in range(3):
        y=527+i*89
        cv2.putText(img,f'{recent[i]:+.4f}',(166,y),0,1.21,FG,2,cv2.LINE_AA)
        cv2.putText(img,f'{corr[i]:+.4f}' if active else '  ---',(400,y),0,1.21,COLORS[1],2,cv2.LINE_AA)
    if not active and not state.startswith('initializing '):
        state=''
    img[750:,270:]=status_strip(state)
    return img

def main():
    rclpy.init()
    node=rclpy.create_node('jt16_imu_panel')
    pub=node.create_publisher(Image,'/jt16/imu_panel',2)
    history=deque(maxlen=1400)
    corrected=deque(maxlen=180)
    state=''
    state_time=0.
    def status_reading(msg):
        nonlocal state,state_time
        state=msg.data
        state_time=time.monotonic()
        if state.startswith('initializing '):
            corrected.clear()
    node.create_subscription(String,'/jt16/gyro_bias_state',status_reading,2)
    def corrected_reading(msg):
        t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        w=msg.angular_velocity
        if corrected and t<=corrected[-1][0]:corrected.clear()
        corrected.append((t, math.degrees(w.x), math.degrees(w.y), math.degrees(w.z)))
    node.create_subscription(Imu,'/jt16/imu_corrected',corrected_reading,100)
    base=layout()
    last=0.
    def receive(msg):
        nonlocal last
        last=time.monotonic()
        t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        a,w=msg.linear_acceleration,msg.angular_velocity
        if history and t<=history[-1][0]:history.clear()
        history.append((t,a.x,a.y,a.z,math.degrees(w.x),math.degrees(w.y),math.degrees(w.z)))
        while history and history[0][0]<t-5:history.popleft()
    def refresh():
        if not pub.get_subscription_count():return
        now=time.monotonic()
        img=draw(base,history,now-last>0.6,corrected,state if now-state_time<2 else '')
        msg=Image()
        msg.header.frame_id='jt16_imu'
        msg.header.stamp=node.get_clock().now().to_msg()
        msg.height,msg.width,msg.encoding,msg.step=H,W,'rgb8',3*W
        from array import array
        msg.data=array("B",img.tobytes())
        pub.publish(msg)
    node.create_subscription(Imu,'/jt16/imu',receive,100)
    node.create_timer(.1,refresh)
    try:rclpy.spin(node)
    except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
if __name__=='__main__':
    main()
