#!/usr/bin/env python3
"""
OFFBOARD + 高度PID闭环控制 v3 (数据记录版)
用法:
  python3 offboard_height_pid.py               # 默认 KP=1.2 KI=0.05 KD=0.30
  python3 offboard_height_pid.py 1.5 0.02 0.40  # 自定义 KP KI KD
数据: 每2秒追加一行到 ~/offboard_pid/pid_log.csv (run_id,target,kp,ki,kd,t,z,err,setpoint_z)
"""
import rospy
import time
import sys
import os
import csv
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode, CommandBoolRequest, SetModeRequest, ParamSet, ParamSetRequest

# ===== 默认参数 (可用命令行覆盖) =====
TARGET_HEIGHT = 5.0
KP = 1.2
KI = 0.05
KD = 0.30
MAX_CORRECTION = 3.0
RATE = 20.0
HOLD_SECONDS = 40.0
PRE_SP_Z = 1.0

if len(sys.argv) >= 4:
    try:
        KP = float(sys.argv[1])
        KI = float(sys.argv[2])
        KD = float(sys.argv[3])
    except ValueError:
        print("[W] 参数解析失败, 使用默认值")

RUN_ID = "KP%.2f_KI%.3f_KD%.2f" % (KP, KI, KD)
LOG_FILE = os.path.expanduser("~/offboard_pid/pid_log.csv")

rospy.init_node('offboard_height_pid_v3')
state = State()

def state_cb(msg):
    global state
    state = msg

def get_pos():
    try:
        return rospy.wait_for_message('/mavros/local_position/pose', PoseStamped, timeout=2)
    except Exception:
        return None

rospy.Subscriber('/mavros/state', State, state_cb)
arm_srv = rospy.ServiceProxy('/mavros/cmd/arming', CommandBool)
mode_srv = rospy.ServiceProxy('/mavros/set_mode', SetMode)
param_set = rospy.ServiceProxy('/mavros/param/set', ParamSet)
pos_pub = rospy.Publisher('/mavros/setpoint_position/local', PoseStamped, queue_size=10)
rate = rospy.Rate(RATE)

def set_mode_retry(custom_mode, tries=10):
    cmd = SetModeRequest()
    cmd.custom_mode = custom_mode
    for _ in range(tries):
        try:
            mode_srv(cmd)
        except Exception:
            pass
        rate.sleep()
        if state.mode == custom_mode:
            return True
    return state.mode == custom_mode

# [1] 等待连接
for _ in range(100):
    if state.connected:
        break
    rate.sleep()
print("[1] connected=%s mode=%s armed=%s" % (state.connected, state.mode, state.armed))
if not state.connected:
    print("[F] MAVROS 未连接")
    exit(1)

# [2] COM_RCL_EXCEPT=4
try:
    req = ParamSetRequest()
    req.param_id = "COM_RCL_EXCEPT"
    req.value.integer = 4
    req.value.real = 0.0
    resp = param_set(req)
    print("[2] COM_RCL_EXCEPT=4 设置: %s" % resp.success)
except Exception as e:
    print("[2] 参数设置异常: %s" % e)

# [3] 预发设定点
sp = PoseStamped()
sp.pose.position.x = 0.0
sp.pose.position.y = 0.0
sp.pose.position.z = PRE_SP_Z
print("[3] 预发设定点 z=+%.1f (5秒)..." % PRE_SP_Z)
for _ in range(100):
    sp.header.stamp = rospy.Time.now()
    pos_pub.publish(sp)
    rate.sleep()

# [4] 切 OFFBOARD (重试模式)
print("[4] 切换 OFFBOARD (重试模式, 最长10秒)...")
mode_ok = False
for attempt in range(10):
    for sub in range(10):
        sp.header.stamp = rospy.Time.now()
        pos_pub.publish(sp)
        if sub % 2 == 0:
            try:
                mode_srv(SetModeRequest(custom_mode='OFFBOARD'))
            except Exception:
                pass
        rate.sleep()
        if state.mode == 'OFFBOARD':
            mode_ok = True
            break
    if mode_ok:
        print("[4] OFFBOARD 切换成功 (尝试%d)" % (attempt + 1))
        break
    print("    mode=%s armed=%s (第%d次尝试)" % (state.mode, state.armed, attempt + 1))

if not mode_ok:
    print("[F] OFFBOARD 切换失败: mode=%s" % state.mode)
    exit(1)

# [5] 解锁
print("[5] 解锁...")
arm_cmd = CommandBoolRequest()
arm_cmd.value = True
for i in range(50):
    sp.header.stamp = rospy.Time.now()
    pos_pub.publish(sp)
    if state.mode != 'OFFBOARD':
        set_mode_retry('OFFBOARD', tries=3)
    try:
        arm_srv(arm_cmd)
    except Exception:
        pass
    if state.armed:
        print("[5] 解锁成功 (i=%d) mode=%s" % (i, state.mode))
        break
    rate.sleep()
if not state.armed:
    print("[F] 解锁失败! mode=%s" % state.mode)
    exit(1)

# [6] 高度 PID
print("[6] 高度 PID: 目标 %.1fm KP=%.2f KI=%.3f KD=%.2f (%.0fs) [%s]" %
      (TARGET_HEIGHT, KP, KI, KD, HOLD_SECONDS, RUN_ID))
prev_err = 0.0
integral = 0.0
start_t = time.time()
last_report = 0.0
samples = []
while time.time() - start_t < HOLD_SECONDS:
    pose = get_pos()
    if pose is not None:
        z = pose.pose.position.z
        err = TARGET_HEIGHT - z
        integral += err / RATE
        integral = max(-3.0, min(3.0, integral))
        deriv = (err - prev_err) * RATE
        corr = KP * err + KI * integral + KD * deriv
        corr = max(-MAX_CORRECTION, min(MAX_CORRECTION, corr))
        prev_err = err
        sp.pose.position.z = z + corr
        spz = sp.pose.position.z
    else:
        sp.pose.position.z = TARGET_HEIGHT
        z, err, spz = float('nan'), float('nan'), TARGET_HEIGHT
    sp.header.stamp = rospy.Time.now()
    pos_pub.publish(sp)
    now = time.time() - start_t
    if now - last_report >= 2.0:
        last_report = now
        print("    t=%4.1fs 高度=%6.2fm 误差=%+6.2fm 设定z=%5.2fm mode=%s" %
              (now, z, err, spz, state.mode))
        samples.append((now, z, err, spz))
    rate.sleep()
    if state.mode != 'OFFBOARD':
        print("[W] 模式丢失: %s, 尝试重切..." % state.mode)
        if not set_mode_retry('OFFBOARD', tries=5):
            print("[W] 重切失败, 中断")
            break

# 写 CSV (追加)
try:
    with open(LOG_FILE, 'a', newline='') as f:
        w = csv.writer(f)
        if os.path.getsize(LOG_FILE) == 0:
            w.writerow(['run_id', 'target', 'kp', 'ki', 'kd', 't', 'z', 'err', 'setpoint_z'])
        for s in samples:
            w.writerow([RUN_ID, TARGET_HEIGHT, KP, KI, KD, "%.2f" % s[0], "%.3f" % s[1],
                        "%.3f" % s[2], "%.3f" % s[3]])
    print("[L] 数据已追加: %s (%d行)" % (LOG_FILE, len(samples)))
except Exception as e:
    print("[L] 写CSV失败: %s" % e)

pose = get_pos()
if pose:
    print("[7] 最终高度=%.2fm 目标=%.1fm 误差=%.2fm mode=%s armed=%s" %
          (pose.pose.position.z, TARGET_HEIGHT, TARGET_HEIGHT - pose.pose.position.z, state.mode, state.armed))
else:
    print("[7] 无法获取高度")
print("DONE")
