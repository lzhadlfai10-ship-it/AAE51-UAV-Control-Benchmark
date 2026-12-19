#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
统一控制器飞行脚本: PID / 一阶滑模 SMC / 扰动观测器 DOB / DOB+super-twisting
用法:
  python3 controller_flight.py --ctrl pid   --task height
  python3 controller_flight.py --ctrl smc   --task height|square|circle|eight
  python3 controller_flight.py --ctrl dob   --task height|square|circle|eight
  python3 controller_flight.py --ctrl stsmc --task height|square|circle|eight
数据:
  height 模式 -> ~/offboard_pid/height_log_<ctrl>.csv
  轨迹模式   -> ~/offboard_pid/traj_log_<ctrl>_<type>.csv
说明:
  各控制器共用同一套连接、切模式、解锁、记录流程,
  只替换"高度外环控制律"这一处, 保证各组数据可比。
"""
import rospy
import time
import sys
import os
import csv
import math
import argparse
import numpy as np
try:
    from scipy.optimize import minimize as _minimize
except Exception:
    _minimize = None
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import State
from mavros_msgs.srv import CommandBool, SetMode, CommandBoolRequest, SetModeRequest, ParamSet, ParamSetRequest

# ===== 通用参数 =====
TARGET_HEIGHT = 5.0       # 目标高度(米)
RATE = 20.0               # 设定点发布频率(次/秒)
DT = 1.0 / RATE           # 采样周期(秒)
HOLD_SECONDS = 40.0       # 悬停模式保持时长(秒)
PRE_SP_Z = 1.0            # 预发设定点高度(米)
MAX_CORRECTION = 3.0      # 外环输出限幅(米)
LOOPS = 2                 # 轨迹圈数
TAKEOFF_MAX_WAIT = 15.0   # 垂直起飞等待上限(秒)

# ===== 三组控制器参数(初值, 可按实测微调) =====
CTRL_PARAMS = {
    # 组2 实测最优, 作为 PID 与 DOB 的标称控制器
    'pid': dict(KP=2.0, KI=0.05, KD=0.30),
    # 一阶滑模: 滑模面 s = de + LAMBDA*e; 等效控制 LAMBDA*e + 切换项 KSW*F(s/PHI)
    # LAMBDA 决定滑模面收敛速度, KSW 决定抗扰强度, PHI 为边界层宽度
    # SWITCH: sign=硬切换(抖振最强) / sat=边界层(折中) / tanh=平滑连续(抖振最小, 误差略升)
    'smc': dict(LAMBDA=1.0, KSW=0.5, PHI=0.1, SWITCH='sat'),
    # 扰动观测器: 标称用 PID, KI_INNER 为内环等效增益, Q_FREQ 为扰动估计低通带宽,
    # D_MAX 为扰动估计限幅(防发散), 起飞阶段不启用补偿(见 Controller.enabled)
    'dob': dict(KP=2.0, KI=0.05, KD=0.30, KI_INNER=3.0, Q_FREQ=1.5, D_MAX=1.0),
    # 自研控制器: DOB + super-twisting(二阶滑模)
    # 滑模面 s = de + LAMBDA*e; 控制律 u = LAMBDA*e + K1*sqrt(|s|)*sign(s) + ∫K2*sign(s)dt
    # K1 决定趋近速度, K2 决定抗扰强度(经验上取 K2 > 扰动上界), W_MAX 为积分项限幅
    # 与一阶 SMC 的关键差别: sign 被"积分"吸收, 输出连续, 抖振显著减小
    'stsmc': dict(LAMBDA=1.0, K1=0.6, K2=2.0, W_MAX=1.0,
                  KI_INNER=3.0, Q_FREQ=1.5, D_MAX=1.0,
                  PHI_ST=0.05, SMOOTH=True, LEAK=0.0, LPF=0.0,
                  COMP_MAX=0.0),
    # 模型预测控制: 一阶模型 z_{k+1} = a*z_k + b*u_k (u 为期望高度)
    # TAU 为内环等效时间常数, N 为预测域, QZ 状态权重, RU 输入权重, PT 终端权重,
    # U_CORR 为设定点相对目标的允许偏移(硬约束, 米)
    'mpc': dict(TAU=0.35, N=10, QZ=1.0, RU=0.3, PT=1.0, U_CORR=1.0, T_BIAS=2.0),
}

TRAJ_PARAMS = {
    'square': {'name': '正方形(边长4m)', 'period': 32.0},
    'circle': {'name': '圆形(半径2.5m)', 'period': 40.0},
    'eight':  {'name': '八字形(振幅2.5m)', 'period': 40.0},
}

# ===== 参数解析 =====
ap = argparse.ArgumentParser()
ap.add_argument('--ctrl', default='pid', choices=['pid', 'smc', 'dob', 'stsmc', 'mpc'])
ap.add_argument('--task', default='height', choices=['height', 'square', 'circle', 'eight'])
ap.add_argument('--switch', default=None, choices=['sign', 'sat', 'tanh'],
                help='SMC 切换函数(仅 --ctrl smc 时生效)')
ap.add_argument('--k1', type=float, default=None, help='stsmc 连续项增益')
ap.add_argument('--k2', type=float, default=None, help='stsmc 积分项增益')
ap.add_argument('--wmax', type=float, default=None, help='stsmc 积分项限幅')
ap.add_argument('--phi', type=float, default=None, help='stsmc sqrt 项平滑宽度(0 表示不平滑)')
ap.add_argument('--leak', type=float, default=None, help='stsmc 积分项泄漏系数(1/s, 0 表示不泄漏)')
ap.add_argument('--lpf', type=float, default=None, help='stsmc 输出低通截止频率(Hz, 0 表示不滤波)')
ap.add_argument('--q', type=float, default=None, help='stsmc 扰动估计带宽(Hz)')
ap.add_argument('--compmax', type=float, default=None, help='stsmc 扰动补偿限幅(米, 0 表示不限)')
ap.add_argument('--tau', type=float, default=None, help='mpc 内环等效时间常数(秒)')
ap.add_argument('--horizon', type=int, default=None, help='mpc 预测域步数')
ap.add_argument('--qa', type=float, default=None, help='mpc 状态权重 Q')
ap.add_argument('--ra', type=float, default=None, help='mpc 输入权重 R')
# FYP 批量补测新增: 独立输出目录 / 重复编号 / 可覆盖悬停时长(冒烟测试用)
ap.add_argument('--outdir', default='~/offboard_pid/fyp_data', help='本次运行 CSV 输出目录')
ap.add_argument('--rep', default='1', help='重复实验编号(仅用于文件名)')
ap.add_argument('--hold', type=float, default=None, help='覆盖悬停保持秒数(默认40)')
args = ap.parse_args()
CTRL = args.ctrl
TASK = args.task
P = CTRL_PARAMS[CTRL]
if args.switch is not None and CTRL == 'smc':
    P = dict(P)
    P['SWITCH'] = args.switch
# stsmc 允许命令行覆盖增益, 便于同任务下做参数对比
if CTRL == 'stsmc':
    over = {}
    if args.k1 is not None:
        over['K1'] = args.k1
    if args.k2 is not None:
        over['K2'] = args.k2
    if args.wmax is not None:
        over['W_MAX'] = args.wmax
    if args.phi is not None:
        over['PHI_ST'] = args.phi
        over['SMOOTH'] = args.phi > 0
    if args.leak is not None:
        over['LEAK'] = args.leak
    if args.lpf is not None:
        over['LPF'] = args.lpf
    if args.q is not None:
        over['Q_FREQ'] = args.q
    if args.compmax is not None:
        over['COMP_MAX'] = args.compmax
    if CTRL == 'mpc':
        if args.tau is not None:
            over['TAU'] = args.tau
        if args.horizon is not None:
            over['N'] = args.horizon
        if args.qa is not None:
            over['QZ'] = args.qa
        if args.ra is not None:
            over['RU'] = args.ra
    if over:
        P = dict(P)
        P.update(over)
# SMC 数据文件名带切换函数名, 便于 sign/sat/tanh 对比
if CTRL == 'smc':
    TAG = 'smc_%s' % P['SWITCH']
elif CTRL == 'stsmc':
    # 文件名带参数标签, 避免不同参数组互相覆盖
    TAG = 'stsmc_%sk1_%s_k2_%s_w_%s_phi_%s_lk_%s_lpf_%s_q_%s_cm_%s' % (
        'sm_' if P.get('SMOOTH') else '',
        str(P['K1']).replace('.', 'p'),
        str(P['K2']).replace('.', 'p'),
        str(P['W_MAX']).replace('.', 'p'),
        str(P.get('PHI_ST', 0.0)).replace('.', 'p'),
        str(P.get('LEAK', 0.0)).replace('.', 'p'),
        str(P.get('LPF', 0.0)).replace('.', 'p'),
        str(P.get('Q_FREQ', 0.0)).replace('.', 'p'),
        str(P.get('COMP_MAX', 0.0)).replace('.', 'p'))
elif CTRL == 'mpc':
    TAG = 'mpc_tau_%s_n_%s_q_%s_r_%s' % (
        str(P['TAU']).replace('.', 'p'), P['N'],
        str(P['QZ']).replace('.', 'p'), str(P['RU']).replace('.', 'p'))
else:
    TAG = CTRL
if args.hold is not None:
    HOLD_SECONDS = args.hold
if TASK in TRAJ_PARAMS:
    PERIOD = TRAJ_PARAMS[TASK]['period']
    TOTAL_T = PERIOD * LOOPS
else:
    # height 为定点悬停任务, 没有轨迹周期, 时长由 HOLD_SECONDS 控制
    PERIOD = None
    TOTAL_T = HOLD_SECONDS

# ===== FYP 批量补测: 每次运行一个独立 CSV, 不再追加混段 =====
OUTDIR = os.path.expanduser(args.outdir)
os.makedirs(OUTDIR, exist_ok=True)
STAMP = time.strftime('%Y%m%d_%H%M%S')
SW_NAME = P.get('SWITCH', '') if CTRL == 'smc' else ''
RUN_ID = '%s_%s_%s_r%s_%s' % (TASK, TAG, STAMP, args.rep, os.getpid())
LOG_FILE = os.path.join(OUTDIR, RUN_ID + '.csv')
FIELDS = ['run_id', 'ctrl', 'switch', 'params', 'target', 'phase', 't',
          'x', 'y', 'z', 'x_sp', 'y_sp', 'z_sp', 'err_xy', 'err_z',
          'corr', 'calc_ms', 'd_hat', 'w_int', 'mpc_calls']

rospy.init_node('fyp_flight_%s_%s_%s' % (CTRL, TASK, os.getpid()))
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

def clamp(x, lo, hi):
    return max(lo, min(hi, x))

def sat(x):
    return clamp(x, -1.0, 1.0)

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

# ===== 控制器(外环控制律, 输出高度修正量 corr, sp.z = z + corr) =====
class Controller:
    def __init__(self, name):
        self.name = name
        self.prev_err = 0.0
        self.integral = 0.0
        self.enabled = False        # 起飞阶段 False, 高度就绪后置 True
        if name in ('dob', 'stsmc'):
            self.d_hat = 0.0
            self.prev_z = None
            self.last_corr = 0.0
            self.z_dot_f = 0.0
        if name == 'stsmc':
            self.w = 0.0            # super-twisting 积分项状态
            self.u_f = 0.0          # 输出低通状态
        if name == 'mpc':
            self.mpc_G = None       # 预测矩阵(首次调用时构建)
            self.mpc_f = None
            self.mpc_H = None
            self.mpc_GQ = None
            self.mpc_gN = None
            self.mpc_U = None
            self.mpc_time = 0.0     # 累计求解耗时
            self.mpc_calls = 0
            self.bias = 0.0         # 稳态偏置估计(补偿模型增益误差)
            self.prev_u = TARGET_HEIGHT

    def corr(self, err, z):
        if self.name == 'pid':
            # PID: corr = KP*e + KI*∫e + KD*ė
            self.integral += err / RATE
            self.integral = clamp(self.integral, -3.0, 3.0)
            deriv = (err - self.prev_err) * RATE
            out = P['KP'] * err + P['KI'] * self.integral + P['KD'] * deriv
            self.prev_err = err
            return clamp(out, -MAX_CORRECTION, MAX_CORRECTION)

        if self.name == 'smc':
            # 一阶滑模: 滑模面 s = ė + LAMBDA*e
            # 控制律 corr = LAMBDA*e + KSW*F(s/PHI)
            #   LAMBDA*e : 等效控制项(把误差拉回滑模面)
            #   KSW*F(.) : 切换项, 提供抗扰鲁棒性; F 的选择决定抖振大小
            deriv = (err - self.prev_err) * RATE      # 误差微分 ė
            s = deriv + P['LAMBDA'] * err             # 滑模面 s
            u_switch = s / P['PHI']                   # 归一化到边界层宽度 PHI
            if P['SWITCH'] == 'sign':
                f = 1.0 if u_switch > 0 else (-1.0 if u_switch < 0 else 0.0)
            elif P['SWITCH'] == 'sat':
                f = clamp(u_switch, -1.0, 1.0)        # 边界层: |s|<PHI 内线性, 硬切在层外
            else:  # tanh
                f = math.tanh(u_switch)               # 连续平滑近似 sign
            out = P['LAMBDA'] * err + P['KSW'] * f
            self.prev_err = err
            return clamp(out, -MAX_CORRECTION, MAX_CORRECTION)

        if self.name == 'stsmc':
            # 自研: DOB 估计扰动 + super-twisting 抑制抖振
            # 1) 滑模面 s = ė + LAMBDA*e (与一阶 SMC 相同, 保证同一判据)
            deriv = (err - self.prev_err) * RATE
            s = deriv + P['LAMBDA'] * err
            # 2) 扰动观测器(任务阶段启用): 与 DOB 组完全同一套估计公式
            if self.enabled:
                z_dot_raw = (z - self.prev_z) * RATE
                self.z_dot_f = 0.5 * z_dot_raw + 0.5 * self.z_dot_f
                d_raw = self.z_dot_f - P['KI_INNER'] * self.last_corr
                self.d_hat += (P['Q_FREQ'] / RATE) * (d_raw - self.d_hat)
                self.d_hat = clamp(self.d_hat, -P['D_MAX'], P['D_MAX'])
                self.prev_z = z
            # 3) super-twisting: 连续项 K1*sqrt(|s|)*sign(s) + 积分项 ∫K2*sign(s)dt
            #    sign 不直接出现在输出上, 而是被积分吸收, 输出连续 -> 抖振大幅下降
            sgn = 1.0 if s >= 0 else -1.0
            # sqrt 项的符号: 默认用 tanh 平滑, 消除 s 过零时的符号跳变(抖振主源)
            # 积分项仍用 sign, 但经积分后输出是斜坡, 本身连续
            if P.get('SMOOTH'):
                sgn_c = math.tanh(s / P['PHI_ST'])
            else:
                sgn_c = sgn
            u_cont = P['K1'] * math.sqrt(abs(s) + 1e-6) * sgn_c
            self.w += P['K2'] * sgn / RATE
            self.w = clamp(self.w, -P['W_MAX'], P['W_MAX'])
            # 积分项泄漏: 抑制 w 在 s 反复过零时来回扫形成的台阶
            if P.get('LEAK', 0.0) > 0.0:
                self.w *= (1.0 - P['LEAK'] / RATE)
            out = P['LAMBDA'] * err + u_cont + self.w
            # 4) 扰动前馈补偿(可选限幅, 防止 d_hat 噪声直接窜进设定点)
            if self.enabled:
                comp = self.d_hat / P['KI_INNER']
                if P.get('COMP_MAX', 0.0) > 0.0:
                    comp = clamp(comp, -P['COMP_MAX'], P['COMP_MAX'])
                out -= comp
            # 5) 输出一阶低通(可选): 进一步压最大跳变, 代价是相位滞后
            if P.get('LPF', 0.0) > 0.0:
                af = math.exp(-2.0 * math.pi * P['LPF'] / RATE)
                self.u_f = af * self.u_f + (1.0 - af) * out
                out = self.u_f
            self.prev_err = err
            self.last_corr = out
            return clamp(out, -MAX_CORRECTION, MAX_CORRECTION)

        if self.name == 'dob':
            # 扰动观测器: 标称 PID + 扰动补偿
            # 标称部分(所有阶段都计算)
            self.integral += err / RATE
            self.integral = clamp(self.integral, -3.0, 3.0)
            deriv = (err - self.prev_err) * RATE
            nom = P['KP'] * err + P['KI'] * self.integral + P['KD'] * deriv
            self.prev_err = err
            # 起飞阶段: 只做标称控制, 不做扰动估计(模型失配大, 估计不可靠)
            if not self.enabled:
                self.last_corr = nom
                return clamp(nom, -MAX_CORRECTION, MAX_CORRECTION)
            # 任务阶段: 平滑速度差分 -> 估计扰动 -> 限幅 -> 补偿
            z_dot_raw = (z - self.prev_z) * RATE
            self.z_dot_f = 0.5 * z_dot_raw + 0.5 * self.z_dot_f   # 一阶低通
            d_raw = self.z_dot_f - P['KI_INNER'] * self.last_corr
            self.d_hat += (P['Q_FREQ'] / RATE) * (d_raw - self.d_hat)
            self.d_hat = clamp(self.d_hat, -P['D_MAX'], P['D_MAX'])   # 限幅防发散
            self.prev_z = z
            out = nom - self.d_hat / P['KI_INNER']   # 抵消估计出的扰动
            self.last_corr = out
            return clamp(out, -MAX_CORRECTION, MAX_CORRECTION)

        if self.name == 'mpc':
            # 预测模型: z_{k+1} = a*z_k + b*u_k, u 为期望高度(内环按一阶惯性处理)
            a = 1.0 - DT / P['TAU']
            b = DT / P['TAU']
            N = int(P['N'])
            ref = TARGET_HEIGHT
            if self.mpc_G is None:
                # 构造预测矩阵: z_pred = f*z0 + G*U
                fv = np.array([a ** (i + 1) for i in range(N)])
                G = np.zeros((N, N))
                for i in range(N):
                    for j in range(i + 1):
                        G[i, j] = (a ** (i - j)) * b
                Qm = np.eye(N) * P['QZ']
                Rm = np.eye(N) * P['RU']
                gN = G[N - 1].copy()
                self.mpc_f = fv
                self.mpc_GQ = G.T @ Qm
                self.mpc_gN = gN
                self.mpc_H = G.T @ Qm @ G + Rm + P['PT'] * np.outer(gN, gN)
                self.mpc_U = np.full(N, ref)
            z0 = z
            # 线性项: 由当前状态与参考决定
            # 注意 R 惩罚的是 (u-ref)^2 而非 u^2, 否则 u=ref 本身也被罚, 优化会把设定点压低
            lin = self.mpc_GQ @ (self.mpc_f * z0 - ref) \
                + P['PT'] * (self.mpc_f[-1] * z0 - ref) * self.mpc_gN \
                - P['RU'] * ref
            lo = ref - P['U_CORR']
            hi = ref + P['U_CORR']
            t_s = time.time()
            if _minimize is not None:
                def _cost(u):
                    return (float(0.5 * u @ self.mpc_H @ u + lin @ u),
                            self.mpc_H @ u + lin)
                res = _minimize(_cost, self.mpc_U, jac=True, method='L-BFGS-B',
                                bounds=[(lo, hi)] * N,
                                options={'maxiter': 30, 'ftol': 1e-8})
                U = np.clip(res.x, lo, hi)
            else:
                U = self.mpc_U.copy()
                alpha = 1.0 / (np.linalg.eigvalsh(self.mpc_H).max() + 1e-9)
                for _ in range(200):
                    U = np.clip(U - alpha * (self.mpc_H @ U + lin), lo, hi)
            self.mpc_time += time.time() - t_s
            self.mpc_calls += 1
            self.mpc_U = U
            # 无偏移补偿: 用慢速偏置估计模型增益误差(内环 P 控制本身有静差)
            if self.enabled:
                self.bias += (DT / P['T_BIAS']) * ((z - self.prev_u) - self.bias)
                self.bias = clamp(self.bias, -1.5, 1.5)
            u_out = U[0] - self.bias
            u_out = clamp(u_out, ref - 1.5 * P['U_CORR'], ref + 1.5 * P['U_CORR'])
            self.prev_u = u_out
            # 滚动优化: 只执行第一步, 下一周期用新状态重新求解
            self.last_corr = u_out - z
            return clamp(u_out - z, -MAX_CORRECTION, MAX_CORRECTION)

def traj_point(traj_type, t):
    """返回 (x, y) 轨迹点 (ENU, 米)"""
    if traj_type == 'square':
        tt = t % 32.0
        side = int(tt // 8.0)
        frac = (tt % 8.0) / 8.0
        corners = [(-2.0, -2.0), (2.0, -2.0), (2.0, 2.0), (-2.0, 2.0)]
        x0, y0 = corners[side]
        x1, y1 = corners[(side + 1) % 4]
        return (x0 + (x1 - x0) * frac, y0 + (y1 - y0) * frac)
    if traj_type == 'circle':
        th = 2.0 * math.pi * t / 40.0
        return (2.5 * math.cos(th), 2.5 * math.sin(th))
    if traj_type == 'eight':
        th = 2.0 * math.pi * t / 40.0
        return (2.5 * math.sin(th), 2.5 * math.sin(2.0 * th))
    return (0.0, 0.0)

# [1] 等待连接
for _ in range(100):
    if state.connected:
        break
    rate.sleep()
print('[1] connected=%s mode=%s armed=%s' % (state.connected, state.mode, state.armed))
if not state.connected:
    print('[F] MAVROS 未连接')
    sys.exit(1)

# [2] COM_RCL_EXCEPT=4 (无遥控器豁免)
try:
    req = ParamSetRequest()
    req.param_id = 'COM_RCL_EXCEPT'
    req.value.integer = 4
    req.value.real = 0.0
    print('[2] COM_RCL_EXCEPT=4: %s' % param_set(req).success)
except Exception as e:
    print('[2] 参数异常: %s' % e)

# [3] 预发设定点 5 秒
sp = PoseStamped()
sp.pose.position.x = 0.0
sp.pose.position.y = 0.0
sp.pose.position.z = PRE_SP_Z
print('[3] 预发设定点 (5秒)...')
for _ in range(100):
    sp.header.stamp = rospy.Time.now()
    pos_pub.publish(sp)
    rate.sleep()

# [4] 切 OFFBOARD (重试)
print('[4] 切换 OFFBOARD...')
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
        print('[4] OFFBOARD 成功 (尝试%d)' % (attempt + 1))
        break
if not mode_ok:
    print('[F] OFFBOARD 失败: %s' % state.mode)
    sys.exit(1)

# [5] 解锁
print('[5] 解锁...')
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
        print('[5] 解锁成功 (i=%d)' % i)
        break
    rate.sleep()
if not state.armed:
    print('[F] 解锁失败! %s' % state.mode)
    sys.exit(1)

ctrl = Controller(CTRL)
print('[6] 控制器=%s 参数=%s 目标=%.1fm' % (CTRL, P, TARGET_HEIGHT))

rows = []
params_str = '_'.join('%s=%s' % (k, v) for k, v in P.items())

def _num(v):
    try:
        if v is None:
            return ''
        fv = float(v)
        if math.isnan(fv):
            return ''
        return round(fv, 5)
    except Exception:
        return ''

def add_row(phase, t, x, y, z, tx, ty, z_sp, corr, calc_ms, err_xy, err_z):
    rows.append([
        RUN_ID, CTRL, SW_NAME, params_str, TARGET_HEIGHT, phase, _num(t),
        _num(x), _num(y), _num(z), _num(tx), _num(ty), _num(z_sp),
        _num(err_xy), _num(err_z), _num(corr), _num(calc_ms),
        _num(getattr(ctrl, 'd_hat', None)),
        _num(getattr(ctrl, 'w', None)),
        ctrl.mpc_calls if CTRL == 'mpc' else ''
    ])

# ===== 垂直起飞 + 任务主循环 =====
takeoff_ok = False

# 垂直起飞阶段(用同一控制器升到5m, 状态与任务阶段连续)
takeoff_t0 = time.time()
last_to_print = 0.0
while time.time() - takeoff_t0 < TAKEOFF_MAX_WAIT:
    pose = get_pos()
    tx = ty = 0.0
    corr = 0.0; calc_ms = 0.0; err_xy = float('nan'); err_z = float('nan')
    z_sp = TARGET_HEIGHT
    if pose is not None:
        x = pose.pose.position.x; y = pose.pose.position.y; z = pose.pose.position.z
        err = TARGET_HEIGHT - z
        _tc = time.time()
        corr = ctrl.corr(err, z)
        calc_ms = (time.time() - _tc) * 1000.0
        sp.pose.position.z = z + corr
        z_sp = sp.pose.position.z
        err_xy = math.hypot(x, y); err_z = err
    else:
        x = y = z = err = float('nan')
        sp.pose.position.z = TARGET_HEIGHT
    sp.pose.position.x = 0.0
    sp.pose.position.y = 0.0
    sp.header.stamp = rospy.Time.now()
    pos_pub.publish(sp)
    add_row('takeoff', time.time() - takeoff_t0, x, y, z, 0.0, 0.0, z_sp,
            corr, calc_ms, err_xy, err_z)
    _to = time.time() - takeoff_t0
    if _to - last_to_print >= 2.0:
        last_to_print = _to
        print('    [takeoff] t=%4.1f z=%6.2f mode=%s' % (_to, z, state.mode))
    if not math.isnan(z) and z >= TARGET_HEIGHT - 0.1:
        takeoff_ok = True
        break
    rate.sleep()
print('[7] 高度就绪: %s (z=%.2f)' % ('是' if takeoff_ok else '超时', z if not math.isnan(z) else -1.0))
# 启用 DOB 扰动补偿(起飞阶段只用标称控制)
ctrl.enabled = True
ctrl.prev_z = z if not math.isnan(z) else TARGET_HEIGHT

# 任务循环(每个控制周期 20Hz 记录一行)
if TASK == 'height':
    print('[8] 悬停 %.0fs (20Hz 全量记录)...' % HOLD_SECONDS)
    start_t = time.time()
    last_log = 0.0
    while time.time() - start_t < HOLD_SECONDS:
        pose = get_pos()
        tx = ty = 0.0
        corr = 0.0; calc_ms = 0.0; err_xy = float('nan'); err_z = float('nan')
        z_sp = TARGET_HEIGHT
        if pose is not None:
            x = pose.pose.position.x; y = pose.pose.position.y; z = pose.pose.position.z
            err = TARGET_HEIGHT - z
            _tc = time.time()
            corr = ctrl.corr(err, z)
            calc_ms = (time.time() - _tc) * 1000.0
            sp.pose.position.z = z + corr
            z_sp = sp.pose.position.z
            err_xy = math.hypot(x, y); err_z = err
        else:
            x = y = z = err = float('nan')
            sp.pose.position.z = TARGET_HEIGHT
        sp.pose.position.x = 0.0
        sp.pose.position.y = 0.0
        sp.header.stamp = rospy.Time.now()
        pos_pub.publish(sp)
        now = time.time() - start_t
        add_row('hover', now, x, y, z, 0.0, 0.0, z_sp, corr, calc_ms, err_xy, err_z)
        if now - last_log >= 2.0:
            last_log = now
            print('    t=%4.1fs z=%6.2fm err=%+6.2fm mode=%s' % (now, z, err, state.mode))
        rate.sleep()
        if state.mode != 'OFFBOARD':
            print('[W] 模式丢失: %s, 重切...' % state.mode)
            if not set_mode_retry('OFFBOARD', tries=5):
                break
else:
    print('[8] 轨迹 %s 共%.0fs (%d圈, 20Hz 全量记录)...'
          % (TRAJ_PARAMS[TASK]['name'], TOTAL_T, LOOPS))
    last_log = 0.0
    t0 = time.time()
    while time.time() - t0 < TOTAL_T:
        tt = time.time() - t0
        tx, ty = traj_point(TASK, tt)
        pose = get_pos()
        corr = 0.0; calc_ms = 0.0; err_xy = float('nan'); err_z = float('nan')
        z_sp = TARGET_HEIGHT; x = y = z = float('nan')
        if pose is not None:
            x = pose.pose.position.x; y = pose.pose.position.y; z = pose.pose.position.z
            err = TARGET_HEIGHT - z
            _tc = time.time()
            corr = ctrl.corr(err, z)
            calc_ms = (time.time() - _tc) * 1000.0
            sp.pose.position.z = z + corr
            z_sp = sp.pose.position.z
            err_xy = math.sqrt((x - tx) ** 2 + (y - ty) ** 2)
            err_z = err
        else:
            sp.pose.position.z = TARGET_HEIGHT
        sp.pose.position.x = tx
        sp.pose.position.y = ty
        sp.header.stamp = rospy.Time.now()
        pos_pub.publish(sp)
        add_row(TASK, tt, x, y, z, tx, ty, z_sp, corr, calc_ms, err_xy, err_z)
        if tt - last_log >= 5.0:
            last_log = tt
            print('    t=%4.1fs z=%6.2fm err_z=%+6.3f err_xy=%5.2f mode=%s'
                  % (tt, z, err_z, err_xy, state.mode))
        rate.sleep()
        if state.mode != 'OFFBOARD':
            print('[W] 模式丢失: %s, 重切...' % state.mode)
            if not set_mode_retry('OFFBOARD', tries=5):
                break

# 写本次独立 CSV
try:
    with open(LOG_FILE, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(FIELDS)
        w.writerows(rows)
    print('[L] 数据已保存: %s (%d行)' % (LOG_FILE, len(rows)))
    if CTRL == 'mpc' and ctrl.mpc_calls > 0:
        print('[MPC] 求解 %d 次, 平均 %.3f ms/次'
              % (ctrl.mpc_calls, ctrl.mpc_time / ctrl.mpc_calls * 1000.0))
except Exception as e:
    print('[L] 写CSV失败: %s' % e)

# 结束自动降落(AUTO.LAND), 并等待 disarm, 便于批量脚本启动下一次
print('[9] 任务完成, 自动降落 AUTO.LAND...')
set_mode_retry('AUTO.LAND', tries=8)
land_t0 = time.time()
while time.time() - land_t0 < 45.0:
    rate.sleep()
    if not state.armed:
        print('[9] 已 disarm, 落地等待 %.1fs' % (time.time() - land_t0))
        break
print('DONE — run=%s' % RUN_ID)
