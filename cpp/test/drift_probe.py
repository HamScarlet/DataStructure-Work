"""量轮式里程计 /odom 相对真值 /ground_truth/odom 的误差。

用户拿不到 /ground_truth/odom（Car 不暴露），所以这只是验证工具。

用法：
    python drift_probe.py [ip] [sample|turn|straight] [秒数]

    sample    只采样当前偏差（默认 5 秒）
    turn      原地以 0.5 rad/s 转 90°，量偏航误差
    straight  以 0.15 m/s 直行 0.5 m，量位移误差
"""

import math
import sys
import time

import roslibpy

HOST = sys.argv[1] if len(sys.argv) > 1 else "192.168.143.129"
MODE = sys.argv[2] if len(sys.argv) > 2 else "sample"
SECONDS = float(sys.argv[3]) if len(sys.argv) > 3 else 5.0


def pose_of(msg):
    p = msg["pose"]["pose"]["position"]
    q = msg["pose"]["pose"]["orientation"]
    yaw = math.atan2(2.0 * (q["w"] * q["z"] + q["x"] * q["y"]), 1.0 - 2.0 * (q["y"] ** 2 + q["z"] ** 2))
    return p["x"], p["y"], yaw


def diff(a, b):
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    dyaw = math.degrees(math.atan2(math.sin(a[2] - b[2]), math.cos(a[2] - b[2])))
    return dx, dy, dyaw


ros = roslibpy.Ros(host=HOST, port=9090)
ros.run(timeout=5)
if not ros.is_connected:
    raise SystemExit(f"连不上 {HOST}:9090")

latest = {"odom": None, "truth": None}
odom_topic = roslibpy.Topic(ros, "/odom", "nav_msgs/msg/Odometry")
truth_topic = roslibpy.Topic(ros, "/ground_truth/odom", "nav_msgs/msg/Odometry")
odom_topic.subscribe(lambda m: latest.__setitem__("odom", pose_of(m)))
truth_topic.subscribe(lambda m: latest.__setitem__("truth", pose_of(m)))
time.sleep(1.0)

if latest["odom"] is None or latest["truth"] is None:
    print("数据不够：odom=%s truth=%s" % (latest["odom"] is not None, latest["truth"] is not None))
    ros.terminate()
    raise SystemExit(1)


def snapshot():
    time.sleep(0.15)
    return latest["odom"], latest["truth"]


def drive(vx, wz, seconds):
    """按 10 Hz 发速度（绕过 0.5 秒看门狗）"""
    topic = roslibpy.Topic(ros, "/cmd_vel", "geometry_msgs/msg/Twist")
    topic.advertise()
    time.sleep(0.2)
    end = time.time() + seconds
    while time.time() < end:
        topic.publish({"linear": {"x": vx, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": wz}})
        time.sleep(0.1)
    for _ in range(3):
        topic.publish({"linear": {"x": 0.0, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": 0.0}})
        time.sleep(0.05)
    topic.unadvertise()


if MODE == "sample":
    end = time.time() + SECONDS
    while time.time() < end:
        time.sleep(0.5)
    o, t = latest["odom"], latest["truth"]
    dx, dy, dyaw = diff(o, t)
    print(f"/odom        x={o[0]:.4f} y={o[1]:.4f} yaw={math.degrees(o[2]):.2f}°")
    print(f"/ground_truth x={t[0]:.4f} y={t[1]:.4f} yaw={math.degrees(t[2]):.2f}°")
    print(f"累计偏差     dx={dx:+.4f} m  dy={dy:+.4f} m  d={math.hypot(dx, dy):.4f} m  dyaw={dyaw:+.2f}°")
else:
    o0, t0 = snapshot()
    if MODE == "turn":
        print("原地转 90°（0.5 rad/s × 3.14 s）...")
        drive(0.0, 0.5, 3.14)
    else:
        print("直行 0.5 m（0.15 m/s × 3.33 s）...")
        drive(0.15, 0.0, 3.33)
    time.sleep(1.0)
    o1, t1 = snapshot()

    d_odom = (o1[0] - o0[0], o1[1] - o0[1], o1[2] - o0[2])
    d_truth = (t1[0] - t0[0], t1[1] - t0[1], t1[2] - t0[2])
    print(f"odom  增量: dx={d_odom[0]:+.4f} dy={d_odom[1]:+.4f} d={math.hypot(d_odom[0], d_odom[1]):.4f} m"
          f"  dyaw={math.degrees(d_odom[2]):+.2f}°")
    print(f"truth 增量: dx={d_truth[0]:+.4f} dy={d_truth[1]:+.4f} d={math.hypot(d_truth[0], d_truth[1]):.4f} m"
          f"  dyaw={math.degrees(d_truth[2]):+.2f}°")
    err_yaw = math.degrees(math.atan2(math.sin(d_odom[2] - d_truth[2]), math.cos(d_odom[2] - d_truth[2])))
    err_pos = math.hypot(d_odom[0] - d_truth[0], d_odom[1] - d_truth[1])
    print(f"误差        偏航 {err_yaw:+.2f}°  位置 {err_pos:.4f} m")

ros.terminate()
