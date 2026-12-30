#!/usr/bin/env python3
"""Drive chassis forward 1.0m at 0.22 m/s with real-time 30Hz Mid-360 obstacle stop & resume."""
import os, select, struct, termios, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

PORT = "/dev/chassis"
FL = 413
RPM_PER_MPS = 3455.94

DRIVE_VEL_MPS = 0.10
TARGET_DIST_M = 0.99       # ~1.00m total including ramp stop
MAX_TOTAL_TIME_S = 25.0    # plenty of time at 0.10 m/s for block/resume tests

# Detection box in livox_frame (+X = cable port = chassis front)
X_MIN = 0.45               # outside chassis front edge (0.38~0.39m)
X_STOP_MAX = 1.10          # trigger emergency pause if obstacle within 1.10m
X_CLEAR_MAX = 1.20         # hysteresis for resuming
Y_HALF = 0.32              # chassis half-width + margin
Z_MIN = 0.02               # above floor (floor measured at -0.09m)
Z_MAX = 0.90
STOP_PTS_THRESH = 20
CLEAR_PTS_THRESH = 8
CLEAR_HOLD_S = 0.60

class ObstacleWatcher(Node):
    def __init__(self):
        super().__init__('chassis_obstacle_watcher')
        self.last_lidar_t = 0.0
        self.stop_pts = 0
        self.clear_pts = 0
        self.min_obs_x = 99.0
        self.create_subscription(PointCloud2, '/livox/lidar', self.cb, qos_profile_sensor_data)

    def cb(self, msg):
        s_cnt = 0
        c_cnt = 0
        min_x = 99.0
        for x, y, z in point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True):
            if X_MIN <= x <= X_CLEAR_MAX and abs(y) <= Y_HALF and Z_MIN <= z <= Z_MAX:
                c_cnt += 1
                if x <= X_STOP_MAX:
                    s_cnt += 1
                    if x < min_x:
                        min_x = x
        self.stop_pts = s_cnt
        self.clear_pts = c_cnt
        self.min_obs_x = min_x
        self.last_lidar_t = time.time()

def open_chassis():
    fd = os.open(PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    a = termios.tcgetattr(fd)
    a[0] = a[1] = a[3] = 0
    a[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    a[4] = a[5] = termios.B115200
    termios.tcsetattr(fd, termios.TCSANOW, a)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd

def main():
    rclpy.init()
    node = ObstacleWatcher()
    fd = open_chassis()
    buf = bytearray()

    def read_latest_frame(timeout=0.04):
        t0 = time.time()
        while time.time() - t0 < timeout:
            if select.select([fd], [], [], 0.01)[0]:
                try:
                    buf.extend(os.read(fd, 8192))
                except BlockingIOError:
                    pass
            if len(buf) >= 2 * FL:
                for i in range(len(buf) - FL - 1, -1, -1):
                    if buf[i] == 0xB0 and (i + FL < len(buf) and buf[i + FL] == 0xB0):
                        v = struct.unpack_from('<103f', buf, i + 1)
                        if 0.0 <= v[17] <= 8.0 and v[17] == int(v[17]) and abs(v[23] - 18.0) < 1e-3 and abs(v[24] - 12.0) < 1e-3:
                            del buf[:i + FL]
                            return v
        return None

    def send_cmd(s):
        os.write(fd, s.encode('ascii'))

    try:
        # Wait for both LiDAR stream and chassis telemetry
        t_wait = time.time()
        f = None
        while time.time() - t_wait < 4.0:
            rclpy.spin_once(node, timeout_sec=0.03)
            if f is None:
                f = read_latest_frame(0.05)
            if f is not None and node.last_lidar_t > 0.0:
                break

        if f is None or int(f[17]) < 8:
            print(f"ABORT: chassis not ready (motors_online={int(f[17]) if f else -1}/8)", flush=True)
            return
        if node.last_lidar_t == 0.0:
            print("ABORT: no /livox/lidar stream", flush=True)
            return

        print(f"READY: motors=8/8, front_pts={node.stop_pts}, starting in 3.0s...", flush=True)
        t_cd = time.time()
        while time.time() - t_cd < 3.0:
            rclpy.spin_once(node, timeout_sec=0.03)
            read_latest_frame(0.02)

        send_cmd("#")
        time.sleep(0.02)

        dist_m = 0.0
        t_start = time.time()
        t_prev = t_start
        driving = False
        blocked = False
        clear_since = None
        lost_streak = 0
        block_events = 0
        last_log = -1.0
        stop_reason = "target_reached"

        while True:
            rclpy.spin_once(node, timeout_sec=0.015)
            now = time.time()
            elapsed = now - t_start

            # Check LiDAR freshness
            if now - node.last_lidar_t > 0.35:
                stop_reason = "lidar_timeout"
                break

            # Obstacle state machine with hysteresis
            if node.stop_pts >= STOP_PTS_THRESH:
                clear_since = None
                if not blocked:
                    blocked = True
                    block_events += 1
                    print(
                        f"[t={elapsed:.2f}s] OBSTACLE DETECTED! dist={node.min_obs_x:.2f}m "
                        f"pts={node.stop_pts} -> EMERGENCY BRAKE! (traveled={dist_m:.3f}m)",
                        flush=True,
                    )
                    if driving:
                        send_cmd("#vel=0,0,0#")
                        driving = False
            elif blocked:
                if node.clear_pts < CLEAR_PTS_THRESH:
                    if clear_since is None:
                        clear_since = now
                    elif now - clear_since >= CLEAR_HOLD_S:
                        blocked = False
                        print(f"[t={elapsed:.2f}s] PATH CLEAR -> RESUMING (traveled={dist_m:.3f}m)", flush=True)
                else:
                    clear_since = None

            if not blocked and not driving:
                send_cmd(f"#vel={DRIVE_VEL_MPS:.2f},0,0#")
                driving = True
                print(f"[t={elapsed:.2f}s] DRIVING vel={DRIVE_VEL_MPS:.2f} m/s (traveled={dist_m:.3f}m)", flush=True)

            f = read_latest_frame(0.025)
            if f is not None:
                dt = now - t_prev
                t_prev = now
                mo = int(f[17])
                if mo < 8:
                    lost_streak += 1
                    if lost_streak >= 3:
                        stop_reason = f"motor_lost({mo}/8)"
                        break
                else:
                    lost_streak = 0
                mean_rpm = sum(f[12:16]) / 4.0
                dist_m += (mean_rpm / RPM_PER_MPS) * dt
                if elapsed - last_log >= 0.6:
                    last_log = elapsed
                    state = "BLOCKED" if blocked else "DRIVING"
                    print(
                        f"t={elapsed:.2f}s | {state:7s} | obs_pts={node.stop_pts:3d} "
                        f"min_x={node.min_obs_x if node.stop_pts else 9.99:.2f}m | "
                        f"rpm_avg={mean_rpm:5.0f} | dist={dist_m:.3f}m",
                        flush=True,
                    )

            if dist_m >= TARGET_DIST_M:
                stop_reason = "target_reached"
                break
            if elapsed >= MAX_TOTAL_TIME_S:
                stop_reason = "time_limit"
                break

        print(f"FINISHING ({stop_reason}): t={time.time()-t_start:.2f}s blocks={block_events} dist={dist_m:.3f}m", flush=True)
        send_cmd("#vel=0,0,0#")
        t_b = time.time()
        while time.time() - t_b < 0.4:
            f = read_latest_frame(0.04)
            now = time.time()
            if f is not None:
                dist_m += (sum(f[12:16]) / 4.0 / RPM_PER_MPS) * (now - t_prev)
                t_prev = now
        send_cmd("#stop=1#")
        print(f"FINAL_DIST={dist_m:.3f}m TOTAL_BLOCK_STOPS={block_events}", flush=True)
    finally:
        try:
            send_cmd("#vel=0,0,0#")
            time.sleep(0.05)
            send_cmd("#stop=1#")
        except Exception:
            pass
        os.close(fd)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
