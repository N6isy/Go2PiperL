#!/usr/bin/env python3
import argparse, math, socket, struct, sys, time

CMD_FMT = "<4sIIffffff"
TEL_FMT = "<4sII14f12f12f4h"
FSM_NAMES = {0: "PASSIVE", 1: "FIX_STAND", 2: "RL_ACTIVE", 3: "SIT_DOWN", 4: "ESTOP"}

def pack_cmd(seq, mode_cmd=0, vx=0.0, vy=0.0, wz=0.0, pitch=0.0, height=0.30):
    return struct.pack(CMD_FMT, b"GRLC", seq, mode_cmd, vx, vy, wz, pitch, height, 0.0)

def unpack_tel(data):
    if len(data) != struct.calcsize(TEL_FMT) or data[:4] != b"GRLT":
        return None
    u = struct.unpack(TEL_FMT, data)
    return {
        "seq": u[1], "fsm": u[2], "mono_s": u[3], "max_temp": u[4], "soc": u[5],
        "power_v": u[6], "tilt_deg": u[7], "dt_max_ms": u[8],
        "odom_x": u[9], "odom_y": u[10], "odom_yaw": u[11], "odom_vx": u[12], "odom_vy": u[13],
        "cmd_vx": u[14], "cmd_vy": u[15], "cmd_wz": u[16],
    }

def run_move_distance(board_ip: str, dist_m: float, stop_margin_m: float):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", 19002))
    sock.settimeout(0.05)
    seq, tel, t_wait = 1, None, time.monotonic() + 3.0
    while time.monotonic() < t_wait:
        sock.sendto(pack_cmd(seq), (board_ip, 19001))
        seq += 1
        try:
            tel = unpack_tel(sock.recv(2048))
            if tel: break
        except socket.timeout:
            pass
    if not tel or tel["fsm"] != 2:
        print(f"[ABORT] 未收到遥测或狗不在 RL_ACTIVE 态 (fsm={tel['fsm'] if tel else None})")
        return 1
    x0, y0, yaw0 = tel["odom_x"], tel["odom_y"], tel["odom_yaw"]
    fx, fy = math.cos(yaw0), math.sin(yaw0)
    sign, target = (1.0 if dist_m >= 0.0 else -1.0), abs(dist_m)
    deadline, traveled = time.monotonic() + max(5.0, target / 0.08 + 3.0), 0.0
    while time.monotonic() < deadline:
        rem = target - traveled
        if rem <= stop_margin_m: break
        vx = (0.35 if rem > 0.18 else 0.22) if sign > 0 else (-0.25 if rem > 0.18 else -0.16)
        sock.sendto(pack_cmd(seq, 0, vx, 0.0, 0.0), (board_ip, 19001))
        seq += 1
        try:
            t2 = unpack_tel(sock.recv(2048))
            if t2:
                if t2["fsm"] != 2:
                    print(f"[STOP] 退出 RL_ACTIVE -> {FSM_NAMES.get(t2['fsm'])}")
                    break
                traveled = sign * ((t2["odom_x"] - x0) * fx + (t2["odom_y"] - y0) * fy)
        except socket.timeout:
            pass
        time.sleep(0.02)
    for _ in range(15):
        sock.sendto(pack_cmd(seq), (board_ip, 19001))
        seq += 1
        time.sleep(0.02)
    print(f"[DONE] 闭环结束，估计行进={sign*traveled:+.3f}m（目标 {dist_m:+.3f}m）")
    return 0

def run_ros2_bridge(board_ip: str, publish_tf: bool):
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist, Vector3, TransformStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String
    if publish_tf:
        from tf2_ros import TransformBroadcaster

    rclpy.init()
    node = Node("go2_rl_ros2_bridge")
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", 19002))
    sock.setblocking(False)

    state = {"vx": 0.0, "vy": 0.0, "wz": 0.0, "pitch": 0.0, "height": 0.30,
             "last_cmd_s": 0.0, "mode_req": 0, "seq": 1, "last_log_s": 0.0, "last_tel": None}
    mode_map = {"damp": 1, "stand": 2, "rl": 3, "sit": 4, "estop": 5}

    def on_vel(msg: Twist):
        vx, vy, wz = float(msg.linear.x), float(msg.linear.y), float(msg.angular.z)
        was_zero = (abs(state["vx"]) + abs(state["vy"]) + abs(state["wz"])) < 1e-3
        is_nz = (abs(vx) + abs(vy) + abs(wz)) >= 1e-3
        state["vx"], state["vy"], state["wz"] = vx, vy, wz
        state["last_cmd_s"] = time.monotonic()
        if was_zero and is_nz:
            node.get_logger().info(f"[RX_VEL] vx={vx:+.2f} vy={vy:+.2f} wz={wz:+.2f} -> forwarding UDP")

    def on_posture(msg: Vector3):
        state["pitch"], state["height"] = float(msg.y), float(msg.z) if msg.z > 0.1 else 0.30

    def on_mode(msg: String):
        m = mode_map.get(msg.data.strip().lower(), 0)
        if m: state["mode_req"] = m

    node.create_subscription(Twist, "/go2_rl/cmd_vel", on_vel, 10)
    node.create_subscription(Vector3, "/go2_rl/posture_cmd", on_posture, 10)
    node.create_subscription(String, "/go2_rl/mode_cmd", on_mode, 10)
    odom_pub = node.create_publisher(Odometry, "/go2_rl/odom", 10)
    tf_br = TransformBroadcaster(node) if publish_tf else None

    def tick():
        now = time.monotonic()
        vx, vy, wz = (state["vx"], state["vy"], state["wz"]) if (now - state["last_cmd_s"] < 0.35) else (0.0, 0.0, 0.0)
        m = state["mode_req"]
        state["mode_req"] = 0
        sock.sendto(pack_cmd(state["seq"], m, vx, vy, wz, state["pitch"], state["height"]), (board_ip, 19001))
        state["seq"] += 1
        while True:
            try:
                tel = unpack_tel(sock.recv(2048))
            except BlockingIOError:
                break
            if not tel: continue
            state["last_tel"] = tel
            stamp = node.get_clock().now().to_msg()
            od = Odometry()
            od.header.stamp = stamp
            od.header.frame_id = "odom"
            od.child_frame_id = "base_link"
            od.pose.pose.position.x = tel["odom_x"]
            od.pose.pose.position.y = tel["odom_y"]
            od.pose.pose.orientation.z = math.sin(0.5 * tel["odom_yaw"])
            od.pose.pose.orientation.w = math.cos(0.5 * tel["odom_yaw"])
            od.twist.twist.linear.x = tel["odom_vx"]
            od.twist.twist.linear.y = tel["odom_vy"]
            odom_pub.publish(od)
            if tf_br is not None:
                tf = TransformStamped()
                tf.header = od.header
                tf.child_frame_id = "base_link"
                tf.transform.translation.x = tel["odom_x"]
                tf.transform.translation.y = tel["odom_y"]
                tf.transform.rotation = od.pose.pose.orientation
                tf_br.sendTransform(tf)
        if state["last_tel"] is not None and (now - state["last_log_s"]) >= 1.0:
            state["last_log_s"] = now
            lt = state["last_tel"]
            node.get_logger().info(
                f"fsm={FSM_NAMES.get(lt['fsm'],'?')} xy=({lt['odom_x']:+.2f},{lt['odom_y']:+.2f}) "
                f"yaw={math.degrees(lt['odom_yaw']):+.1f}° v=({lt['odom_vx']:+.2f},{lt['odom_vy']:+.2f}) "
                f"cmd=({lt['cmd_vx']:+.2f},{lt['cmd_vy']:+.2f},{lt['cmd_wz']:+.2f}) "
                f"tilt={lt['tilt_deg']:.1f}° T={lt['max_temp']:.0f}C V={lt['power_v']:.2f}V dt_max={lt['dt_max_ms']:.2f}ms"
            )

    node.create_timer(0.02, tick)
    node.get_logger().info(f"go2_rl_ros2_bridge ready -> {board_ip}:19001 (publish_tf={publish_tf})")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()

def run_test_vel(board_ip: str, vx: float, vy: float, wz: float, dur_s: float):
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    sock.bind(("0.0.0.0", 19002))
    sock.settimeout(0.05)
    seq, tel, t_wait = 1, None, time.monotonic() + 3.0
    while time.monotonic() < t_wait:
        sock.sendto(pack_cmd(seq), (board_ip, 19001))
        seq += 1
        try:
            tel = unpack_tel(sock.recv(2048))
            if tel: break
        except socket.timeout:
            pass
    if not tel or tel["fsm"] != 2:
        print(f"[ABORT] 未收到遥测或狗不在 RL_ACTIVE 态 (fsm={tel['fsm'] if tel else None})")
        return 1
    x0, y0 = tel["odom_x"], tel["odom_y"]
    print(f"[TEST-VEL] 开始发送 ({vx:+.2f}, {vy:+.2f}, {wz:+.2f}) 持续 {dur_s:.2f}s ...")
    t_end = time.monotonic() + dur_s
    last_tel = tel
    while time.monotonic() < t_end:
        sock.sendto(pack_cmd(seq, 0, vx, vy, wz), (board_ip, 19001))
        seq += 1
        try:
            t2 = unpack_tel(sock.recv(2048))
            if t2:
                last_tel = t2
                if t2["fsm"] != 2:
                    print(f"[STOP] 退出 RL_ACTIVE -> {FSM_NAMES.get(t2['fsm'])}")
                    break
        except socket.timeout:
            pass
        time.sleep(0.02)
    for _ in range(15):
        sock.sendto(pack_cmd(seq), (board_ip, 19001))
        seq += 1
        time.sleep(0.02)
    print(f"[DONE] 位移 Δxy=({last_tel['odom_x']-x0:+.3f}, {last_tel['odom_y']-y0:+.3f})m | 板端回传cmd=({last_tel['cmd_vx']:+.2f}, {last_tel['cmd_vy']:+.2f}, {last_tel['cmd_wz']:+.2f}) | dt_max={last_tel['dt_max_ms']:.2f}ms")
    return 0


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--board-ip", default="192.168.123.117")
    ap.add_argument("--publish-tf", action="store_true")
    ap.add_argument("--move-distance-m", type=float, default=None)
    ap.add_argument("--stop-margin-m", type=float, default=0.035)
    ap.add_argument("--test-vel", nargs=4, type=float, metavar=("VX", "VY", "WZ", "DUR_S"), default=None)
    args = ap.parse_args()
    if args.test_vel is not None:
        sys.exit(run_test_vel(args.board_ip, *args.test_vel))
    if args.move_distance_m is not None:
        sys.exit(run_move_distance(args.board_ip, args.move_distance_m, args.stop_margin_m))
    run_ros2_bridge(args.board_ip, args.publish_tf)
