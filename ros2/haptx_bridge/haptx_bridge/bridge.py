"""
haptx_bridge: the HaptX gloves on ROS 2.

    ik_stream / ik_stream_feedback --UDP stream_port (H2)--> haptx_bridge
        --> haptx/<side>/hand_state     haptx_msgs/HandState     angles + joint orientations
        --> haptx/<side>/joint_states   sensor_msgs/JointState   angles only, NaN when missing

    ik_stream_feedback <--UDP feedback_host:feedback_port (GFT)-- haptx_bridge
        <-- haptx/<side>/fingertip_forces   haptx_msgs/FingertipForces   [N] per glove finger

<side> is left or right. Joint names in joint_states: <side>_<finger>_<joint>,
finger thumb/index/middle/ring/pinky, joint mcp/pip/dip/add.

    ros2 launch haptx_bridge haptx_bridge.launch.py
    ros2 run haptx_bridge haptx_bridge --ros-args -p hands:=right
"""

import math
import socket
import threading
import time

import rclpy
from geometry_msgs.msg import Quaternion
from haptx_msgs.msg import FingertipForces, HandState
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState

FINGERS = ("thumb", "index", "middle", "ring", "pinky")
JOINTS = ("mcp", "pip", "dip", "add")
SIDE_OF = {"L": "left", "R": "right"}
LETTER_OF = {"left": "L", "right": "R"}
FINGER_FIELDS = 18                       # ang_ok, 4 angles, ori_ok, 3 quaternions
H2_FIELDS = 4 + len(FINGERS) * FINGER_FIELDS
MAX_FORCE = 50.0                         # [N] the glove program clamps to this too
STALE_S = 1.0                            # a glove silent this long is reported as stopped
COUNT_REPORT_S = 5.0                     # error counters are logged at most this often


def parse_hand_frame(text):
    """One H2 frame -> (letter, seq, t_ms, fingers), or None if it is malformed.

    H2,<L|R>,<seq>,<t_ms>, then per finger (thumb, index, middle, ring, pinky):
      <ang_ok>,<mcp>,<pip>,<dip>,<add>,<ori_ok>,<w,x,y,z joint1>,<joint2>,<joint3>
    Each finger comes back as (has_angles, [mcp, pip, dip, add], has_orientations,
    [(w, x, y, z)] * 3).
    """
    parts = text.strip().split(",")
    if len(parts) != H2_FIELDS or parts[0] != "H2" or parts[1] not in SIDE_OF:
        return None
    try:
        seq, t_ms = int(parts[2]), int(parts[3])
        fingers = []
        for f in range(len(FINGERS)):
            v = parts[4 + FINGER_FIELDS * f: 4 + FINGER_FIELDS * (f + 1)]
            angles = [float(x) for x in v[1:5]]
            quats = [tuple(float(x) for x in v[6 + 4 * j: 10 + 4 * j]) for j in range(3)]
            fingers.append((v[0] == "1", angles, v[5] == "1", quats))
    except ValueError:
        return None
    return parts[1], seq, t_ms, fingers


def format_forces(letter, seq, forces):
    """GFT,<L|R>,<seq>,<thumb>,<index>,<middle>,<ring>,<pinky>   [N]"""
    return "GFT,%s,%d,%s" % (letter, seq, ",".join("%.3f" % f for f in forces))


def clean_force(value):
    value = float(value)
    return min(MAX_FORCE, max(0.0, value)) if math.isfinite(value) else 0.0


class HaptxBridge(Node):

    def __init__(self):
        super().__init__("haptx_bridge")
        hands = self.declare_parameter("hands", "both").value
        stream_port = self.declare_parameter("stream_port", 9871).value
        feedback_host = self.declare_parameter("feedback_host", "127.0.0.1").value
        feedback_port = self.declare_parameter("feedback_port", 9873).value
        if hands not in ("left", "right", "both"):
            raise ValueError(f"hands must be left, right or both, got '{hands}'")
        self.sides = ["left", "right"] if hands == "both" else [hands]

        # Glove -> ROS
        self.hand_pub = {s: self.create_publisher(HandState, f"haptx/{s}/hand_state", 10)
                         for s in self.sides}
        self.joint_pub = {s: self.create_publisher(JointState, f"haptx/{s}/joint_states", 10)
                          for s in self.sides}
        self.joint_names = {s: [f"{s}_{f}_{j}" for f in FINGERS for j in JOINTS]
                            for s in self.sides}

        # ROS -> glove. Best effort subscribers match any publisher.
        self.feedback_address = (feedback_host, feedback_port)
        self.force_seq = {s: 0 for s in self.sides}
        for side in self.sides:
            self.create_subscription(FingertipForces, f"haptx/{side}/fingertip_forces",
                                     lambda msg, side=side: self.on_forces(side, msg),
                                     qos_profile_sensor_data)

        self.tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            self.rx.bind(("0.0.0.0", stream_port))
        except OSError as e:
            raise RuntimeError(f"cannot listen on UDP {stream_port}: {e} -- "
                               f"is another receiver of the glove stream running?") from e
        self.rx.settimeout(0.2)

        self.last_frame = {s: None for s in self.sides}   # monotonic time of the newest frame
        self.frames = {s: 0 for s in self.sides}
        self.bad = 0
        self.other_hand = 0
        self.send_errors = 0
        self.reported = {"bad": 0, "other_hand": 0, "send_errors": 0}
        self.next_count_report = 0.0
        self.live = {s: False for s in self.sides}

        self.running = True
        self.receiver = threading.Thread(target=self.receive_loop, daemon=True)
        self.receiver.start()
        self.create_timer(0.5, self.report)

        self.get_logger().info(
            f"gloves: {', '.join(self.sides)} | glove stream on UDP {stream_port} | "
            f"forces to {feedback_host}:{feedback_port}")

    # ----- glove -> ROS

    def receive_loop(self):
        while self.running:
            try:
                data = self.rx.recv(4096)
            except socket.timeout:
                continue
            except OSError:
                break                                  # socket closed: shutting down
            frame = parse_hand_frame(data.decode("ascii", "replace"))
            if frame is None:
                self.bad += 1
                continue
            letter, seq, t_ms, fingers = frame
            side = SIDE_OF[letter]
            if side not in self.hand_pub:
                self.other_hand += 1                   # a glove not selected with `hands`
                continue
            self.publish_hand(side, seq, t_ms, fingers)
            self.last_frame[side] = time.monotonic()
            self.frames[side] += 1

    def publish_hand(self, side, seq, t_ms, fingers):
        hand = HandState()
        hand.header.stamp = self.get_clock().now().to_msg()
        hand.header.frame_id = f"haptx_{side}"
        hand.side = side
        hand.seq = seq & 0xFFFFFFFF
        hand.glove_time_ms = t_ms & 0xFFFFFFFF
        for finger, name, (has_angles, angles, has_orientations, quats) in zip(
                hand.fingers, FINGERS, fingers):
            finger.name = name
            finger.has_angles = has_angles
            finger.mcp, finger.pip, finger.dip, finger.adduction = angles
            finger.has_orientations = has_orientations
            finger.orientations = [Quaternion(w=w, x=x, y=y, z=z) for (w, x, y, z) in quats]
        self.hand_pub[side].publish(hand)

        joints = JointState()
        joints.header = hand.header
        joints.name = self.joint_names[side]
        joints.position = [a if has_angles else math.nan
                           for (has_angles, angles, _, _) in fingers for a in angles]
        self.joint_pub[side].publish(joints)

    # ----- ROS -> glove

    def on_forces(self, side, msg):
        forces = [clean_force(f) for f in msg.force]
        self.force_seq[side] += 1
        self.send_forces(side, forces)

    def send_forces(self, side, forces):
        text = format_forces(LETTER_OF[side], self.force_seq[side], forces)
        try:
            self.tx.sendto(text.encode("ascii"), self.feedback_address)
        except OSError:
            self.send_errors += 1

    # ----- status

    def report(self):
        now = time.monotonic()
        for side in self.sides:
            last = self.last_frame[side]
            live = last is not None and now - last <= STALE_S
            if live != self.live[side]:
                self.live[side] = live
                if live:
                    self.get_logger().info(f"{side} glove: streaming")
                else:
                    self.get_logger().warn(f"{side} glove: no frames for {STALE_S:.0f} s")
        if now < self.next_count_report:
            return
        self.next_count_report = now + COUNT_REPORT_S
        for name, text in (("bad", "malformed glove frames"),
                           ("other_hand", "frames of a glove not in `hands`"),
                           ("send_errors", "force messages that could not be sent")):
            count = getattr(self, name)
            if count != self.reported[name]:
                self.reported[name] = count
                self.get_logger().warn(f"{text}: {count} so far")

    def close(self):
        """Releases the gloves right away (zero forces) instead of after the
        glove program's timeout, then closes the sockets."""
        self.running = False
        for side in self.sides:
            self.force_seq[side] += 1
            self.send_forces(side, [0.0] * len(FINGERS))
        self.rx.close()
        self.tx.close()


def main(args=None):
    rclpy.init(args=args)
    node = None
    status = 0
    try:
        node = HaptxBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (RuntimeError, ValueError) as e:            # bad parameter, busy port
        rclpy.logging.get_logger("haptx_bridge").error(str(e))
        status = 1
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()
    return status


if __name__ == "__main__":
    main()
