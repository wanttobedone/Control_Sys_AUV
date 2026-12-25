"""用临时证书和合成的 v5 状态检验实际组帧。只准调用不安装的测试程序。"""
import json
import math
import os
from pathlib import Path
import signal
import socket
import ssl
import subprocess
import sys
import tempfile
import time
import unittest

import rclpy
from rclpy.qos import qos_profile_sensor_data
from px4_msgs.msg import ActuatorMotors, VehicleStatus, OffboardControlMode, VehicleCommand, VehicleCommandAck
from std_msgs.msg import String

PROGRAM = Path(sys.argv.pop(1)).resolve()
PROFILE = Path(__file__).resolve().parents[2] / "rov_bringup/config/auv2_output.yaml"


def make_credentials(folder):
    """一次性测试 CA 与两端证书。测试结束由临时目录回收，不得作为部署证书。"""
    def ssl_tool(*args):
        subprocess.run(["openssl", *args], cwd=folder, check=True,
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=10)
    ssl_tool("req", "-x509", "-newkey", "ec", "-pkeyopt", "ec_paramgen_curve:P-256",
             "-nodes", "-days", "1", "-subj", "/CN=Test", "-keyout", "ca.key", "-out", "ca.pem")
    for name, kind in (("auv2-lab", "serverAuth"), ("operator-lab", "clientAuth")):
        ssl_tool("req", "-newkey", "ec", "-pkeyopt", "ec_paramgen_curve:P-256", "-nodes",
                 "-subj", "/CN=" + name, "-keyout", name + ".key", "-out", name + ".csr")
        (folder / "ext").write_text(f"subjectAltName=DNS:{name}\nextendedKeyUsage={kind}\n")
        ssl_tool("x509", "-req", "-days", "1", "-in", name + ".csr", "-CA", "ca.pem",
                 "-CAkey", "ca.key", "-CAcreateserial", "-extfile", "ext", "-out", name + ".pem")


class OutputTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if (PROGRAM.name != "auv2_output_fixture" or os.getenv("ROS_DOMAIN_ID", "0") == "0"
                or os.getenv("FASTDDS_BUILTIN_TRANSPORTS") != "SHM"):
            raise RuntimeError("只允许测试域内的本机消息夹具")
        cls.temp = tempfile.TemporaryDirectory()
        cls.folder = Path(cls.temp.name)
        make_credentials(cls.folder)
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.try_shutdown()
        cls.temp.cleanup()

    def setUp(self):
        self.node = rclpy.create_node("auv2_software_receiver")
        self.addCleanup(self.node.destroy_node)
        self.status = self.node.create_publisher(VehicleStatus, "/auv2_test/vehicle_status_v5", 1)
        self.commands, self.beats = [], []
        self.requests = []
        self.ack = self.node.create_publisher(VehicleCommandAck, "/auv2_test/vehicle_command_ack_v2", 4)
        self.node.create_subscription(VehicleCommand, "/auv2_test/in/vehicle_command_v1",
                                      self.requests.append, qos_profile_sensor_data)
        self.preview = {}
        self.node.create_subscription(String, "/auv2_test/output/preview",
                                      self.on_preview, 1)
        self.motor_reader = self.node.create_subscription(
            ActuatorMotors, "/auv2_test/in/actuator_motors", self.commands.append,
            qos_profile_sensor_data)
        self.node.create_subscription(OffboardControlMode, "/auv2_test/in/offboard_control_mode",
                                      self.beats.append, qos_profile_sensor_data)
        with socket.socket() as tmp:
            tmp.bind(("127.0.0.1", 0))
            self.port = tmp.getsockname()[1]
        # 与部署脚本使用同一份 MEE 参数表。保留实际 motor 和 sign，只在隔离测试中
        # 覆盖回环地址、一次性证书和归一化测试上限，绝不以测试结果填实艇验收标志。
        args = [str(PROGRAM), "--ros-args", "-r", "__ns:=/auv2_test", "--params-file", str(PROFILE)]
        for setting in [f"port:={self.port}", "bind:=127.0.0.1", "peer:=127.0.0.1",
                        "limit:=[0.2,0.2,0.2,0.2,0.2,0.2,0.2,0.2]",
                        "ca:=ca.pem", "certificate:=auv2-lab.pem", "key:=auv2-lab.key"]:
            args.extend(["-p", setting])
        self.proc = subprocess.Popen(args, cwd=self.folder)
        self.addCleanup(self.close_process)
        deadline = time.monotonic() + 4
        while self.status.get_subscription_count() == 0 or not all(
                self.node.count_publishers("/auv2_test/in/" + t)
                for t in ["actuator_motors", "offboard_control_mode"]):
            if self.proc.poll() is not None or time.monotonic() > deadline:
                self.fail("测试程序未启动")
            rclpy.spin_once(self.node, timeout_sec=.02)
        self.wait_readers(True)

    def on_preview(self, message):
        self.preview = json.loads(message.data)

    def wait_readers(self, matched):
        # 站端发现话题不代表执行端已匹配模拟接收者。等执行端自己报告匹配状态，
        # 不用固定延时猜测建链时间，也不放宽任何运行期的超时和缺少订阅者保护。
        deadline = time.monotonic() + 3
        while self.preview.get("readers_matched") is not matched:
            if time.monotonic() >= deadline or self.proc.poll() is not None:
                self.fail(f"测试接收器未达到预期匹配状态 {matched}: {self.preview}")
            rclpy.spin_once(self.node, timeout_sec=.02)

    def close_process(self):
        if self.proc.poll() is None:
            self.proc.send_signal(signal.SIGINT)
            self.proc.wait(4)

    def enter(self, certificate=True):
        ctx = ssl.create_default_context(cafile=str(self.folder / "ca.pem"))
        ctx.minimum_version = ssl.TLSVersion.TLSv1_3
        if certificate:
            ctx.load_cert_chain(str(self.folder / "operator-lab.pem"),
                                str(self.folder / "operator-lab.key"))
        # DDS 发现发布者和服务端加载证书没有固定先后，拒绝连接不算认证失败。
        deadline = time.monotonic() + 3.0
        while True:
            try:
                sock = socket.create_connection(("127.0.0.1", self.port), timeout=1)
                break
            except ConnectionRefusedError:
                if self.proc.poll() is not None or time.monotonic() >= deadline:
                    raise
                time.sleep(.01)
        self.stream = ctx.wrap_socket(sock, server_hostname="auv2-lab")
        self.addCleanup(self.stream.close)
        self.reader = self.stream.makefile("rb")
        self.addCleanup(self.reader.close)
        boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        hello = self.reader.readline().decode()
        if not hello:
            raise EOFError("握手被拒")
        self.assertEqual(hello, f"BOAT/3 auv2-lab {boot} dry\n")
        self.stream.sendall(b"TAKE/3 " + b"a" * 32 + b"\n")

    def send_status(self, armed, armed_time=1010000, mode_time=990000, offboard=False):
        self.status.publish(VehicleStatus(
            timestamp=time.time_ns() // 1000, system_id=1,
            arming_state=VehicleStatus.ARMING_STATE_ARMED if armed else VehicleStatus.ARMING_STATE_DISARMED,
            armed_time=armed_time if armed else 0, nav_state_timestamp=mode_time,
            nav_state=VehicleStatus.NAVIGATION_STATE_OFFBOARD if armed or offboard else 0))

    def respond(self, cmd, result=VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED):
        # 模拟 Commander 把 source_system/component 回填到 ACK 的目标地址。
        self.assertEqual(cmd.target_system, 1)
        self.assertEqual(cmd.target_component, 1)
        self.assertTrue(cmd.from_external)
        self.ack.publish(VehicleCommandAck(
            timestamp=time.time_ns() // 1000, command=cmd.command, result=result,
            target_system=cmd.source_system, target_component=cmd.source_component))

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.003)

    def exchange(self, action="steer", y=0, source="pad", lt=0, rt=0):
        poll = self.reader.readline().decode().split()
        self.assertEqual(len(poll), 2, f"未收到询问，末次诊断 {self.preview}")
        self.assertEqual(poll[0], "POLL/3")
        self.stream.sendall(f"AUV2/3 {poll[1]} {source} {action} 0 {y} 0 0 {lt} {rt}\n".encode())
        return self.reader.readline().decode().split()

    def test_requires_operator_certificate(self):
        self.send_status(True)
        self.spin(.05)
        with self.assertRaises((ssl.SSLError, ConnectionResetError, EOFError)):
            self.enter(certificate=False)
        self.spin(.1)
        self.assertFalse(self.requests or self.beats or self.commands)
        # 缺证书的握手被拒后，受信操作者仍可接管。新一轮连接须拿到退出之后的上锁状态。
        self.send_status(False)
        self.spin(.06)
        self.enter()
        self.assertEqual(self.exchange("stop")[2], "stopped")
        self.spin(.08)
        self.assertEqual(len(self.requests), 1)
        self.respond(self.requests[-1])
        self.send_status(False)
        self.spin(.08)
        self.enter()
        self.assertEqual(self.exchange("stop")[2], "stopped")

    def test_port_probe_does_not_consume_takeover(self):
        with socket.create_connection(("127.0.0.1", self.port), timeout=.5):
            pass
        self.send_status(False)
        self.spin(.06)
        self.enter()
        self.assertEqual(self.exchange("stop")[2], "stopped")
        self.assertFalse(self.beats or self.commands)

    def test_simulated_source_is_refused(self):
        self.send_status(False)
        self.enter()
        self.assertEqual(self.exchange(source="sim"), [])
        self.spin(.2)
        self.assertFalse(self.beats or self.commands)

    def drive(self):
        self.send_status(False)
        self.enter()
        for _ in range(3):
            self.send_status(False)
            self.exchange()
            self.spin(.01)
        # 只有新鲜的双肩键连续样本能请求切模式。检查中立、请求顺序和状态回读。
        self.assertFalse(self.requests)
        for _ in range(47):
            self.send_status(False)
            reply = self.exchange("both")
            self.spin(.025)
            self.assertEqual(reply[11], "blocked")
            if self.requests:
                break
        self.assertTrue(self.beats and self.commands)
        self.assertTrue(all(not any(c.control[:8]) for c in self.commands))
        self.assertEqual(reply[14], "zero")
        self.assertTrue(all(b.direct_actuator and not any((b.position, b.velocity, b.acceleration,
                            b.attitude, b.body_rate, b.thrust_and_torque)) for b in self.beats))
        self.assertEqual(len(self.requests), 1)
        mode = self.requests[0]
        self.assertEqual((mode.command, mode.param1, mode.param2),
                         (VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1., 6.))
        self.respond(mode)
        self.spin(.025)
        self.assertEqual(len(self.requests), 1)
        for _ in range(4):
            self.send_status(False, offboard=True)
            self.exchange("both")
            self.spin(.03)
            if len(self.requests) > 1:
                break
        self.assertEqual(len(self.requests), 2)
        arm = self.requests[1]
        self.assertEqual((arm.command, arm.param1, arm.param2),
                         (VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1., 0.))
        self.respond(arm)
        self.send_status(True)
        self.spin(.025)
        self.assertEqual(self.exchange("steer", 1000)[11], "blocked")
        self.exchange()
        for _ in range(4):
            self.send_status(True)
            reply = self.exchange("steer", 1000)
            self.spin(.025)
        self.assertEqual(reply[11:13], ["enabled", "active"])
        self.assertEqual(reply[14], "drive")
        self.assertLess(int(reply[13]), int(reply[1]))
        self.assertTrue(self.commands)
        # 前进的 T1..4 物理请求同为正，映射到电调时只有 T2 与 T4 取反。
        self.assertTrue(any(all(abs(x-y) < 1e-5 for x, y in zip(c.control[:4], (.2, -.2, .2, -.2)))
                            for c in self.commands))
        self.assertTrue(all(not any(c.control[4:8]) for c in self.commands))

    def test_profile_compensates_heave_once_after_physical_mix(self):
        self.drive()
        for lt, rt, up in [(0, 500, .1), (750, 0, -.15), (400, 400, 0.)]:
            for _ in range(3):
                self.send_status(True)
                reply = self.exchange(lt=lt, rt=rt)
                self.spin(.025)
            # 回显按艇体正推力显示。只在执行层补偿 T6 和 T7，水平组归零。
            self.assertEqual(list(map(int, reply[3:11])), [0]*4 + [rt-lt]*4)
            for actual, wanted in zip(self.commands[-1].control[:8], (0., 0., 0., 0., up, -up, -up, up)):
                self.assertAlmostEqual(actual, wanted, places=5)
        self.assertEqual(self.exchange("stop")[2], "stopped")
        self.spin(.06)
        self.respond(self.requests[-1])
        self.send_status(False)
        self.spin(.06)

    def test_external_arm_lost_before_first_sample(self):
        # 已认证且已收到第一条 POLL，但手柄一帧都没有送回。此时也要上锁。
        for _ in range(3):
            self.send_status(True)
            self.spin(.035)
        self.assertFalse(self.requests or self.beats or self.commands)
        self.enter()
        self.assertEqual(self.reader.readline(), b"POLL/3 1\n")
        self.spin(.32)
        self.assertEqual(len(self.requests), 1)
        stop = self.requests[0]
        self.assertEqual((stop.command, stop.param1, stop.param2),
                         (VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0., 0.))
        self.assertFalse(self.commands or self.beats)
        self.respond(stop)
        self.send_status(False)
        self.spin(.06)

    def test_x_disarms_without_closing_socket(self):
        self.drive()
        self.assertEqual(self.exchange("disarm")[11:13], ["blocked", "disarming"])
        self.spin(.05)
        stop = self.requests[-1]
        self.assertEqual((stop.command, stop.param1, stop.param2),
                         (VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0., 0.))
        self.assertNotEqual(stop.source_component, self.requests[1].source_component)
        self.respond(self.requests[1])  # 迟到的 ARM 回执不可充当 DISARM
        self.send_status(False, offboard=True)
        self.spin(.025)
        self.assertEqual(self.exchange()[12], "disarming")
        self.respond(stop)
        self.spin(.025)
        self.assertEqual(self.exchange()[15], "disarmed")
        for _ in range(3):
            self.assertEqual(self.exchange(rt=500)[11], "blocked")
        self.spin(.035)
        self.assertTrue(all(not any(c.control[:8]) for c in self.commands[-3:]))
        self.assertEqual(self.exchange("stop")[2], "stopped")

    def test_external_arm_x_then_exit_and_no_interference_on_standby(self):
        for _ in range(3):
            self.send_status(True)
            self.spin(.04)
        self.assertFalse(self.requests or self.beats or self.commands)
        self.enter()
        self.assertEqual(self.exchange()[12], "need_disarmed")
        self.assertEqual(self.exchange("disarm")[12], "disarming")
        self.spin(.06)
        self.assertEqual(len(self.requests), 1)
        self.assertFalse(self.beats or self.commands)
        # 明确拒绝后不能声称已上锁，也不能恢复旧推力。下一次普通上锁被接受时模拟 ACK 丢失。
        self.respond(self.requests[0], VehicleCommandAck.VEHICLE_CMD_RESULT_DENIED)
        for _ in range(16):
            self.send_status(True)
            self.spin(.015)
            reply = self.exchange("steer", y=750)
            self.assertEqual(reply[11:13], ["blocked", "disarm_rejected"])
            if len(self.requests) == 2:
                break
        self.assertEqual(len(self.requests), 2)
        self.assertFalse(self.beats or self.commands)
        for cmd in self.requests:
            self.assertEqual((cmd.command, cmd.param1, cmd.param2),
                             (VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 0., 0.))
        self.send_status(False)
        self.spin(.04)
        self.assertEqual(self.exchange("disarm")[12], "disarmed")
        self.assertEqual(self.exchange("stop")[2], "stopped")
        self.spin(.08)
        self.send_status(True)
        self.spin(.08)
        self.assertEqual(len(self.requests), 2)
        self.enter()
        self.assertEqual(self.exchange("stop")[2], "stopped")
        self.spin(.06)
        self.assertEqual(len(self.requests), 3)
        self.respond(self.requests[-1])
        self.send_status(False)
        self.spin(.04)
        self.assertFalse(self.beats or self.commands)

    def test_replaced_status_publisher_requires_new_session(self):
        self.drive()
        self.node.destroy_publisher(self.status)
        self.status = self.node.create_publisher(VehicleStatus, "/auv2_test/vehicle_status_v5", 1)
        for _ in range(12):
            self.send_status(True)
            self.spin(.015)
            reply = self.exchange("steer", y=700)
            if reply[2] == "stopped":
                break
        self.assertEqual(reply[11:13], ["blocked", "status_source_invalid"])
        self.spin(.12)
        self.assertEqual(self.requests[-1].param1, 0.)
        self.assertEqual(len(self.requests), 3)
        self.respond(self.requests[-1])
        for _ in range(3):
            self.send_status(False)
            self.spin(.06)
        self.enter()
        for _ in range(3):
            self.send_status(False)
            reply = self.exchange()
        self.assertEqual(reply[12], "prestream")
        self.assertEqual(reply[15], "disarmed")
        self.assertEqual(self.exchange("stop")[2], "stopped")
        self.assertEqual(len(self.requests), 3)

    def test_offboard_ownership_and_loss(self):
        self.drive()
        # 通信线路仍打开，站端停止应答；不能靠手柄/心跳线程继续维持旧值。
        self.spin(.34)
        self.assertEqual((len(self.requests), self.requests[-1].param1), (3, 0.))
        self.assertTrue(all(c.reversible_flags == 255 and all(map(math.isnan, c.control[8:]))
                            for c in self.commands))
        self.assertTrue(all(not any(c.control[:8]) for c in self.commands[-2:]))
        count = (len(self.commands), len(self.beats))
        self.spin(.15)
        self.assertEqual((len(self.commands), len(self.beats)), count)

    def reject_new_epoch(self, **changed):
        self.drive()
        # 布尔值仍为已解锁、Offboard，两个时刻只有一个发生变化。操作员一直按住。
        for _ in range(3):
            self.send_status(True, **changed)
            self.spin(.015)
            reply = self.exchange("steer", 1000)
            if reply[2] == "stopped":
                break
        self.assertEqual(reply[11:13], ["blocked", "flight_epoch_changed"])
        self.spin(.2)
        self.assertTrue(all(not any(c.control[:8]) for c in self.commands[-5:]))
        count = (len(self.commands), len(self.beats))
        self.spin(.1)
        self.assertEqual(count, (len(self.commands), len(self.beats)))

    def test_rearm_between_reports(self):
        self.reject_new_epoch(armed_time=1500000)

    def test_reenter_offboard_between_reports(self):
        self.reject_new_epoch(mode_time=1500000)

    def check_exit(self, sig):
        self.drive()
        self.proc.send_signal(sig)
        self.spin(.4)
        self.assertEqual((len(self.requests), self.requests[-1].param1), (3, 0.))
        self.assertIsNone(self.proc.poll(), "普通退出要等飞控确认")
        self.respond(self.requests[-1])
        self.send_status(False)
        self.assertEqual(self.proc.wait(3), 0)
        self.assertTrue(all(not any(c.control[:8]) for c in self.commands[-5:]))

    def test_control_c(self):
        self.check_exit(signal.SIGINT)

    def test_ssh_hangup(self):
        self.check_exit(signal.SIGHUP)

    def test_normal_termination(self):
        self.check_exit(signal.SIGTERM)

    def test_duplicate_heartbeat_publisher(self):
        self.drive()
        self.node.create_publisher(OffboardControlMode, "/auv2_test/in/offboard_control_mode", 1)
        # 第二个发布者只占用名称，不发消息。原程序仍必须送中立并退出操纵。
        self.spin(.08)
        reply = self.exchange("steer", 1000)
        self.assertEqual(reply[2], "stopped")
        self.assertEqual(reply[11:13], ["blocked", "duplicate_output"])
        self.spin(.20)
        self.assertEqual((len(self.requests), self.requests[-1].param1), (3, 0.))
        self.assertTrue(all(not any(c.control[:8]) for c in self.commands[-5:]))

    def test_missing_motor_reader(self):
        self.node.destroy_subscription(self.motor_reader)
        self.wait_readers(False)
        self.enter()
        # 发现订阅者之后，第一帧状态仍可能在 DDS 建链时丢失。持续送上锁状态，
        # 直到看门狗明确拒绝这一次接管，始终不应产生单独的 Offboard 心跳。
        for _ in range(15):
            self.send_status(False)
            reply = self.exchange()
            self.spin(.01)
            if reply[2] == "stopped":
                break
        self.assertEqual(reply[11:13], ["blocked", "missing_output_reader"])
        self.assertFalse(self.beats or self.commands)

    def test_stale_status_is_terminal(self):
        self.drive()
        for _ in range(20):
            reply = self.exchange("steer", 1000)
            if reply[2] == "stopped":
                break
        self.assertEqual(reply[11:13], ["blocked", "status_timeout"])
        self.spin(.18)
        self.assertTrue(all(not any(c.control[:8]) for c in self.commands[-5:]))


if __name__ == "__main__":
    unittest.main()
