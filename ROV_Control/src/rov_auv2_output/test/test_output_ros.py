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
from px4_msgs.msg import ActuatorMotors, VehicleStatus, OffboardControlMode
from std_msgs.msg import String

PROGRAM = Path(sys.argv.pop(1)).resolve()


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
        args = [str(PROGRAM), "--ros-args", "-r", "__ns:=/auv2_test"]
        for setting in [f"port:={self.port}", "motor:=[1,2,3,4,5,6,7,8]",
                        "sign:=[1,1,1,1,1,1,1,1]", "limit:=[0.2,0.2,0.2,0.2,0.2,0.2,0.2,0.2]",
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
        self.assertEqual(hello, f"BOAT/2 auv2-lab {boot} dry\n")
        self.stream.sendall(b"TAKE/2 " + b"a" * 32 + b"\n")

    def send_status(self, armed, armed_time=1010000, mode_time=990000):
        self.status.publish(VehicleStatus(
            timestamp=time.time_ns() // 1000, system_id=1,
            arming_state=VehicleStatus.ARMING_STATE_ARMED if armed else VehicleStatus.ARMING_STATE_DISARMED,
            armed_time=armed_time if armed else 0, nav_state_timestamp=mode_time,
            nav_state=VehicleStatus.NAVIGATION_STATE_OFFBOARD if armed else 0))

    def spin(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=.003)

    def exchange(self, action="idle", y=0, source="pad"):
        poll = self.reader.readline().decode().split()
        self.assertEqual(len(poll), 2, f"未收到询问，末次诊断 {self.preview}")
        self.assertEqual(poll[0], "POLL/2")
        self.stream.sendall(f"AUV2/2 {poll[1]} {source} {action} 0 {y} 0 0\n".encode())
        return self.reader.readline().decode().split()

    def test_requires_operator_certificate(self):
        with self.assertRaises((ssl.SSLError, ConnectionResetError, EOFError)):
            self.enter(certificate=False)
        self.spin(.1)
        self.assertFalse(self.beats or self.commands)
        # 缺证书的握手被拒后，受信操作者仍可接管。这一次接管结束后不得再接入。
        self.enter()
        self.assertEqual(self.exchange("stop")[2], "stopped")
        with self.assertRaises(ConnectionRefusedError):
            socket.create_connection(("127.0.0.1", self.port), timeout=.3).close()

    def test_port_probe_does_not_consume_takeover(self):
        with socket.create_connection(("127.0.0.1", self.port), timeout=.5):
            pass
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
        # 状态均由测试生成。预送先发中立，模拟切模式和解锁后再松开回中、按住、推杆。
        self.send_status(False)
        self.enter()
        for _ in range(27):
            self.send_status(False)
            reply = self.exchange()
            self.assertEqual(reply[11], "blocked")
            self.spin(.012)
        self.assertTrue(self.beats)
        self.assertTrue(self.commands)
        self.assertTrue(all(not any(c.control[:8]) for c in self.commands))
        self.assertEqual(reply[-1], "zero")
        self.assertTrue(all(b.direct_actuator and not any((b.position, b.velocity, b.acceleration,
                            b.attitude, b.body_rate, b.thrust_and_torque)) for b in self.beats))
        self.send_status(True)
        self.spin(.02)
        self.exchange()
        self.exchange("hold")
        for _ in range(4):
            self.send_status(True)
            reply = self.exchange("hold", 1000)
            self.spin(.025)
        self.assertEqual(reply[11:13], ["enabled", "active"])
        self.assertEqual(reply[-1], "drive")
        self.assertLess(int(reply[-2]), int(reply[1]))
        self.assertTrue(self.commands)
        self.assertTrue(any(all(abs(x-.2) < 1e-5 for x in c.control[:4]) for c in self.commands))
        self.assertTrue(all(not any(c.control[4:8]) for c in self.commands))

    def test_offboard_ownership_and_loss(self):
        self.drive()
        # 通信线路仍打开，站端停止应答；不能靠手柄/心跳线程继续维持旧值。
        self.spin(.34)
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
            reply = self.exchange("hold", 1000)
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
        reply = self.exchange("hold", 1000)
        self.assertEqual(reply[2], "stopped")
        self.assertEqual(reply[11:13], ["blocked", "duplicate_output"])
        self.spin(.20)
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
            reply = self.exchange("hold", 1000)
            if reply[2] == "stopped":
                break
        self.assertEqual(reply[11:13], ["blocked", "status_timeout"])
        self.spin(.18)
        self.assertTrue(all(not any(c.control[:8]) for c in self.commands[-5:]))


if __name__ == "__main__":
    unittest.main()
