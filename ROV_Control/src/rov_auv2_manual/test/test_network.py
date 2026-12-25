"""以本机回环跑真实 TCP 程序，验证错误帧、半帧与重新连接。无设备依赖。"""
import socket
import subprocess
import sys
import tempfile
import time
import unittest

EXE = sys.argv.pop(1)


def read_poll(stream):
    tag, seq = stream.readline().decode("ascii").split()
    assert tag == "POLL/1"
    return int(seq)


def cycle(stream, action, axes="0 0 0 0"):
    seq = read_poll(stream)
    stream.write(f"AUV2/1 {seq} sim {action} {axes}\n".encode("ascii"))
    fields = stream.readline().decode("ascii").split()
    assert fields[:2] == ["ECHO/1", str(seq)]
    return fields[2], [int(x) for x in fields[3:]]


class SocketTest(unittest.TestCase):
    def setUp(self):
        with socket.socket() as port:
            port.bind(("127.0.0.1", 0))
            self.addr = port.getsockname()
        self.log = tempfile.TemporaryFile()
        self.addCleanup(self.log.close)
        self.server = subprocess.Popen([EXE, "--port", str(self.addr[1])], stdout=self.log)
        self.addCleanup(self.stop)
        for _ in range(100):
            try:
                self.conn, self.stream = self.connect()
                break
            except ConnectionRefusedError:
                time.sleep(.01)
        else:
            self.fail("接收程序没有开始监听")

    def connect(self):
        conn = socket.create_connection(self.addr, timeout=2)
        self.addCleanup(conn.close)
        stream = conn.makefile("rwb", buffering=0)
        self.addCleanup(stream.close)
        return conn, stream

    def stop(self):
        if self.server.poll() is None:
            self.server.terminate()
            self.server.wait(timeout=2)

    def enter(self):
        self.assertEqual(cycle(self.stream, "idle")[0], "ready")
        self.assertEqual(cycle(self.stream, "hold")[0], "active")
        self.assertEqual(cycle(self.stream, "hold", "0 1000 0 0")[1], [1000]*4 + [0]*4)

    def test_half_frame_does_not_keep_link_alive(self):
        self.enter()
        seq = read_poll(self.stream)
        self.stream.write(f"AUV2/1 {seq} sim hold 0 1000".encode("ascii"))
        self.assertEqual(self.stream.readline(), b"")
        self.stop()
        self.log.seek(0)
        lines = self.log.read().decode().splitlines()
        self.assertTrue(lines[-1].endswith("timeout" + " 0"*8))
        delay = int(lines[-1].split()[0]) - int(lines[-2].split()[0])
        # 150 ms 逻辑门限。保留操作系统调度余量，不将该值用作实艇停止指标。
        self.assertTrue(140 <= delay <= 500, delay)

    def test_two_sticks_do_not_attenuate_each_other(self):
        self.enter()
        _, values = cycle(self.stream, "hold", "1000 1000 0 -1000")
        self.assertEqual(values, [0, 1000, 0, 1000, 1000, 1000, -1000, -1000])
        self.assertEqual(cycle(self.stream, "lost"), ("lost", [0]*8))
        self.assertEqual(cycle(self.stream, "hold", "0 550 0 0"), ("neutral", [0]*8))
        self.assertEqual(cycle(self.stream, "idle")[0], "ready")
        self.assertEqual(cycle(self.stream, "hold")[0], "active")
        self.assertEqual(cycle(self.stream, "hold", "0 550 0 0")[1], [500]*4 + [0]*4)

    def test_pad_heave_without_bumper_cannot_arm(self):
        seq = read_poll(self.stream)
        self.stream.write(f"AUV2/1 {seq} pad steer 0 0 0 0 300 700\n".encode())
        self.assertEqual(self.stream.readline().decode().strip(),
                         f"ECHO/1 {seq} active 0 0 0 0 400 400 400 400")
        seq = read_poll(self.stream)
        self.stream.write(f"AUV2/1 {seq} pad both 0 0 0 0 0 0\n".encode())
        self.assertEqual(self.stream.readline(), b"")

    def test_duplicate_sequence_closes_link(self):
        seq = read_poll(self.stream)
        self.stream.write(f"AUV2/1 {seq-1} sim idle 0 0 0 0\n".encode("ascii"))
        self.assertEqual(self.stream.readline(), b"")

    def test_second_client_stop_and_reconnect(self):
        self.enter()
        _, second = self.connect()
        self.assertEqual(second.readline(), b"")
        self.assertEqual(cycle(self.stream, "stop"), ("stopped", [0]*8))
        self.assertEqual(self.stream.readline(), b"")
        _, fresh = self.connect()
        self.assertEqual(cycle(fresh, "hold", "1000 0 0 0"), ("neutral", [0]*8))

    def test_short_reads_and_abrupt_close(self):
        seq = read_poll(self.stream)
        self.stream.write(f"AUV2/1 {seq} pad id".encode("ascii"))
        time.sleep(.005)
        self.stream.write(b"le 0 0 0 0\n")
        self.assertIn(b" ready ", self.stream.readline())
        self.stream.close()
        self.conn.close()
        time.sleep(.05)
        self.stop()
        self.log.seek(0)
        self.assertIn(b" closed" + b" 0"*8, self.log.read())


if __name__ == "__main__":
    unittest.main()
