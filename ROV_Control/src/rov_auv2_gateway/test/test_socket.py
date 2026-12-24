"""使用独立域和回环端口启动真实网关，验证只读、单客户端及断线重连。"""
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import unittest

PROGRAM = Path(sys.argv.pop(1))


class TelemetrySocket(unittest.TestCase):
    def test_read_only_single_client(self):
        self.assertNotEqual(os.getenv("ROS_DOMAIN_ID", "0"), "0")
        self.assertEqual(os.getenv("FASTDDS_BUILTIN_TRANSPORTS"), "SHM")
        with socket.socket() as tmp:
            tmp.bind(("127.0.0.1", 0))
            addr = tmp.getsockname()
        proc = subprocess.Popen([str(PROGRAM), "--ros-args", "-p", f"port:={addr[1]}",
                                 "-p", "origin:=sim", "-r", "__ns:=/auv2_test"])
        try:
            deadline = time.monotonic() + 4
            while True:
                try:
                    primary = socket.create_connection(addr, timeout=2)
                    break
                except ConnectionRefusedError:
                    if proc.poll() is not None or time.monotonic() >= deadline:
                        raise
                    time.sleep(.02)
            with primary, primary.makefile("rb") as reader:
                first = json.loads(reader.readline())
                self.assertEqual(first["origin"], "sim")
                self.assertEqual(len(first["samples"]), 4)
                self.assertFalse(any(s["valid"] for s in first["samples"].values()))
                with socket.create_connection(addr, timeout=2) as extra:
                    self.assertEqual(extra.recv(1), b"")
                self.assertGreater(json.loads(reader.readline())["seq"], first["seq"])
                # 艇况口只负责下发读数，收到任意客户端内容就撤销连接。
                primary.sendall(b"input\n")
                try:
                    while reader.readline():
                        self.assertLess(time.monotonic(), deadline)
                except ConnectionResetError:
                    pass
            with socket.create_connection(addr, timeout=2) as second, second.makefile("rb") as reader:
                latest = json.loads(reader.readline())
                self.assertEqual(first["boot_id"], latest["boot_id"])
                self.assertGreater(latest["seq"], first["seq"])
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
            proc.wait(4)
        self.assertEqual(proc.returncode, 0)


if __name__ == "__main__":
    unittest.main()
