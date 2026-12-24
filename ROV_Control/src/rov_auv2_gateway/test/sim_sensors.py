"""局部联调夹具。向 /auv2_test 发送合成传感器，可选 /clock，不接飞控和串口。"""
import argparse
import os
import signal
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from px4_msgs.msg import SensorBaro, SensorCombined, VehicleAirData, VehicleStatus


def run():
    if os.getenv("FASTDDS_BUILTIN_TRANSPORTS") != "SHM" or os.getenv("ROS_DOMAIN_ID", "0") == "0":
        raise RuntimeError("测试必须在专用 ROS 域和本机共享内存中运行")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--clock", action="store_true",
                        help="在隔离测试域发布 /clock，估计器和网关同时设 use_sim_time:=true")
    simulate_time = parser.parse_args().clock
    # 在主线程退出发布循环后再关闭 ROS 上下文，避免 Ctrl+C 恰好落在一组消息中间。
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    node = rclpy.create_node("auv2_sim_samples", use_global_arguments=False)
    imu = node.create_publisher(SensorCombined, "/auv2_test/imu", 20)
    state = node.create_publisher(VehicleStatus, "/auv2_test/status", 5)
    air = node.create_publisher(VehicleAirData, "/auv2_test/air", 5)
    pressure = [node.create_publisher(SensorBaro, f"/auv2_test/baro{i}", 5) for i in range(2)]
    try:
        tick_ns = time.monotonic_ns if simulate_time else time.time_ns
        start = tick_ns() // 1000
        if simulate_time:
            from rosgraph_msgs.msg import Clock
            clock_pub = node.create_publisher(Clock, "/clock", 1)
        previous = start
        k = 0
        while rclpy.ok():
            # 用源时刻生成 200 Hz 完整积分，调度迟到不会改变仿真的物理间隔。
            stamp = start + 5000 * k
            while (delay := stamp - tick_ns() // 1000) > 0:
                time.sleep(delay / 1e6)
            current = tick_ns() // 1000
            if current - previous > 20000 or current < previous:
                print(f"k={k} us={current} source_lag={current-stamp} wall_step={current-previous}", flush=True)
            previous = current
            if simulate_time:
                # 独立仿真时间排除 WSL 墙钟跳变。预留 20 ms 模拟通信延迟，
                # 不要求 /clock 和各传感器跨话题严格按序到达。
                clock = Clock()
                sec, us = divmod(stamp + 20000, 1000000)
                clock.clock.sec, clock.clock.nanosec = sec, us * 1000
                clock_pub.publish(clock)
            if k % 40 == 0:
                # 先给足上锁静止对齐时间，再定期切换状态。仅供估计器跨状态测试。
                armed = k % 6000 >= 3000
                state.publish(VehicleStatus(timestamp=stamp, arming_state=(
                    VehicleStatus.ARMING_STATE_ARMED if armed else VehicleStatus.ARMING_STATE_DISARMED)))
            if k % 20 == 0:
                air.publish(VehicleAirData(timestamp=stamp, timestamp_sample=stamp, baro_device_id=4028193))
            z = SensorCombined(timestamp=stamp, gyro_integral_dt=5000, accelerometer_integral_dt=5000)
            z.accelerometer_m_s2[2] = -9.81
            imu.publish(z)
            if k % 10 == 0:
                for i, device in enumerate((4028193, 5142033)):
                    # 模拟水深 0.10 m。让外压比发布时刻早 8860 微秒，覆盖迟到融合。
                    sample = SensorBaro(timestamp=stamp, timestamp_sample=stamp - i * 8860,
                                        device_id=device, pressure=102281. if i else 101000.,
                                        temperature=22.)
                    if hasattr(sample, "is_external"):
                        sample.is_external = bool(i)
                    pressure[i].publish(sample)
            k += 1
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    run()
