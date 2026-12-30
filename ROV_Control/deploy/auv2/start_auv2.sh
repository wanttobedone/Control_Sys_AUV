#!/bin/bash
# 由 auv2@.service 分别启动 estimate 和 gateway。串口 Agent 在 estimate 里，艇况、回显、动力和相机在 gateway 里。
# 退出码 78 表示实例名不对。重启解决不了，systemd 不再重试。
set -e
cd /home/nvidia/Desktop/main/Control_Sys_AUV/ROV_Control
role=${1:-}
case "$role" in
  estimate|gateway) ;;
  *) echo "只有 estimate 和 gateway 两项，动力已经在 gateway 里。" >&2; exit 78 ;;
esac

source /opt/ros/jazzy/setup.bash
source /home/nvidia/auv2_deps/px4_ws_672f8660e0/install/local_setup.bash
source install/local_setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp FASTDDS_BUILTIN_TRANSPORTS=SHM

# Fast DDS 仅用本机共享内存。若 Wi-Fi 比有线网口晚获取地址，先后启动的进程
# 可能认不出彼此。每秒比较一次非回环 IPv4 地址集合，连续 10 个间隔一致才放行。
# 只查本机，不等笔记本上线。不在运行中因地址变化自动重启或接管。
echo "AUV2 $role 等待本机 192.168.58.2 和非回环 IPv4 地址稳定 10 秒"
previous=""
stable=0
while true; do
  addresses=$(ip -o -4 addr show | awk '$3 == "inet" && $4 !~ /^127\./ {split($4, ip, "/"); print ip[1]}' | LC_ALL=C sort -u)
  if [[ "$addresses" == "$previous" ]] && grep -Fxq '192.168.58.2' <<< "$addresses"; then
    stable=$((stable + 1))
    if (( stable >= 10 )); then break; fi
  else
    stable=0
  fi
  previous=$addresses
  sleep 1
done
if [[ "$role" == estimate ]]; then
  # 只让这一项打开 TELEM2。若能看到旧的手动启动进程，等它释放串口。
  # fuser 受当前用户权限限制，部署前还须核对没有其他账户在使用该设备。
  until [[ -r /dev/ttyTHS1 && -w /dev/ttyTHS1 ]]; do sleep 2; done
  if command -v fuser >/dev/null && fuser -s /dev/ttyTHS1; then
    echo "TELEM2 已占用，等待原进程释放串口。" >&2
    while fuser -s /dev/ttyTHS1; do sleep 2; done
  fi
  exec ros2 launch rov_bringup auv2_estimate.launch
fi
exec ros2 launch rov_bringup auv2_gateway.launch
