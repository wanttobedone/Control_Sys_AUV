#!/bin/bash
# 由 auv2@.service 分别启动。估计与串口共享同一实例，回显和动力各自独立。
# 退出码 78 表示参数表缺失或有误，或者没装实桨版。重启解决不了，systemd 不再重试。
set -e
cd /home/nvidia/Desktop/main/Control_Sys_AUV/ROV_Control
role=${1:-}
# 直接读取本次检出的映射。不能回退到旧的 /etc 文件或上一次编译安装的副本。
config="$PWD/src/rov_bringup/config/auv2_output.yaml"
case "$role" in
  estimate|gateway) ;;
  output)
    if [[ ! -s "$config" || ! -r "$config" ]]; then
      echo "找不到参数表 $config，动力服务没有启动。" >&2
      exit 78
    fi ;;
  *) echo "仅支持 estimate、gateway、output 三个实例。" >&2; exit 78 ;;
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

if [[ "$role" == gateway ]]; then
  exec ros2 launch rov_bringup auv2_gateway.launch
fi

# 默认构建不带实桨程序。不运行 dry 冒充待命，不从普通回显读取执行指令。
if ! prefix=$(ros2 pkg prefix rov_auv2_output); then
  echo "未安装 rov_auv2_output，动力服务保持关闭。" >&2
  exit 78
fi
program="$prefix/lib/rov_auv2_output/auv2_output_px4"
profile="$prefix/share/rov_auv2_output/output_profile"
# 旧构建的可执行文件可能残留。禁止仅凭文件存在就开启待命。
if [[ ! -x "$program" || ! -r "$profile" ]] || [[ "$(<"$profile")" != "AUV2/3 live" ]]; then
  echo "本次安装未启用 AUV2/3 实桨程序，动力服务保持关闭。" >&2
  exit 78
fi
echo "AUV2 output 读取 $config"
exec "$program" --ros-args --params-file "$config"
