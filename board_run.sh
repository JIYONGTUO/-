#!/bin/sh
# 整合版板端一键加载驱动并运行（在 Xshell 串口执行）
# 注意：运行期间不要按 Ctrl+C（断开 TCP 平台即离线）

echo "=== 1. 停止旧程序 ==="
killall car_terminal 2>/dev/null
killall safety_monitor_baseline 2>/dev/null
killall safety_monitor 2>/dev/null

echo "=== 2. 加载外设驱动 ==="
DRV_DIR=""
for d in /team/drivers /arduino_drivers /drivers; do
    if [ -f "$d/fs6818_led.ko" ]; then DRV_DIR="$d"; break; fi
done
if [ -z "$DRV_DIR" ]; then
    echo "[板端] 未找到驱动目录，请先在 Ubuntu 执行 build_deploy.sh"
else
    echo "[板端] 驱动目录: $DRV_DIR"
    cd "$DRV_DIR"
    insmod fs6818_led.ko 2>/dev/null
    insmod beep_driver.ko 2>/dev/null
    insmod dc_motor_driver.ko 2>/dev/null
    insmod adc_driver.ko 2>/dev/null
    insmod key-zlg72128.ko 2>/dev/null
fi
mknod /dev/led c 500 0 2>/dev/null
chmod 666 /dev/led
dmesg -n 3

echo "=== 3. 检查关键设备节点 ==="
ls -l /dev/ttyUSB* /dev/zlg72128-0 /dev/led /dev/beep /dev/dc_motor /dev/adc 2>&1
ip -4 addr show usb0

echo "=== 4. 运行整合版终端 ==="
if [ "$1" = "local" ]; then
    echo "[板端] local 模式：内置 C 模拟平台（本机回环 127.0.0.1:15343），在 cmd> 用 sim 命令下发"
    /team/safety_monitor 127.0.0.1 15343 local
else
    echo "[板端] 真实平台模式：120.27.12.200:15343"
    /team/safety_monitor 120.27.12.200 15343
fi
