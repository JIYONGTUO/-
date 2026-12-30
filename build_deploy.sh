#!/bin/bash
# 整合版一键交叉编译 + 部署到 NFS 根文件系统（在 Ubuntu 执行）
set -e
export PATH=/usr/local/toolchain/toolchain-4.5.1/bin:$PATH

SRC="$HOME/workdir/safety_monitor_integrated"
SHARE="/mnt/hgfs/share/safety_monitor_integrated"
if [ -d "$SHARE" ]; then
    echo "=== 同步 Windows 共享目录最新源码 ==="
    mkdir -p "$SRC"
    cp -a "$SHARE/." "$SRC/"
fi
if [ ! -d "$SRC" ]; then
    echo "未找到 $SRC，请先从 /mnt/hgfs/share/safety_monitor_integrated 复制："
    echo "  cp -a /mnt/hgfs/share/safety_monitor_integrated ~/workdir/"
    exit 1
fi

cd "$SRC"
make clean
make CROSS_COMPILE=arm-none-linux-gnueabi-
file safety_monitor

mkdir -p /source/rootfs/team
cp safety_monitor /source/rootfs/team/safety_monitor
cp data/*.txt /source/rootfs/team/
cp board_run.sh /source/rootfs/team/board_run.sh
mkdir -p /source/rootfs/team/drivers
cp drivers/*.ko /source/rootfs/team/drivers/
chmod 755 /source/rootfs/team/safety_monitor /source/rootfs/team/board_run.sh

echo "=== 部署校验 ==="
md5sum safety_monitor /source/rootfs/team/safety_monitor
ls -l /source/rootfs/team/safety_monitor /source/rootfs/team/board_run.sh /source/rootfs/team/*.txt
ls -l /source/rootfs/team/drivers/
echo "完成：板端运行 /team/board_run.sh（内部调用 /team/safety_monitor 120.27.12.200 15343）"
