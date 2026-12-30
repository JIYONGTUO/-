# 勘探现场安全监控终端 —— 整合版 Makefile
#
# Ubuntu 本机语法验证：
#   make
# 交叉编译到 FS6818（ARM）：
#   make CROSS_COMPILE=arm-none-linux-gnueabi-
#   或 make CROSS_COMPILE=arm-linux-
# 如需按 V2.1 文档终端号 091111222201 编译：
#   make CROSS_COMPILE=arm-none-linux-gnueabi- CFLAGS_EXTRA=-DUSE_TERMINAL_201
#
# 部署（NFS）：
#   cp safety_monitor /source/rootfs/team/safety_monitor
#   cp data/museum_to_cugb.txt /source/rootfs/team/
#   chmod 755 /source/rootfs/team/safety_monitor

CROSS_COMPILE ?=
CC      := $(CROSS_COMPILE)gcc
TARGET  ?= safety_monitor
CFLAGS  ?= -Wall -g -O2 -D_DEFAULT_SOURCE -Iinclude $(CFLAGS_EXTRA)
LDFLAGS ?= -lpthread
SRCS    := $(wildcard src/*.c)
OBJS    := $(SRCS:.c=.o)

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(CFLAGS) -o $@ $(OBJS) $(LDFLAGS)

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

clean:
	rm -f $(OBJS) $(TARGET)

.PHONY: all clean
