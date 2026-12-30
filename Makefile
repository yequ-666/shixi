# 课题2：地质样品运输监控终端（code1）
# 交叉编译工具链前缀（完整路径版；可覆盖 CROSS 环境变量）
CROSS ?= /usr/local/toolchain/toolchain-4.5.1/bin/arm-none-linux-gnueabi-

CC      = $(CROSS)gcc
CFLAGS  = -Wall -Wextra -g -O2 -std=gnu99
LDFLAGS = -pthread -lrt

TARGET = sample_transport_terminal
OBJS   = main.o proto.o device.o net.o

all: $(TARGET)

$(TARGET): $(OBJS)
	$(CC) $(CFLAGS) $(OBJS) -o $(TARGET) $(LDFLAGS)

%.o: %.c
	$(CC) $(CFLAGS) -c $< -o $@

# PC 模拟调试（无硬件，Linux 主机）：用本机 gcc 并定义 SIMULATION 宏
sim:
	$(MAKE) clean
	$(MAKE) CROSS= CC=gcc CFLAGS="-Wall -Wextra -g -O2 -std=gnu99 -DSIMULATION"

clean:
	rm -f *.o $(TARGET)

.PHONY: all sim clean