# 主机侧自检 —— 不上板验证纯逻辑 (运动学符号 / 入库几何 / 任务状态机)
#
# 用法:  cd test && make && make run
#
# 这个目录 *不参与* AURIX 固件编译:
#   .cproject 的 sourcePath entry 的 excluding 属性里第一项就是 "test"。
#   工程是"整个工作区根目录 + 排除列表"收源文件的, 不排除的话这里的三个
#   main() 会被编进固件, 直接链接失败。
#   => 如果你重命名或移动了这个目录, 必须同步改 .cproject 的排除列表。

CC      := gcc
CFLAGS  := -std=c99 -O0 -g -Wall -Wextra -Wno-unknown-pragmas
CTRL    := ../code/control
INC     := -I$(CTRL) -I../code/protocol -I../code/location -I../code/location/ekf_for_mcu -Istub
LDLIBS  := -lm

# control_user.h 会拉进 ins_middleware.h 和 zf_driver_*.h。前者是纯头文件可以直接用,
# 后者需要桩 —— stub/ 里放的是最小声明, 只为让类型检查通过, 不参与链接。
PURE    := $(CTRL)/control_park.c $(CTRL)/control_path.c $(CTRL)/control_bicycle.c

all: t_bicycle t_park t_mission

t_bicycle: test_bicycle_roundtrip.c $(CTRL)/control_bicycle.c
	$(CC) $(CFLAGS) -I$(CTRL) $^ $(LDLIBS) -o $@

t_park: test_park_geometry.c $(PURE)
	$(CC) $(CFLAGS) -I$(CTRL) $^ $(LDLIBS) -o $@

t_mission: test_mission.c chassis_stub.c $(CTRL)/control_mission.c $(PURE)
	$(CC) $(CFLAGS) $(INC) $^ $(LDLIBS) -o $@

run: all
	@echo "=== 1/3  逆解/正解 omega 符号自洽 ==="       && ./t_bicycle | tail -3
	@echo "=== 2/3  倒车入库几何 + 闭环仿真 ==="        && ./t_park    | tail -3
	@echo "=== 3/3  任务状态机 + ABORT 条件 ==="        && ./t_mission | tail -3

clean:
	rm -f t_bicycle t_park t_mission

.PHONY: all run clean
