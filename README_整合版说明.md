# 勘探现场安全监控终端（整合版）使用说明

> 版本：V2.0-整合版　更新日期：2026-12-28
> 适用硬件：FS6818M4 开发板（Linux 3.4.39）+ Arduino 传感器/执行器板 + Quectel EC20 4G 模块
> 开发环境：Windows 主机 + VMware Ubuntu 18.04（仅需一次交叉编译 / NFS 根文件系统）+ Xshell 串口终端
> 平台地址：`120.27.12.200:15343`；本地联调已内置 C 模拟平台（`local` 模式，无需 Python/虚拟机）

---

## 1. 功能概览

- 传感器采集：火焰、可燃气体、酒精、光照（ADC）与 LM75A 温度（I2C）；
- 报警判定与本地联动：报警时蜂鸣器响、风扇转、状态灯按报警时序闪烁；解除后自动恢复；
- 1 秒周期报警状态机 + `0x0200` 位置报警上报（正常每 10 秒一包，报警或状态变化立即上报）；
- 4G 联网（EC20，`quectel-CM` 拨号）与平台 TCP 长连接、断网重连、30 秒心跳 `0x0002`；
- 平台下行指令解析与应答：`0x8811`~`0x8819`、`0x8001`；
- 报警电话：平台下发 `0x8813` 号码，报警触发时 `ATD<号码>;` 拨出，报警解除时 `ATH` 挂断；
- GPS：EC20 GNSS（NMEA 从 `/dev/ttyUSB1` 读取，AT 口 `/dev/ttyUSB2` 发 `AT+QGPS=1`），解析 GGA/GSV/RMC；
- 运行状态指示灯（RGB，`/dev/led`）四种时序；
- 本地人机交互：ZLG72128 矩阵键盘 `*`/`#` 翻页 + 8 位数码管；
- 命令行（Xshell `cmd>` 为唯一主控入口）：`help`/`?`、`info`、`gps`、`uppath [坐标文件名]`、`sim <子命令>`、`log on|off`、`quit`/`exit`；
- 控制台默认不刷屏：GPS 明细/周期上报只在命令 `gps`/`info` 或状态变化时输出；启动时关闭内核 printk 控制台输出（屏蔽 `cadc's irq(73)`）；
- 内置模拟平台（C 实现，`src/sim_platform.c`，`local` 模式）：原 `mock_platform.py` 全部下行指令改为 `sim ...` 命令；
- 历史路径回放：`uppath` 读取预置坐标文本，按 `0x0200` 序列发送到平台。

---

## 2. 目录结构

```text
safety_monitor_integrated/
├── Makefile                 # 交叉编译 / 本机语法验证
├── build_deploy.sh          # Ubuntu 端同步源码 + 编译 + 部署到 NFS 根文件系统
├── board_run.sh             # 板端加载驱动并启动程序（连真实平台）
├── README_整合版说明.md       # 本说明
├── data/
│   ├── museum_mid.txt                # 默认历史路径：museum_to_cugb.txt 中间 20 点（日期 261230 08:30~08:34）
│   ├── museum_to_cugb.txt            # 预置历史路径 1（博物馆→地大方向，62 点，约 26.3 km）
│   ├── tv_to_museum.txt              # 新增：石家庄广播电视台→河北地质大学地球科学博物馆（新校区），101 点，约 22.6 km，车行路线
│   ├── park_to_hgu.txt               # 新增：石家庄世纪公园→河北地质大学（新校区），87 点，约 21.2 km，车行路线
│   ├── exploration_route_roundtrip.txt  # 新增历史路径 2（勘探现场—营地环线，62 点，约 10.4 km）
│   └── exploration_route_sample.txt  # 样例（与 museum_to_cugb.txt 相同）
├── drivers/                 # 板端驱动 .ko
│   ├── fs6818_led.ko        # RGB 状态灯（/dev/led，主设备号 500）
│   ├── beep_driver.ko       # 蜂鸣器（/dev/beep）
│   ├── dc_motor_driver.ko   # 风扇（/dev/dc_motor，L9110）
│   ├── adc_driver.ko        # ADC（/dev/adc）
│   └── key-zlg72128.ko      # 矩阵键盘（i2cKEY）+ 数码管（/dev/zlg72128-0）
├── include/
│   ├── common.h             # 协议常量、报警标志/状态位、终端号
│   ├── sensor.h             # 传感器数据结构与接口
│   ├── alarm.h              # 报警状态机与下行处理
│   ├── output.h             # 蜂鸣器/风扇输出
│   ├── led_status.h         # 状态灯四种模式
│   ├── hmi.h                # 键盘数码管
│   ├── net.h                # 4G 网络、AT 与报警拨号
│   ├── proto.h              # 7E 帧编解码
│   ├── gps_task.h           # GPS 解析线程
│   ├── cmd.h                # 命令行接口
│   └── sim_platform.h       # 内置模拟平台（C）
├── src/
│   ├── main.c               # 唯一 main 入口；线程创建、关内核刷屏、启动流程、状态灯模式
│   ├── net.c                # quectel-CM、TCP、心跳/重连、下行帧、ATD/ATH；local 模式跳过 4G 网卡检查
│   ├── alarm.c              # 报警判定（火焰/气体/酒精/光照/温度/作业状态）、拨号/挂断触发、下行分发
│   ├── alarm_output.c       # 蜂鸣器与风扇控制（风扇走 L9110，失败回退 /dev/relay）
│   ├── led_status.c         # 状态灯四种闪烁时序（10ms 切片、可打断、无累计漂移）
│   ├── sensor.c             # ADC 四路 + LM75A 采集
│   ├── gps_task.c           # NMEA 解析、写入传感器快照；缓存定位明细，gps 命令按需打印
│   ├── hmi.c                # 键盘翻页/自动轮播、数码管显示
│   ├── protocol.c           # 0x0200 / 0x0001 / 0x0019 / 0x0002 组帧与解析
│   ├── sim_platform.c       # 内置模拟平台（C，替代原 mock_platform.py）
│   └── cmd.c                # help/info/gps/uppath/sim/log/quit + notify_log
```

---

## 3. 线程模型

| 线程 | 入口 | 职责 |
|---|---|---|
| 主线程 | `cmd_loop()` (`main.c`) | 读 stdin 命令行（help/info/gps/uppath/sim/log/quit） |
| led | `status_led_thread()` | 按当前模式循环输出状态灯时序 |
| hmi | `hmi_key_scan_thread()` | 扫描键盘事件、刷新数码管、10s 无按键自动轮播 |
| gps | `gps_thread()` | 打开 GNSS、读 `/dev/ttyUSB1` NMEA、解析并更新快照 |
| net | `net_thread()` | `quectel-CM` 建链、连接平台、收包拆帧、30s 心跳、断线重连 |
| app | `thread_app()` | 1s 采集→报警判定→联动→`0x0200` 上报→状态灯模式切换 |
| 上传 | `upload_thread_main()`（按需） | `uppath` 逐行发历史路径，期间暂停周期上报 |

终端号默认 `091111222200`；按 V2.1 文档末字节需要 `091111222201` 时编译加 `-DUSE_TERMINAL_201`。

---

## 4. 硬件、设备节点与驱动

| 设备 | 驱动/接口 | 节点与说明 |
|---|---|---|
| RGB 状态灯 | `fs6818_led.ko` | `/dev/led`（主设备号 500，启动后 `mknod /dev/led c 500 0`），绿/蓝映射已在驱动侧修正 |
| 蜂鸣器 | `beep_driver.ko` | `/dev/beep`，拨码 D15 ON，GPIOC29 |
| 风扇 | `dc_motor_driver.ko` | `/dev/dc_motor`（L9110，速率 200、方向 1），拨码 D12/D13 ON；失败时回退 `/dev/relay` |
| ADC | `adc_driver.ko` | `/dev/adc`，ioctl 选通道后 read；火焰 AD3=ch6、气体 AD4=ch5、酒精 AD1=ch7、光照 AD2=ch6（与火焰共用通道，靠拨码区分） |
| 温度 LM75A | 内核 I2C | `/dev/i2c-2`，地址 `0x4f`，SW8=A8/A9 |
| 矩阵键盘/数码管 | `key-zlg72128.ko` | 键盘 `i2cKEY` → `/dev/input/eventX`；数码管 `/dev/zlg72128-0`，SW8=A8/A9 |
| EC20 AT 口 | USB 串口 | `/dev/ttyUSB2`，115200 8N1 |
| EC20 NMEA 口 | USB 串口 | `/dev/ttyUSB1`，115200 8N1 |
| 4G 数据网卡 | `quectel-CM` | `/app/quectel-CM`，网卡 `usb0` 或 `wwan0` |

> 4G 模块改用 OTG 接开发板后，`ls -l /dev/ttyUSB*` 应看到 `ttyUSB0~3`；若编号变化需改 `src/net.c` 的 `AT_PORT` 与 `src/gps_task.c` 的 `GPS_DEV`。

---

## 5. 报警判定、联动与状态灯

### 5.1 判定阈值（`alarm.c`）

| 项 | 判据 |
|---|---|
| 酒精 | 电压 `>= 1.50 V` |
| 光照异常 | `光照 > 0` 且（`<= 0.25 V` 或 `>= 1.20 V`） |
| 温度异常 | `温度 > 0` 且（`<= 10.0 ℃` 或 `>= 32.0 ℃`），默认阈值上下限 `3200 / 1000`（1/100℃） |
| 疲劳/野外超时 | 平台 `0x8818` 下发作作业状态（`1`=疲劳，`2`=野外超时） |
| 火焰 / 可燃气体 | 电压 `>= 1.50 V`（已按需求恢复报警判定） |

- 所有报警项 2 秒防抖（`CONFIRM_TICKS=2`）；
- 报警激活：蜂鸣器响、风扇开（平台 `0x8812` 下发关风扇后保持手动关闭，新报警会清除该标记）；
- 解除：蜂鸣器停、风扇关。

### 5.2 运行状态指示灯（`led_status.c`，单位 ms）

| 模式 | 时序 |
|---|---|
| ① 启动 | 绿 200 → 灭 300 |
| ② 正常 | 绿 200 → 灭 1000 |
| ③ 报警（网络与 GPS 正常） | 红100/灭50 → 红100/灭50 → 绿100/灭50 → 绿100/灭50 → 蓝100/灭50 → 蓝100/灭50 → 灭350 |
| ④ 报警且无网络或 GPS 采集不到 | 红300/灭200 → 绿300/灭200 → 蓝300/灭200 |

主流程（`main.c`）：开机先设启动模式；`app` 线程首轮后按 `alarm_active` 切模式——报警且 `net_ok && gps_ok` 用③，否则用④；无报警用②。模式切换立即打断当前时序并从头开始。

### 5.3 键盘/数码管（`hmi.c`）

- 数字键直接选择项：`1`=01 火焰、`2`=02 可燃气体、`3`=03 酒精、`4`=04 光照、`5`=05 温度、`6`=06 GPS、`7`=07 网络、`8`=08 风扇、`9`=09 蜂鸣器、`0`=10 报警（键码 0xf7/0xfb/0xfd/0x14/0x13/0x12/0x0c/0x0b/0x0a/0x03）；
- `*`（键码 0x04）前翻、`#`（键码 0x02）后翻仍保留；数码管显示 8 位 `项目编号-数值`，控制台打印中文类型和完整值；
- 启动显示第 01 项；10 秒无按键进入自动轮播，每项 3 秒，轮播时控制台静默；任意键退出轮播并重新计时。

---

## 6. 协议与命令行

### 6.1 帧格式（`protocol.c` / `proto.h`）

`7E | 消息头 22B | 消息体 n | 校验 1B | 7E`，大端；校验为从消息 ID 起逐字节异或；`7E→7D 02`、`7D→7D 01` 转义。
消息头：消息ID(2) + 消息体属性(2) + 终端手机号 BCD(6) + 终端 ID BCD(6) + 流水号(2) + 封装项(4)。

- 上行：`0x0200` 位置报警汇报（28B 基本信息 + 附加项 `0x01` 里程、`0xE1` 样品箱温度）、`0x0001` 终端通用应答、`0x0019` 温度阈值设置应答、`0x0002` 心跳；
- 下行：`0x8001` 平台通用应答、`0x8811` 样品箱门开报警、`0x8812` 风扇开关、`0x8813` 电话号码（12B ASCII）、`0x8816` 准入认证应答、`0x8817` 解锁/锁车、`0x8818` 疲劳/超时作业状态、`0x8819` 温度阈值（上限/下限 WORD，1/100℃ 补码）。
- 真实平台实测下行 `0x8811~0x8819` 为**无校验帧**（`7E | 22B头 | body | 7E`，无 XOR、无转义），`protocol.c` 用 `proto_parse_frame_nock()` 兜底解析；其中页面“关闭风扇”按钮下发的 `0x8812` body=`0x01` 表示**关风扇**（与文档样例 1=开/0=关相反），代码按“无校验帧 1=关 0=开、标准带校验帧 1=开 0=关”分别处理。
- `0x8818` 作业状态只认文档定义的 `0=解除 / 1=疲劳驾驶 / 2=野外超时作业`；实测平台会发 `16/30/5` 等非文档值，一律按解除处理并打印原始值，避免误触发持续报警；
- `0x8813` 只接受 ASCII 数字号码，非数字数据忽略并打印原值 HEX（应答结果=1），防止拨出乱码号码；`0x8811` 平台会周期重发，仅在状态变化时打印；
- 报警触发时额外打印 `[报警源]` 一行（火焰/气体/酒精/光照/温度电压与作业状态及是否超限），便于排查报警原因；`log on` 时收帧会附加 `[NET] recv body` 十六进制转储。

### 6.2 报警电话

- 平台 `0x8813` 下发 12B ASCII 号码（不足补 `00`），程序存入 `g_phone[13]` 并应答；
- 代码内置默认报警电话 `DEFAULT_ALARM_PHONE = "17798056168"`（`alarm.c`），启动即生效，平台未配置或下发乱码时也能拨号；运行时收到合法 `0x8813`（纯数字）会用平台号码覆盖；也支持 `sim phone <号码>` 本地修改；
- `app` 线程检测到报警激活且号码非空且未在拨号中 → `net.c:371` 打开 `/dev/ttyUSB2` 发 `ATD<号码>;\r`；
- 报警解除且此前处于拨号状态 → `hangup_phone()` 发 `ATH`；
- 已上板实测通过：移动卡（VoLTE）下平台下发 `17798056168` 并触发温度报警，手机成功振铃/接听（主叫显示 195 开头），解除报警后 `ATH` 挂断。

**EC20 模块配置要点（重要）**
1. 必须保持 `AT+COLP=0`（默认值）。实测该固件若打开 `AT+COLP=1`，`ATD` 会返回 OK 但不真正发起呼叫且无 URC；代码中未设置 COLP，不要额外改它。
2. 模块为中国移动/联通等需要 VoLTE 的卡时：`AT+QMBNCFG="AutoSel",1`（INSERT 卡后自动选中对应 MBN，如 `Volte_OpenMkt-Commercial-CMCC`）、`AT+QCFG="ims",1`（查询 `AT+QCFG="ims"` 应为 `"ims",1,...`），必要时 `AT+CFUN=1,1` 重启。当前模块已开启 `ims=1` 且处于移动卡配置。
3. 本批次 EC20 固件为 `EC20CEFILGR06A09M1G`（R06 基线），**不含中国电信 VoLTE 的 MBN**，插电信卡只能上网不能语音（IMS 始终 `1,0`、`ATD` 失败，`CEER 0,29`）；R06 不能跨基线升 R08，电信卡语音需换 R08 基线模块（如 `EC20CEFAGR08A03M4G` 或支持电信 VoLTE 的模组）。
4. 模块在 PC 上验证 AT 指令时使用串口工具（115200 8N1、回车换行结尾），注意不要长时间留存 `AT+COLP=1` 等非默认配置。

### 6.3 命令行与 uppath

```text
help / ?              显示帮助
info                  查看传感器、报警、风扇、蜂鸣器、状态灯、报警电话、作业状态
gps                   查看当前 GPS 定位明细（不再每秒刷屏）
uppath [文件名]        上传历史路径（缺省 museum_mid.txt）
uppath exploration_route_roundtrip.txt
sim door_on|door_off  0x8811 样品箱门开报警 / 解除（local 模式）
sim fan_on|fan_off    0x8812 风扇开 / 关（local 模式）
sim phone <号码>       0x8813 报警电话 12B ASCII（local 模式）
sim temp <上限> <下限> 0x8819 温度阈值，单位 0.01℃（local 模式）
sim work <0|1|2>      0x8818 作业状态 0=解除 1=疲劳 2=野外超时（local 模式）
log on / log off      显示/关闭收帧、平台应答、AT 回显、模拟平台回收日志
quit / exit           退出
```

- 文件查找顺序：程序目录（板端 `/team/`）→ 当前目录；支持绝对/相对路径；
- 文本格式（UTF-8，空白分隔，首行可为表头自动跳过）：
  `日期(YYMMDD) 时间(hhmmss 北京) 经度 纬度 高程(m) 速度(km/h) 航向(°) 卫星数 累计里程(km)`
- 每行组装一帧 `0x0200`，每 50ms 发一条；文件中的北京时间由 `protocol.c` 减 8 小时转 UTC 编码；`uppath` 进行期间暂停周期 `0x0200` 上报，避免打断轨迹；
- 预置数据：
  - `museum_mid.txt`（**默认**，`uppath` 不带参数时上传）：截取 `museum_to_cugb.txt` 中间 20 点，日期时间改为 `261230 08:30:00`~`08:34:45`（每 15 秒一点，方便当天在平台“近1h/近24h”里看到），累计里程 6.71→18.15 km；
  - `museum_to_cugb.txt`：完整 62 点，`261212 13:12:11`~`13:27:26`，累计约 26.30 km；
  - `exploration_route_roundtrip.txt`：62 点，`261228 09:00:00`~`09:15:15`，环线，累计约 10.40 km。
  - `tv_to_museum.txt`：石家庄广播电视台（裕华区槐安东路111号）→河北地质大学地球科学博物馆（藁城区河北大道601号新校区），OSRM 车行路线，101 点每 15 秒一点，约 22.58 km，生成时日期 261230、时间 08:23:00~08:48:00。
  - `park_to_hgu.txt`：石家庄世纪公园（槐安东路北侧）→河北地质大学新校区，OSRM 车行路线，87 点每 15 秒一点，约 21.20 km，日期 261230、时间 08:40:00~09:01:30。
- 自定义坐标可从百度地图经纬度拾取或 91卫图/图新地图绘制路径导出后，按上述 9 列整理成 txt 放入 `/team/`。

---

## 7. 编译、部署与运行

### 7.1 Ubuntu 虚拟机（交叉编译 + 部署）

```bash
# 先把本工程放到 VMware 共享目录 D:\share\safety_monitor_integrated
# （Windows 端运行 部署整合工程.ps1 可复制）
bash ~/workdir/safety_monitor_integrated/build_deploy.sh
```

脚本会：同步 `/mnt/hgfs/share/safety_monitor_integrated` → `~/workdir/...`，`make clean && make CROSS_COMPILE=arm-none-linux-gnueabi-`，拷贝到 `/source/rootfs/team/`：

- `safety_monitor`、`board_run.sh`、`data/*.txt`（含新路线）、`drivers/*.ko`
- 并 `chmod 755`、`md5sum` 校验。

仅本机语法验证可直接 `make`。

### 7.2 板端运行

```sh
chmod 755 /team/safety_monitor /team/board_run.sh   # 若从 Windows 拷贝丢了执行权限
sh /team/board_run.sh          # 真实平台：加载驱动、dmesg -n 3、运行 safety_monitor 120.27.12.200 15343
sh /team/board_run.sh local    # 本地验收：无需虚拟机/Python，内置 C 模拟平台 127.0.0.1:15343
```

`local` 模式下程序自行监听 127.0.0.1:15343 并回环接入，Xshell `cmd>` 即唯一主控入口：

```text
cmd> sim phone 17798056168
[模拟平台] 已下发 0x8813 报警电话: 17798056168
cmd> sim temp 1500 1000
[模拟平台] 已下发 0x8819 温度阈值: 上限=15.00℃ 下限=10.00℃
[state] 0x8819 温度阈值: 上限 15.00℃ 下限 10.00℃ -> 成功
[报警] 触发，报警标志=0x00218000，风扇=开，蜂鸣器=响
[NET] 发出报警拨号: ATD17798056168;
cmd> sim temp 3200 1000
[报警] 解除，... / [NET] 报警解除，已挂断 ATH
```

手动指定参数也可：`/team/safety_monitor [IP] [端口] [nodial|local]`；`nodial` 表示由外部会话前台运行 quectel-CM。

**多实例自动清理**：程序启动时与 `quit`/`exit` 退出时都会扫描 `/proc/*/fd`，结束占用 `/dev/adc`、`/dev/beep`、`/dev/dc_motor`、`/dev/relay`、`/dev/led`、`/dev/zlg72128-0` 的残留实例（日志 `[清理] ...`），避免多实例导致 `Device or resource busy`。若占用者是 PID 1 会打印警告并提示重启板子。

### 7.3 内置模拟平台（C 实现，`src/sim_platform.c`，`local` 模式）

原 `tools/mock_platform.py` 已移除，全部能力迁入主程序，在 Xshell `cmd>` 输入 `sim ...` 即可（不再需要 Ubuntu 终端或 `mock> ` 窗口）。`sim` 后回车可查看子命令帮助；`log on` 可看到模拟平台回收到的 `0x0200`/应答帧。

典型报警拨号验证（`local` 模式）：

1. 板端 `sh /team/board_run.sh local`，出现 `[SIM] 内置模拟平台已启动`、`[NET] connected to platform 127.0.0.1:15343`、`[模拟平台] 终端已接入`；
2. `sim phone 17798056168` → `[state] 0x8813 报警电话: 17798056168`；
3. `sim temp 1500 1000` → 约 2 秒后 `[报警] 触发`、`[NET] 发出报警拨号: ATD17798056168;`，目标手机振铃；
4. `sim temp 3200 1000` → `[报警] 解除`、`[NET] 报警解除，已挂断 ATH`。

---

## 8. 常见问题

| 现象 | 原因/处理 |
|---|---|
| 串口刷 `Failed to request cadc's irq(73)` | 内核 ADC/触摸驱动中断申请失败重试，非本程序输出；程序启动时自动写 `/proc/sys/kernel/printk` 为 `3 4 1 7` 屏蔽，`board_run.sh` 也已改为 `dmesg -n 3` |
| `./safety_monitor: Permission denied` | 拷贝丢执行权限，`chmod 755 /team/safety_monitor /team/board_run.sh` |
| `[NET] connect failed` | `local` 模式不会出现（回环自连）；真实平台模式检查 4G/网络；`log on` 可看详细连接日志 |
| `sim` 提示“终端尚未接入内置模拟平台” | 未用 `local` 模式启动；执行 `sh /team/board_run.sh local` 或 `/team/safety_monitor 127.0.0.1 15343 local` |
| `ATD` 返回 OK 但手机不振铃 | 检查 `AT+COLP` 必须为 0、`AT+QCFG="ims"` 是否已启用且注册、SIM 是否支持 VoLTE；电信卡需 R08 固件模块；`log on` 可看 AT 回显 |
| `uppath` 提示打开文件失败 | 确认文件在 `/team/`（程序目录）或使用绝对路径；确认已执行 `build_deploy.sh` 或手工拷贝 |
| 控制台没有上报日志 | 默认静默（不再每 10s 打印 `[MAIN] 上报位置`），用 `info`/`gps` 查看状态，或 `log on` 打开调试日志 |
| 数码管/键盘不可用 | 确认已加载 `key-zlg72128.ko`、SW8=A8/A9，无 `zlg7290.ko` 残留 |
| 状态灯不亮 | 确认 `/dev/led` 存在（`mknod /dev/led c 500 0`）与 `fs6818_led.ko` 已加载，`info` 查看当前模式 |
| 温度阈值/报警不触发 | 默认上限 32℃、下限 10℃；可用 `sim temp <上限x100> <下限x100>` 调整；注意 2 秒防抖 |
| 平台显示“离线/最后心跳”停住，板端 `info` 却显示在线 | 4G NAT 断链后 TCP 半开，`send()` 仍成功。代码已加短 keepalive（10s 空闲/5s×3 次）+ `TCP_USER_TIMEOUT=30s`，并做应用层判活：真实平台模式连续 90s 收不到任何下行（0x8001 应答等）就主动断开重连，日志打印 `[NET] 超过 90 秒未收到平台任何数据...`；`info` 显示“最后收到平台数据 N 秒前”可判断平台是否仍在回包 |

---

## 9. 已上板验证记录摘要（2026-12-26 ~ 12-28）

- 离线采集、报警联动、RGB 状态灯、ZLG72128 键盘数码管：通过；
- 4G 联网 + 平台 TCP 上报（`0x0200`）、心跳、重连：通过；
- 报警拨号链路：移动卡 VoLTE 下 `phone 17798056168` + `temp 1500 1000` 触发拨号，手机成功振铃/接通，`ATH` 挂断通过；
- `uppath` 历史路径回放：实现并部署 62 点样例路线；新增环线数据 `exploration_route_roundtrip.txt`（62 点，10.40 km）用于对比展示；
- 最终验收版改造：`cmd>` 唯一主控入口、去除周期刷屏与内核 irq 噪声、火焰/气体报警判定恢复、0x8818 作业状态可下发、Python 模拟平台改为 C 内置（`local` 模式）；
- 说明：EC20 R06 固件不支持电信卡 VoLTE 语音（数据正常），需移动/联通 VoLTE 或换 R08 模块。
