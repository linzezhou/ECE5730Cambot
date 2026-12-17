# foc_control 云台手册（FreeRTOS 版）

两轴云台（pitch + roll），**不用编码器**：两个电机都工作在定电流步进模式（mode 6），用相机 IMU 闭环、底座 IMU 前馈，保持相机水平。
根目录的 `cambot` 固件和本目录的独立调试固件共用云台任务。合板后，车轮与云台在 Core 0 的同一个 FreeRTOS 调度器上运行。合板 USB 控制台用 `g` 查状态，给下表命令加 `g ` 前缀，例如 `g f 10`。云台单独调试时直接发 `f 10`。

> 上电保持静止完成陀螺标定（约 3 s），两轴开机自标定后自动进入 mode 6。释放云台两轴可在合板终端发 `g s`，独立固件发 `s`。命令由自标定结束后启动的驱动任务执行。

---

## 1. 指令速查（小写 = pitch，大写 = roll，每条一行）

| pitch | roll | 作用 | 单位 / 范围 | 默认值 |
|---|---|---|---|---|
| `f <deg>` | `F <deg>` | **定电流步进**（mode 6），相机目标角，0 = 水平。这个轴开机标定没通过时拒绝执行 | pitch ±180，roll ±90 | 0 |
| `d <kp> <ki> <kd>` | `D <kp> <ki> <kd>` | mode 6 的 PID：误差 = 目标 − 相机角，输出电机角指令 | kp：deg/deg，ki：1/s，kd：s | pitch 0、4.5、0；roll 0、2、0.02 |
| `b <kff>` | `B <kff>` | 底座前馈系数：0 关，1 开，−1 = 底座 IMU 方向反了 | — | 1 |
| `h <V>` | `H <V>` | 保持电压（磁场强度），越大越硬、越热 | 0 ~ 3 V | pitch 2.55，roll 2.7 |
| `v <rad/s>` | `V <rad/s>` | 开环转速（mode 1），没有反馈，用来检查电机 / 接线 / 电源 | rad/s | — |
| `p <u> <v> <w>` | `P <u> <v> <w>` | 直接设置三相电压（mode 2） | 0 ~ 6 V | — |
| `s` | | 两轴停止并释放 | — | — |
| `l <0-3>` | | 数据流：0 关、1 pitch、2 roll、3 全部（每轴 1 kHz），一般交给 `serial_log.py` | — | 0 |

命令放进队列，由驱动任务在两次控制计算之间执行。发完命令会立刻打印一次状态；命令不认识、参数不够、或者 `f` 时该轴没标定，会提示 `unknown command / axis not calibrated`。

## 2. 模式（每轴一个 `axis_t.mode`）

| mode | 含义 | 进入方式 |
|---|---|---|
| 0 | 释放（三相都是 HALF_V） | `s`；开机标定失败的轴 |
| 1 | 开环转速：磁场按 `v` 的速度转，电压固定 2.25 V | `v` / `V` |
| 2 | 手动三相电压 | `p` / `P` |
| 6 | 定电流步进 + IMU 闭环 + 底座前馈 | `f` / `F`；开机标定通过后自动进入 |

**mode 6 原理**：固定电压（`h`）把磁场锁在一个电角度，转子像步进电机一样跟着走。相机角 = 电机相对底座的角度 + 底座角，即 cam = m + base；相机角、底座角都是 IMU 的绝对角度（重力基准，带标定和安装偏差），所以目标 0 就是真正的水平。
```
每个 IMU 样本（100 Hz）：cmd = (target − kff × base) + kp × e + ki × ∫e − kd × d(cam)/dt，  e = target − cam
每个驱动周期（1 kHz）：  磁场以最多 120°/s 追向 cmd，电角度 = dir × 7 × 磁场角 + e0，电压 = h
```
- 指令夹在机械范围内（pitch ±180°，roll ±90°，相对底座）。
- **丢步恢复**：磁场角和 IMU 算出的电机角（cam − base）差超过 20° 就算丢步，磁场重新对准转子、积分重新设初值，状态行 `slip` 加 1。**只在底座 IMU 正常时启用**：没有底座 IMU 时电机角只能当成相机角，一倾斜底座就会被误判。

## 3. 开机流程

```
独立调试 main：USB 串口（最多等 5 s）→ 云台引脚自检 → gimbal_start() → USB 任务 → 调度器
合板 main：USB、车轮和底盘任务 → gimbal_start() → 共用 USB 控制台任务 → Core 0 调度器
gimbal_start()：三相 HALF_V → 使能云台 PWM slice → 初始化共享 I2C0 和互斥锁 → 创建云台任务
gim_init 任务：相机 IMU 初始化（陀螺零偏）→ 底座 IMU 初始化 → pitch 开机自标定 → roll 开机自标定
               → 创建 gim_imu / gim_drive → 删除自己
```
**开机自标定**（每轴约 3 s，任何姿势都行）：
1. 在电角度 0 处 0.5 s 内把电压升到 h，转子跳到最近的极位（最多 ±25.7°）
2. 电机角 m0 = cam − base
3. 磁场转 +30° 电角度（约 4.3° 机械角），看相机往哪边转得到方向 dir；被限位挡住（比值 < 0.3）就改转 −30° 再试
4. 算出 e0（电角度 0 对应 m0），再按 120°/s 把相机转到目标（水平）。pitch 先标定：相机垂着（pitch 接近 90°）时 roll 角算不准

打印 `[pitch field] cam … base … | lock m0 … | test step … (ratio …) dir … | e0 …` 和 `turned to … : camera …`。**ratio 应该接近 1**；小于 0.3 说明转子没跟着磁场走（电机电源没开 / 驱动没电 / 相线断了），这个轴保持释放，`f` 也会拒绝执行。

**开机引脚自检**（`[pins]` 那几行，任何 I2C / PWM 初始化之前）：每个脚先测内部上拉 / 下拉时的电平，再主动拉低读回自己，最后看拉低时别的脚有没有跟着变。

| 读数 | 含义 |
|---|---|
| `1/0 floating` | 什么都没接（线插在别的脚上） |
| `1/1 pulled up outside` | 接到了通电的 I2C 模块（I2C 脚应该是这个） |
| `0/0 held low` | 模块没电 / 碰到 GND / 接到了有下拉的驱动输入 |
| `drive0 STUCK HIGH` | 这根线硬接到了 3.3 V（不是经过上拉电阻），或者引脚坏了 |
| `short: GPx` | 和 GPx 连在一起 |

独立固件自检覆盖六个 PWM 脚和两个共享 I2C 脚。I2C 脚通常显示 `1/1`、`drive0 ok`，PWM 脚显示 `1/0` 或 `0/0`，各脚应显示 `short: none`。

## 4. 状态（每秒一次，发命令后立刻一次）

```
gimbal| drive 1000 Hz imu 100 Hz | log 0 drop 0 | stack free drive 882 imu 864 log 964 words
pitch | mode 6 cal ok | cam 0.03 base 5.41 motor -5.38 deg | cmd -7.44 held -7.44 deg | slip 0 | target 0.0 | d 0.00 4.50 0.000 | b 1.00 | h 2.55 V
roll  | mode 6 cal ok | cam -0.13 base 0.67 motor -0.80 deg | cmd -0.44 held -0.44 deg | slip 0 | target 0.0 | d 0.00 2.00 0.020 | b 1.00 | h 2.70 V
imu   | camera 0x68 ok err 0 |a| 1.002 g | base 0x69 ok err 0 |a| 0.837 g
```

| 字段 | 含义 |
|---|---|
| `drive` / `imu` | 驱动任务 / IMU 任务每秒实际执行次数，应该是 1000 / 100 |
| `log` / `drop` | 数据流设置 / 打印不过来丢掉的行数 |
| `stack free` | 各任务栈从来没用到的字数（越小越接近溢出） |
| `cal ok` / `no cal` | 这个轴开机标定是否通过 |
| `cam` / `base` / `motor` | 相机角 / 底座角（0 = 水平，没有底座 IMU 时为 0）/ 电机角 = cam − base |
| `cmd` / `held` | 电机角指令 / 当前锁住的磁场角；两者和 `motor` 差几度是负载角（正常） |
| `slip` | 丢步重锁次数 |
| `target` `d` `b` `h` | 当前目标和参数 |
| `err` / `|a|` | IMU 读失败次数 / 最近一次有效读数的加速度模长（静止约 1 g；底座 IMU 没有加速度标定，0.8 左右） |

## 5. 任务和接口（集成进小车固件时用）

| 任务 | 优先级（共 32 级） | 周期 | 内容 |
|---|---|---|---|
| `gim_init` | 3 | 开机一次 | IMU 初始化、两轴开机自标定，然后创建下面两个任务并删除自己 |
| `gim_drive` | 29（小车车轮 30，定时器 31） | 1 kHz | 执行命令队列 → 有新 IMU 样本就跑 mode 6 控制 → 磁场 / PWM 更新 → 数据流、状态快照。**唯一修改控制状态的任务** |
| `gim_imu` | 2 | 100 Hz | 读相机 IMU 和底座 IMU（经过 I2C 总线锁，每次约 0.5 ms 阻塞），放进只保留最新值的信箱 |
| `gim_log` | 1 | 等队列 | 打印数据流行 |

优先级可以在编译时用 `GIMBAL_PRIO_*` 改（`gimbal.h`）。

```c
// i2c_bus.h —— 所有 I2C 设备都走这里（团队共用，谁都不直接调用 SDK 的 i2c_* 或重新初始化总线）
void i2c_bus_init(void);                                    // gimbal_start 内调用一次
int  i2c_bus_read (i2c_inst_t *bus, uint8_t addr, uint8_t reg, uint8_t *buf, size_t n);
int  i2c_bus_write(i2c_inst_t *bus, uint8_t addr, const uint8_t *buf, size_t n);

// gimbal.h
void gimbal_start(void);                        // 初始化 PWM 和 I2C0、创建任务，随后由 main 启动调度器
bool gimbal_command(const char *line);          // 任何任务都能调用：串口命令行、网络指令……
void gimbal_get_status(gimbal_status_t *s);     // 状态快照（10 ms 更新一次），比如给网络发回去
void gimbal_print_status(void);
```
两颗 MPU6050 共用 I2C0，每颗 100 Hz，每次突发读取 14 字节。相机固定读 0x68，底座固定读 0x69，初始化和恢复都使用各自的地址。

## 6. 采集与画图（serial_log.py / plot_log.py）

先 `pip install pyserial matplotlib`，关闭其他串口工具，在 `lib/foc_control` 下运行（Pico 2 W 的串口号以设备管理器为准）：
```
python serial_log.py COM11                      # 交互模式，同时采集 pitch 和 roll
python serial_log.py COM11 --integrated         # 合板固件，自动给每条云台命令加 g 前缀
python serial_log.py COM11 -a pitch -t step     # 只采 pitch，-t 是文件夹名里的标签
python serial_log.py COM11 -a all --run "sleep 3; f 10; sleep 3; f 0; sleep 3; F 10; sleep 3; F 0; sleep 3"
```
每次采集新建 `logs/日期_时间_标签/`：`serial.txt`（状态和回显）、`pitch.csv` / `roll.csv`、`commands.csv`。
数据行 `D,<p|r>,t_ms,mode,target_vel,speed,uq,angle,pos_target,imu,base,base_other`，mode 6 下各列含义：

| 列 | mode 6 的含义 |
|---|---|
| `target_vel` | 电机角指令 cmd（deg） |
| `speed` | IMU 算出的电机角 cam − base（deg） |
| `uq` | 保持电压 h（V） |
| `angle` | 当前锁住的磁场角（deg） |
| `pos_target` | 目标 target（deg） |
| `imu` / `base` | 相机角 / 底座角（deg） |
| `base_other` | 另一个轴的底座角 |

`python plot_log.py` 画最近一次采集（列名沿用旧版：速度 / Uq / 角度几个子图）；它的阶跃指标是按旧的 mode 3/4/5 算的，mode 6 的阶跃指标用相机角（`imu` 列）对 `pos_target` 自己算。

## 7. 实测结果（2026-12-06，9 V 供电）

| | pitch | roll |
|---|---|---|
| 10° 阶跃：上升到 90% / 超调 / 稳定到 ±0.5° | 110–160 ms / 38% / 0.5 s | 85 ms / 20% / 0.7 s |
| 电机指令突跳 4.65°（`b 0` / `b 1`）：相机最大偏差 / 回到 ±0.5° | 7.0° / 0.6 s | — |
| 稳态误差 | ±0.06° | ±0.16° |
| 静止保持 | ±0.03° | ±0.03° |
| 抗扰（有前馈，手晃底座 60–86°）：相机角 RMS / 最大 | 0.9° / 6.4° | 2.0° / 8.0° |
| 抗扰（无前馈，晃 31–56°） | 2.4° / 13.4° | 5.9° / 26.5° |

阶跃数据是 FreeRTOS 版：pitch 用现在的 0 4.5 0（`logs/20261206_165039_new_gains`），roll 见 `logs/20261206_162928_rtos_step`；抗扰数据是裸机版（pitch 当时 kp 0.3）。
调参经验（2026-12-06 扫参，`logs/20261206_164511_kp_sweep`、`_164636_ki_sweep`、`_164826_roll_kd`）：
- pitch 转子在磁场"弹簧"上有约 19 Hz 的共振，100 Hz 的 IMU 回路压不住：**kp 0.3 或 kd 0.01 时，碰一下（或指令一跳）就持续 19 Hz、6° 峰峰值自激振荡**，用手按住才停。kp 0.2 以下稳定，但 kp 并不能加快回位，所以取 0；ki 3 → 4.5 回位从 0.8 s 缩到 0.5 s，ki 6 也稳定。阶跃 38% 超调是这个共振的第一个过冲，0.5 s 内衰减完。
- roll 不能有 P（kp 0.3 时 3 Hz 振荡、最后丢步）；D 有用：kd 0 / 0.01 / 0.02 / 0.03 时超调 62% / 43% / 23% / 19%，0.03 仍稳定。

## 8. 底座 IMU 方向和比例（base_imu.h）

底座角换到云台坐标系：`base = DIR × SCALE × (raw − OFFSET)`，`SWAP_AXES 1` 时 roll / pitch 先对调。现在：pitch DIR +1、SCALE 0.92，roll DIR +1、SCALE 1.08（新模块，和相机 IMU 同方向安装）。

重新标定：前馈先关（`b 0` / `B 0`），mode 6 下录一段数据，期间把底座**较快地**倾斜 ±15° 再停住，两个方向都做。相机能保持住时，底座真实倾斜 ≈ cam − 磁场角（`imu − angle` 两列），拟合 `底座读数 = s × 真实倾斜`：
- s 为负：DIR 取反（方向反了前馈会让扰动加倍，丢步检测也会误触发）
- SCALE 除以 s
确认后再打开前馈（`b 1` / `B 1`），录一次抗扰测试对比。

## 9. 编译期参数和接线

| 参数 | 位置 | 当前值 | 含义 |
|---|---|---|---|
| `VOLTAGE_POWER_SUPPLY` | foc_pwm.h | **12 V**（原 9 V） | **必须等于实际电机电源电压**（占空比 = U / 电源电压，不一致时所有电压按比例放大或缩小）。9 V 也能用（换电源要改这里重新烧录）；6 V 时驱动不工作 |
| `VOLTAGE_LIMIT` / `UQ_LIMIT` | foc_pwm.h / foc.h | 12 V / 6 V（原 6 V / 3 V） | 每相电压上限 / 保持电压上限（三相以 6 V 为中心摆动）。默认保持电压改为绝对值：pitch 2.55 V、roll 3.0 V（foc.h `PITCH_UHOLD_V` / `ROLL_UHOLD_V`） |
| `FIELD_RATE_DPS` | foc.h | 120 °/s | 磁场最大转速；360 时 roll 阶跃会被甩到丢步 |
| `FIELD_SLIP_DEG` | foc.h | 20° | 丢步判定阈值（需要底座 IMU） |
| `FIELD_I_LIMIT` | foc.h | 90° | 积分上限 |
| `FIELD_TEST_E` | foc.h | 30° 电角度 | 开机方向测试步（约 4.3° 机械角） |
| `IMU_*_OFFSET_DEG` / `IMU_*_SCALE` | foc.h | −3.23 / 1.114（pitch），−2.52 / 1.092（roll） | 相机 IMU 安装偏差 / 比例：level = SCALE × (raw − OFFSET) |
| `GIMBAL_ROBOT_PINS` | CMakeLists.txt | 1 | 1 = 小车那套引脚（Pico 2 W 合板用），0 = 原来的接线 |
| `PICO_BOARD` | CMakeLists.txt | pico2_w | 改了要重新配置 CMake（删 `build/CMakeCache.txt`） |
| `I2C_BUS_TIMEOUT_US` / `I2C_BUS_LOCK_MS` | i2c_bus.h | 5 ms / 20 ms | 每次传输超时 / 等总线锁的上限 |

合板引脚（`GIMBAL_ROBOT_PINS 1`）为 pitch U/V/W = GP14/15/16（物理 19/20/21），roll U/V/W = GP17/26/27（22/31/32）。两颗 IMU 的 SDA/SCL 并接 GP20/GP21（物理 26/27），供电接 36 脚 3V3，共地接 38 脚。相机 AD0 接地，底座 AD0 接 3V3。
接 I2C 模块时以模块丝印为准；SDA / SCL 接反时开机扫描扫不到设备、读数超时。
