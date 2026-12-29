# 1 修改文件清单

> 基准 develop @ 0d13ea4（工作区未提交）。同步链改动：**15 个已跟踪文件（+647/−57）**
> + 3 个新增未跟踪代码文件 + 板端不随仓的配套文件。
> **雷达两仓（livox_ros_driver2 / Livox-SDK2）零改码**，全部改动落在
> RDK-Stereo-Camera-SDK 一仓。

## 1.1 core 同步逻辑

| 文件                                            | 行数    | 改了什么 / 作用                                                                                                                                                                                                                                                                                                                                   |
| ----------------------------------------------- | ------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `core/src/devices/pipeline/RDKX5/RDKX5.cpp`     | +242    | **同步核心**。开流时自动把曝光起点相位伺服到 PTP 100ms 网格：dsc_init 内把开流包装成可重入流程，最多尝试 6 次「开流→取单帧测相位→按锚定公式反推延迟并重校准→重开」，目标相位 `grid_phase_us`（默认 250µs）、收敛判据 ±50µs；同时把帧戳从开机纪元平移到 PTP 墙钟域（纪元校准）；帧戳语义改为曝光起点（触发沿，绕开曝光中点近似）；增加伺服过程日志 |
| `core/src/devices/pipeline/RDKX5/RDKX5.h`       | +18     | Impl 增伺服状态、纪元校准偏移等状态字段                                                                                                                                                                                                                                                                                                           |
| `core/src/devices/pipeline/RDKX5/vin.c`         | +131    | fps 恰整除场景给触发相位减一个实测静态偏移 26.776ms，让相位伺服从低残差起点出发；增加伺服测量用访问器；LPWM 相位修正量钳位到合法范围（防越界挂死）；开流时打印相位相关日志                                                                                                                                                                        |
| `core/src/base/tracker/tracker.cpp`             | +79/−17 | IMU FSYNC 周期野值过滤：5 样本中值门（偏离最近中值 >50% 的样本视为毛刺，不参与修正，但采样状态照常推进；真实帧率变化几个 FSYNC 内收敛；首标定豁免），防止 IMU 跟踪被毛刺带偏；增加 `[tracker]` 调试打印（env `DSC_TRACKER_FSYNC_DEBUG` 门控：0/未设=只打印拒绝行，非零=例常行也打印）                                                             |
| `core/src/base/tracker/tracker.hpp`             | +18     | 野值过滤所需状态字段                                                                                                                                                                                                                                                                                                                              |
| `core/src/types.hpp`                            | +16     | `PipelineConfig` 增 `grid_lock / grid_phase_us / grid_latency_us / timestamp_exposure_start` 四字段                                                                                                                                                                                                                                               |
| `core/include/dstereo_cam.h`                    | +7      | `dsc_camera_config_t` 增同四字段；`dsc_image_nv12_t` 增 `wall_domain` 标志（帧戳是否已在 PTP 墙钟域）                                                                                                                                                                                                                                             |
| `core/src/dstereo_cam.cpp`                      | +8      | 配置管线拷贝打通（config → PipelineConfig）                                                                                                                                                                                                                                                                                                       |
| `core/src/devices/pipeline/pipeline.hpp`        | +13     | 增加 `frame_stamp_wall_domain()` 查询接口：帧戳已在纪律墙钟域时返回真，否则需调用方自行映射                                                                                                                                                                                                                                                       |
| `core/src/devices/pipeline/RDKS100/RDKS100.cpp` | ±17     | 帧戳语义与 X5 对齐（曝光起点），三平台 API 一致                                                                                                                                                                                                                                                                                                   |
| `core/src/devices/pipeline/RDKS600/RDKS600.cpp` | ±17     | 同上                                                                                                                                                                                                                                                                                                                                              |

## 1.2 ros2 节点 / launch / 构建

| 文件                                                | 改了什么 / 作用                                                                                                                                                                                                                                                                                                                                                                          |
| --------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `ros2/src/dstereo_cam/src/dstereo_cam_node.cpp`     | +62。声明并透传四个新参数；**图像帧戳按 `wall_domain` 标志决定发布方式**：帧戳已在 PTP 墙钟域时直接发布（免去设备钟映射的 +~18ms 固定偏移）；不在时自动退回原有设备钟映射（S100/S600 与兜底路径不受影响）；IMU 路径保持原有设备钟映射（首 IMU 包一次性偏移锁）；启动日志打印 IMU 状态与型号（`IMU present (ICM-42607-C)`，探测失败则 `IMU absent`）；`DSC_NODE_STAMP_DEBUG` 门控调试打印 |
| `ros2/src/dstereo_cam/launch/dstereo_cam.launch.py` | +27。四个新参数声明（默认 `grid_lock=false`，通用启动保持原行为）                                                                                                                                                                                                                                                                                                                        |
| `ros2/src/dstereo_cam/CMakeLists.txt`               | +26。`find_package(livox_ros_driver2 QUIET)`：有 livox 包才编/装观察节点，缺包环境连启动文件一起排除并打 STATUS（避免破坏无 livox 环境的构建）                                                                                                                                                                                                                                           |
| `ros2/src/dstereo_cam/package.xml`                  | +10。`depend` message_filters + livox_ros_driver2                                                                                                                                                                                                                                                                                                                                        |
| `ros2/src/dstereo_cam/launch/sync_all.launch.py`    | **新增（untracked）**。同步部署统一启动：一个 launch 拉起雷达驱动 + 相机节点，默认 fps=10、grid_lock=true、**grid_phase_us=250**、timestamp_exposure_start=true、native 1088×1280 + rectify 640×352 均 top_bottom、domain=52、`LD_LIBRARY_PATH=install/lib 优先`                                                                                                                         |
| `ros2/src/dstereo_cam/launch/sync_check.launch.py`  | **新增（untracked）**。观察节点启动（话题参数化，默认 native/combined + /livox/lidar）                                                                                                                                                                                                                                                                                                   |
| `ros2/src/dstereo_cam/src/sync_check_node.cpp`      | **新增（untracked）**。观察节点：ApproximateTime 把两条 10Hz 流逐帧配对（相机 /camera/native/combined + 雷达 /livox/lidar），每配上一对打印一行 `[sync] img=… lidar=… delta=…`；不做统计、不设阈值、不进链路                                                                                                                                                                             |
| `ros2/src/dstereo_cam/src/dstereo_cam_node.cpp`（压缩图特性） | 直发 `/camera/{native,rectify}/combined/compressed` JPEG（turbojpeg）；每流一个后台编码线程 + latest-wins 槽；scale 1.0 走 **NV12 直喂** tjCompressFromYUVPlanes（跳 BGR），0.5 走 2×2 BGR 降采样 tjCompress2；每流独立 tjhandle（libjpeg 非线程安全）；实现与实测见第 7 章 |
| `ros2/src/dstereo_cam/CMakeLists.txt`（压缩图特性）  | turbojpeg 探测 + `DSC_HAVE_TURBOJPEG` 条件编译：带库编译压缩发布，缺库环境自动降级（不编压缩路径，行为不变）                                                                                                                                                                                                                                                              |

## 1.3 本仓库外配套（随板走，不进仓）

- 板端 systemd（`/etc/systemd/system/`）：
  - `livox-ptp4l.service`（PTP 主钟，eth0/PHC0）+ `livox-phc2sys.service`（把系统钟
    纪律到 PTP 域，`-O 0 -m`）。两 unit 均含开机等 `/dev/ptp0` 就绪的 ExecStartPre、
    **纪元门闩**（等系统钟/PHC 纪元 ≥2023-11 再播种/上纪律，防烂纪元进链路；各带
    6 分钟兜底=无网时同纪元降级、配对照常）+ `TimeoutStartSec=0` + `RestartSec=5` +
    `StartLimitIntervalSec=0`（**必须写在 [Unit] 段**——systemd 249 对 [Service]
    里该键整个无视）；phc2sys **不带** `Requires=ptp4l`（防 systemd 取消-job trap，
    见 §4.6 现象三）。
  - `livox-ntp-once.service` + `/usr/local/bin/livox-ntp-once.sh` +
    `sntp_epoch.py`（2026-12-27/28 增）：开机一次性**只向前**校时三件套——承继被
    **永久禁用**的 ntp 两 unit（ntpd 是纪元战争敌手，§4.6 现象四），把墙钟/PHC/
    雷达/RTC 全链贯通到真实纪元，约 boot+90s 完成（机理 §3.1，部署 §4.1.4，
    母本随实验记录存 `exp/ntp_epoch_war_fix_r0/`）。
- `/etc/linuxptp.cfg`：L2 + E2E、硬件时间戳、OC 主钟。
- 板端 `/root/zhikang.zeng/mid360/`：`run_sync_all.sh`（sync_all.launch.py 封装，
  两路分辨率与 IMU odr 可 `--参数` 手动覆写，见 §4.3）、
  `run_sync_check.sh`（sync_check.launch.py 薄封装）、
  `run_dstereo_cam.sh`（单独起相机的既有脚本，与同步栈相机互斥，见 §5）、
  `run_mid360s.sh`（单独起雷达驱动）。
- 上述四脚本已镜像进仓库 `ros2/src/dstereo_cam/scripts/`（md5 与板端现役一致；
  板端目录仍是运行源，仓库侧为版本化存档）。
- 部署/诊断细节见 skill `x5-lidar-cam-imu-sync`。

# 2 同步实现流程图

图拆成两张：图 2-1 画相机 ↔ 雷达两条采集链（本仓改动的主体在相机链）；图 2-2 单画
相机 ↔ IMU 支路——两者的同步靠共享同一触发沿的硬件锁相，软件改动只有 tracker 加固，
从主线单拆出来更清楚。

图 2-1 相机 ↔ 雷达：两条采集链共用 PTP 时间地基

```text
┌───────────────────────────────────────────────────────────────────────────────────────────┐
│ PTP 时间体系 —— 板端 systemd 常驻（两条链共用时间地基）                                   │
│ livox-ptp4l 任 PTP 主钟（eth0 硬件时间戳）；livox-phc2sys 纪律系统钟 → 与 PHC 同域        │
│ livox-ntp-once 开机一次性只向前校时（ntpd 已禁，全链搬到真实纪元）                        │
└─────────────────────┬───────────────────────────────────────────────┬─────────────────────┘
                      │ ① 雷达链（零改码）                            │ ② 相机链（本仓改码） 
┌───────────────────────────────────────────┐   ┌───────────────────────────────────────────┐
│ ① 固件锁 PTP 主钟（线上有主钟即锁）       │   │ LPWM 触发发生器：脉冲 100.000ms           │
└─────────────────────┬─────────────────────┘   │ （10Hz 整微秒零截断），静态预偏 26.776ms  │
                      │                         └─────────────────────┬─────────────────────┘
┌───────────────────────────────────────────┐                         │                      
│ ② 帧起点格锁 100ms 网格（固件行为）       │   ┌───────────────────────────────────────────┐
└─────────────────────┬─────────────────────┘   │ FSIN → 双目曝光（SC132GS×2）              │
                      │                         │ VIN 双门闩原始戳=开机纪元（差整秒常数）   │
┌───────────────────────────────────────────┐   └─────────────────────┬─────────────────────┘
│ ③ 时间戳 = 帧内首点 → 恒落格点 +246µs     │                         │                      
└─────────────────────┬─────────────────────┘   ┌───────────────────────────────────────────┐
                      │                         │ 相位伺服（最多 6 次开流校准）             │
┌───────────────────────────────────────────┐   │ 曝光起点相位 → 「格点 +250µs」±50µs       │
│ ④ 原样发布 /livox/lidar 10Hz，戳永不改    │   └─────────────────────┬─────────────────────┘
└─────────────────────┬─────────────────────┘                         │                      
                      │                         ┌───────────────────────────────────────────┐
                      │                         │ 纪元校准：原始戳 → PTP 墙钟域             │
                      │                         │ 图像戳=墙钟域曝光起点→直发（IMU 见 2-2）  │
                      │                         └─────────────────────┬─────────────────────┘
                      └───────────────────────────────────────────────┘
                                              ┤
┌─────────────────────────────────────────────┴─────────────────────────────────────────────┐
│ sync_check_node —— 独立观察者（不进链路、不改任何时间戳）                                 │
│ ApproximateTime 逐帧配对，打印 delta = 图戳 − 雷达戳；实测亚 ms（±0.3ms 内）              │
└───────────────────────────────────────────────────────────────────────────────────────────┘
```

图 2-2 相机 ↔ IMU：同沿分出，零软件对齐

```text
┌───────────────────────────────────────────────────────────────────────────┐
│ 同一 LPWM 触发沿 —— FSYNC 支路（与图 2-1 的 FSIN 同沿分出）               │
└─────────────────────────────────────┬─────────────────────────────────────┘
                                      │                                      
┌───────────────────────────────────────────────────────────────────────────┐
│ ICM-42688-P：FSYNC 沿采样（odr=200Hz）                                    │
│ 采样相位 = 相机曝光相位 —— 硬件锁相，零软件对齐                           │
└─────────────────────────────────────┬─────────────────────────────────────┘
                                      │                                      
┌───────────────────────────────────────────────────────────────────────────┐
│ tracker.cpp：FSYNC 周期锁相（PI 修正）                                    │
│ 5 样本中值门滤毛刺（首标定豁免），防毛刺带偏跟踪                          │
└─────────────────────────────────────┬─────────────────────────────────────┘
                                      │                                      
┌───────────────────────────────────────────────────────────────────────────┐
│ 节点发布 /imu：戳仍走 device_stamp()（首包偏移锁）                        │
│ 设备钟 → 墙钟常量映射；不受图像戳直发影响                                 │
└───────────────────────────────────────────────────────────────────────────┘

相机↔IMU 锁相由硬件保证：只整体平移触发相位，同沿关系不变
本侧软件改动仅 tracker 野值加固；不引入任何软件层时间对齐
```

图注：

1. **「网格」** = 以 PTP 秒为基准、每 100ms 一个的刻度。要对齐的物理量是「格点之后的
   相位」：雷达帧戳天然落在格点 +246µs（固件：帧起点格锁 + 戳=帧内首点）；相机用软件
   伺服把人造目标定在 **+250µs**，两者均值对齐。
2. **雷达侧零改码**：固件自己锁 PTP 主钟、自己格锁、戳永不改——板端只靠
   `livox-phc2sys` 把系统钟拉进同一时间域，两流戳即可比对。
3. **相位伺服只发生在开流时**（最多 6 次「开流→测相位→重校准→重开」），运行期不再动
   相位；26.776ms 静态预偏让每次开流的起点就挨着目标带。
4. **纪元校准是相机戳进 PTP 域的关键**：相机门闩原始戳属「开机纪元」（与墙钟差一个
   开机可变的整秒常数），伺服窗口内用锚点对算出平移量，此后每帧图像戳直接是 PTP 墙钟
   域的值。
5. **相机 ↔ IMU 看图 2-2**：硬件锁相同沿保证，伺服只整体平移触发相位、不影响锁相；
   软件改动仅 tracker 野值加固，IMU 戳仍走设备钟映射（首包偏移锁）。
6. **sync_check_node 是纯观察者**：不进数据链路、不改任何时间戳，只把两流按时间戳
   逐帧配对并打印差值，供操作者人工判读。

# 3 同步是怎么实现的

一句话概括：雷达、相机、IMU 三路数据的时间戳最终都挂在同一面「PTP 墙钟」上，并且
相机曝光起点被伺服到与雷达帧起点相邻的网格相位——融合端拿到的数据按时间戳即可直接
配对，不需要各自补一个测量出来的固定偏移。

## 3.1 时间基准：把两个时间域并成一个

雷达说话用的是 PTP 时间：Mid-360s 固件本身就是 PTP 从钟，网线上只要有主钟广播就
自动锁上，帧戳来自锁相后的硬件计时。相机和 IMU 是另一套：它们的门闩时间戳挂在
板端系统钟（REALTIME 墙钟）上，与 PTP 域互不相干——两域直接比对会差出几十亿秒。

板端靠两个常驻 systemd 服务把两域并成一个：

- `livox-ptp4l`：板端自己担任 PTP 主钟（eth0 硬件时间戳）；
- `livox-phc2sys`：持续把系统钟纪律到板端硬件时钟 PHC，让系统钟跟住 PTP 域
  （收敛后残差亚 µs 级）。

phc2sys 一活，相机戳域 = 系统钟域 = PHC 域 = 雷达戳域，四个域变成一个，这就是
「同域」。**开机纪元的收敛路径**（2026-12-27/28 重启矩阵钉死病根后重构）：本板
RTC 内容常是陈旧纪元（2025 垃圾，开机先被 systemd 钳到根文件系统构建时间、[~15s]
才由迟到的 hpu3501 rtc0 驱动载入 RTC 值），而且镜像出厂 enabled 的 `ntp.service`
（ntpd -g）不是救而是**害**——它在网络就绪后把系统钟一把跳真，而 PHC/雷达早已被
播了烂纪元，两域就此分家（§4.6 现象四「纪元战争」）。根治 = ① **永久禁用** ntp
两 unit；② 两个 PTP unit 加固（§4.1）；③ `livox-ntp-once` 开机一次性**只向前**
把全链搬到真实纪元：SNTP 查询真实时间 → 方向门（查询值老于本地超 1s = 向后跳，
**动手前拒**——**雷达单调律**：PTP 主钟相对雷达内部参考向后跳会令 Mid360 停发
点云 0Hz，向前跳恢复，所以一切纪元迁移只能向前）→ `ntpd -g -q -n` 落步（板上
**无 ntpdate**，ntp 4.2.8p15 只带 ntpd；失败则 `date -s @<查询值>` 兜底）→
重启 ptp4l 重播 PHC → `hwclock -w` 自愈 RTC → 起 phc2sys，约 boot+90s 完成；
无网/方向门拒跳时保旧纪元退场，两域同纪元配对照常。同步关心的始终是域一致与
相位对齐，不是钟面上的绝对日期；**两域不同纪元 = phc2sys 没在纪律，或栈起得比
one-shot 早**（相机域锚，§3.3 第三层；判别签名见 §4.6）。

## 3.2 雷达侧：零改码，天然对齐

雷达固件本来就做好了三件事：① 帧起点锁 100ms 网格，每帧起始采样边一定落在整
100ms 刻度上；② 时间戳 = 帧内首点；③ 戳永不改——驱动端的发布门只决定什么时刻把
数据发出去，不碰时间戳。

因此雷达帧戳天然等于「格点 + ε」，ε 实测均值 +246µs（固件内部三帧一循环的相位
模式带来 123~443µs 的小幅波动）。结论：雷达链一行代码都不用改。「对齐雷达」这件
事全部折算到相机侧完成——把图像曝光起点也编进这个网格，并把目标相位定在雷达实际
落点附近，两流均值对齐。

## 3.3 相机侧：本仓改动的核心

相机自己没有网格概念：触发由板端内核的 LPWM 脉冲发生器产生，开机相位是随意的。
要让它落格，本仓加了三层。

**第一层 —— 触发与门闩。** fps=10 时 LPWM 输出 100.000ms 周期的触发脉冲（恰好
整除、整微秒零截断）；同一触发沿分两路，FSIN 给双目曝光、FSYNC 给 IMU 采样（这也
是相机↔IMU 硬件锁相的来源）。曝光起点时刻由 VIN 双门闩原样记下，但这个原始戳挂在
「开机纪元」上——与墙钟差一个开机可变的整秒常数，不能直接与雷达戳比较。

**第二层 —— 开流时的相位伺服。** 每次开流后，相机启动流程实际会「开流→取一帧测
相位→按锚点对公式反推触发延迟并重新校准→重开流」最多 6 个回合，直到曝光起点相位
收敛到格点 +250µs（判据 ±50µs）。两个设计点让它又快又稳：一是静态预偏 26.776ms，
每次开流先把触发相位扣掉这个实测常量，从低残差起点出发，通常一两个回合就收敛；
二是伺服只在开流时做，运行期相位不再动，长期零漂交给 PTP 纪律兜底（长稳由对应
验收测试确认）。

**第三层 —— 纪元校准与发布。** 用伺服窗口里的锚点对算出「开机纪元 → 墙钟」的
平移量，此后每帧的图像戳 = 墙钟域的真实曝光起点，直接发布。发布路径必须绕开原有
的设备钟映射——旧映射带一个 +~18ms 的固定偏移，会把人造好的格点相位又推走。
**约束（相机域锚）**：平移量在**开流时**采样标定（`wall_offset_ns`），已开流后
墙钟的大步进**不会传播**到相机戳——生产顺序必须是「先等 livox-ntp-once 完成再起
栈」；若校时晚于开流（相机戳留旧纪元、sync_check 零配对），重启栈即愈（Boot K
实测重启后 256 对/30s）。

## 3.4 IMU 侧：锁相靠硬件，改码只是加固

板载 IMU（odr=200Hz）与相机共享同一个 FSYNC 触发沿，采样相位天然与相机曝光
锁死。伺服只把整个触发相位整体平移，两条支路的相对关系不动——相机↔IMU 因而不
需要任何软件层对齐。

本仓对 IMU 的改动只有一处加固：tracker 增加 FSYNC 周期野值过滤（5 样本中值门），
防止偶发异常周期把锁相跟踪带偏；发布仍走原有的设备钟首包偏移锁映射。

## 3.5 汇合后的效果与观察

两条链完成后对拍：雷达戳 = 格点 +246µs（均值），图像戳 = 格点 +250µs，逐帧配对
delta 在亚毫秒级（实测 ±0.3ms 内，含雷达固件三帧循环波动）；IMU 与相机同沿同相。

sync_check_node 是与链路无关的观察者：ApproximateTime 把两条 10Hz 流逐帧配对，
每对打印一行戳差，供操作者人工判读——不进链路、不改任何戳。

整套机制不需要额外硬接线，代价只是每次开流多花几秒标定；板端常驻依赖就是 3.1 节
的三个 systemd unit（ntp 已永禁，不留敌手）。

# 4 部署与启动流程

> 环境速查：37 板 `10.112.148.37`（root / root，SSH：`sshpass -p root ssh root@10.112.148.37`）；
> TROS `/opt/tros/humble`；栈部署目录 `/root/zhikang.zeng/mid360/`（`install/` + 两个 run
> 脚本）；雷达 Mid-360s 与板同网段。

完整流程五步：

1. **开机自启**（systemd 托管第 1 层：两个 PTP unit + livox-ntp-once，上电即起，
   ~90s 内自动完成只向前校时，无需人工介入）；
2. SSH 上板，**验证服务与校时**正常工作（§4.2）；
3. 终端 A 起**同步栈** `bash run_sync_all.sh`，看收敛日志（§4.3）；
4. 终端 B 起**观察节点** `bash run_sync_check.sh`，看逐帧戳差（§4.4）；
5. 按 §4.5 核对清单判定「雷达-相机-IMU 正常同步」。

## 4.1 服务创建与开机自启（一次性；37 板已部署，本节是「怎么建」）

前置：板端装有 linuxptp（`/usr/sbin/ptp4l / phc2sys / phc_ctl`，缺失则
`apt install linuxptp`）与 python3。板端落盘六件：cfg（§4.1.1）+ 两个 PTP unit
（§4.1.2/4.1.3，内容如下全文照抄）+ livox-ntp-once 三件（§4.1.4，母本在仓库
`exp/ntp_epoch_war_fix_r0/`）。本机编辑后 scp 或 ssh 到板端编辑均可。

### 4.1.1 `/etc/linuxptp.cfg`（ptp4l 主钟配置）

```ini
[global]
twoStepFlag             1
slaveOnly               0

priority1               128
priority2               128
domainNumber            0

clockClass              248
clockAccuracy           0xFE
offsetScaledLogVariance 0xFFFF
timeSource              0xA0

# L2 (equivalent to -2): lidar speaks ethertype 0x88F7 only
network_transport       L2

delay_mechanism         E2E

time_stamping           hardware

tx_timestamp_timeout    20

clock_type              OC
BMCA                    ptp
masterOnly              0

logAnnounceInterval     1
logSyncInterval         0
logMinDelayReqInterval  0
announceReceiptTimeout  3

clock_servo             pi
first_step_threshold    0.00002
step_threshold          0.0

tsproc_mode             filter
delay_filter            moving_median
delay_filter_length     10

logging_level           6
use_syslog              0
verbose                 1

[eth0]
```

### 4.1.2 `/etc/systemd/system/livox-ptp4l.service`（PTP 主钟服务）

```ini
[Unit]
Description=PTP grandmaster for Livox Mid360s (eth0 PHC0)
After=network-online.target
Wants=network-online.target
# Disable the start-rate limit: transient early-boot failures must keep
# retrying forever, never go permanently inactive. systemd 249 honors this
# key only in [Unit] — under [Service] it is silently ignored.
# 禁用启动频率上限：早启动期的瞬态失败必须永远重试，绝不永久装死。systemd 249
# 只认 [Unit] 段的该键——写在 [Service] 会被整个无视（§4.6 现象三的教训）。
StartLimitIntervalSec=0

[Service]
ExecStartPre=/bin/bash -c 'for i in $(seq 1 30); do [ -e /dev/ptp0 ] && exit 0; sleep 1; done; exit 1'
# Seed the PHC from the system clock only after its epoch is sane. ntpd is now
# DISABLED (it was the epoch-war culprit, §4.6 现象四) and livox-ntp-once
# steps the wall clock forward once at ~90 s after boot (§4.1.4); this gate
# simply waits for that step (or an already-sane RTC) to put the wall past
# 2023-11. Seeding earlier hands the lidar a wrong-era timebase while camera
# stamps run in the real-time era -> the two stamp domains split and no pair
# ever forms. Fall back after ~6 min so a board without network still gets a
# master (same-era degraded mode: pairing works, absolute date is stale).
# ntpd 已被永禁，正常路径的纪元权威是 livox-ntp-once（开机 ~90s 一次性只向前
# 拉正）；此门闩等墙钟 ≥2023-11（好 RTC 一步到位、one-shot 拉正到位、无网 6 分钟
# 兜底）再播种 PHC——过早播种会让雷达继承烂纪元、与相机戳域分家永不成对。
ExecStartPre=/bin/bash -c 'for i in $(seq 1 180); do s=$(date +%%s); if [ -n "$s" ] && [ "$s" -gt 1700000000 ]; then exit 0; fi; sleep 2; done; exit 0'
ExecStartPre=/usr/sbin/phc_ctl /dev/ptp0 set
ExecStart=/usr/sbin/ptp4l -f /etc/linuxptp.cfg -i eth0 -m
# The epoch gate may legitimately run for minutes waiting for the one-shot
# step; the default TimeoutStartSec=90s would kill it and crash-loop the unit.
# 纪元门闩最长要等几分钟校时，默认 90s 的 TimeoutStartSec 会误杀并循环重启。
TimeoutStartSec=0
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
```

### 4.1.3 `/etc/systemd/system/livox-phc2sys.service`（系统钟纪律服务）

```ini
[Unit]
Description=Discipline system clock from eth0 PHC (PTP domain)
After=network-online.target
Wants=network-online.target
# Start-rate limit must live in [Unit] to be honored (same trap as ptp4l unit).
# 启动频率上限必须写在 [Unit] 段才被 systemd 249 认（与 ptp4l unit 同款坑）。
StartLimitIntervalSec=0

[Service]
# Do NOT Requires=livox-ptp4l: after a power-cycle reboot the grandmaster
# unit's FIRST start attempt fails (late /dev/ptp0 probe, >30 s; observed
# ptp4l NRestarts=1), and systemd CANCELS this unit's start job because its
# hard dependency failed. A canceled job is never re-queued by Restart=always,
# so phc2sys stays dead for the whole boot and img/lidar stamp domains stay
# split forever. After= is omitted too: it would stall on ptp4l's up-to-6-min
# epoch wait before the PHC seed.
# Second ExecStartPre: wait until the PHC holds a seeded, sane epoch before
# disciplining CLOCK_REALTIME (avoids gluing the system clock to the
# un-initialized PHC power-on value). Bounded fallback ~6 min matches the
# grandmaster unit: without network the one-shot leaves the boot clock's era
# and the PHC is seeded with it anyway (same era -> pairing still works).
# 千万不能硬 Requires=ptp4l：开机时 ptp4l 首启必失败（/dev/ptp0 探测晚于 30s），
# systemd 会因此直接取消本 unit 的启动 job，而 Restart=always 不会重排被取消的
# job → 整个开机周期装死（实测 NRestarts=0 + 零时间戳 = 取消特征），两戳域永久
# 分离。After= 也去掉：否则要傻等 ptp4l 最长 6 分钟的纪元门闩。
# 第二个 ExecStartPre：等 PHC 已播种、纪元正常后再纪律系统钟（避免把系统钟焊到
# 未初始化的 PHC 上电值）。与主钟 unit 对齐的 6 分钟兜底：无网时 one-shot 保旧
# 纪元退场，PHC 反正也用开机钟纪元播种，同纪元配对照常。
ExecStartPre=/bin/bash -c 'for i in $(seq 1 30); do [ -e /dev/ptp0 ] && exit 0; sleep 1; done; exit 1'
ExecStartPre=/bin/bash -c 'for i in $(seq 1 180); do v=$(phc_ctl /dev/ptp0 get 2>/dev/null | grep -oE "[0-9]{9,}\." | head -1 | cut -d. -f1); if [ -n "$v" ] && [ "$v" -gt 1700000000 ]; then exit 0; fi; sleep 2; done; exit 0'
ExecStart=/usr/sbin/phc2sys -s /dev/ptp0 -c CLOCK_REALTIME -O 0 -m
# The PHC-era gate may legitimately run for minutes waiting for the seed; the
# default TimeoutStartSec=90s would kill it and crash-loop the unit.
# PHC 纪元门闩最长要等几分钟播种，默认 90s 的 TimeoutStartSec 会误杀并循环重启。
TimeoutStartSec=0
Restart=always
RestartSec=5

[Install]
WantedBy=multi-user.target
```

要点（都是踩过坑的结论）：

- 两个 unit 各有一条 ExecStartPre 等待 `/dev/ptp0`（最多 30s），解决开机早期 eth
  驱动还没探测出 PHC 节点的竞态。
- **纪元门闩（各一条）**：ptp4l 等系统钟 >1.7e9（livox-ntp-once 只向前拉正或好
  RTC 到位）再播种 PHC，phc2sys 等 PHC >1.7e9（已播种）再开始纪律，各带 6 分钟
  兜底（无网时保旧纪元同域降级）。门闩写 unit 有两个必踩的坑：① `%` 必须转义——
  裸 `date +%s` 里的 `%s` 会被 systemd 当 specifier 展开成 `/bin/sh`（要写
  `date +%%s`，症状是 `systemctl status` 里控制进程 cmdline 变成 `date +/bin/sh`）；
  ② phc_ctl 3.1 `get` 输出是 `phc_ctl[<t>]: clock time is <sec>.<ns> or <date>`，
  用 `grep -oE '[0-9]{9,}\.' | head -1 | cut -d. -f1` 提秒部（对老版 `phc time:`
  格式同样通用）。
- **门闩 unit 必须有 `TimeoutStartSec=0`**：默认 90s 的 TimeoutStartSec 会把跑
  几分钟的门闩当超时杀掉（`Failed with result 'timeout'`）→ RestartSec=5 假死循环。
- **phc2sys 不得写 `Requires=livox-ptp4l`**（也不写 After=ptp4l）：开机时 ptp4l
  首启失败会让 systemd 直接取消 phc2sys 的启动 job，被取消的 job 不会被
  `Restart=always` 重排 → 整个开机周期装死（§4.6 现象三）。
- `phc2sys -O 0`：无配置文件手动模式（本板 phc2sys 3.1 必带该写法）。
- `RestartSec=5` + `StartLimitIntervalSec=0`（**必须写在 [Unit] 段**）：崩溃重试
  放缓 + **永不进 start-limit 黑牢**（旧版 unit 没有这一行、或写在 [Service] 段
  被 systemd 249 无视，开机崩溃循环 36 次后 unit 装死，须手动 start）。

### 4.1.4 `livox-ntp-once` 三件套：禁 ntp + 开机一次性只向前校时（2026-12-27/28 根治件）

机理见 §3.1；三件母本在仓库 `exp/ntp_epoch_war_fix_r0/`（37 板现役同件，md5 见该
目录 README 部署产物表），落盘位置：

| 文件                     | 板端路径                      | 内容要点                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                   |
| ------------------------ | ----------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `livox-ntp-once.service` | `/etc/systemd/system/`        | oneshot + `RemainAfterExit=yes` + `TimeoutStartSec=600`，After/Wants=network-online.target，WantedBy=multi-user.target（全文见下）                                                                                                                                                                                                                                                                                                                                                                                         |
| `livox-ntp-once.sh`      | `/usr/local/bin/`（chmod +x） | 顺序：停 phc2sys → 重试查询（12×(12s+10s)，**network-online 在双网口板逐 boot 触发时机不可预测**，+16s 早发时 DNS 未 ready 必败，重试骑窗）→ 方向门（查询值老于本地超 1s = 向后跳，**动手前拒**，护雷达单调律）→ `ntpd -g -q -n <server>` 落步（板上**无 ntpdate**，ntp 4.2.8p15 只带 ntpd；**坑：`-p` 是 pidfile 不是 server**，server 走位置参数；失败则 `date -s @<查询值>` 兜底）→ `systemctl restart livox-ptp4l` 重播 PHC → `hwclock -w`（RTC 自愈，下次开机 fast path）→ 起 phc2sys；日志 `/tmp/livox-ntp-once.log` |
| `sntp_epoch.py`          | `/usr/local/bin/`             | 裸 UDP/123 **只查询不校时**，输出 NTP 纪元秒，给方向决策用                                                                                                                                                                                                                                                                                                                                                                                                                                                                 |

unit 全文：

```ini
[Unit]
Description=One-shot boot time correction for the lidar-cam-imu sync chain
After=network-online.target
Wants=network-online.target
# Deliberately independent of livox-ptp4l/phc2sys ordering: network-online
# (~+110 s) always happens after the PHC seed (~+20 s) on this board, so this
# unit always corrects the era AFTER the first seed and only moves time
# forward-only across wall/PHC/lidar/RTC. If it ever ran first, the ptp4l
# restart below simply seeds from the already-corrected wall.

[Service]
Type=oneshot
ExecStart=/usr/local/bin/livox-ntp-once.sh
# Worst case: 12 x (12 s SNTP poll + 10 s backoff) + 60 s ntpd -q + restart ~10 s.
TimeoutStartSec=600
RemainAfterExit=yes

[Install]
WantedBy=multi-user.target
```

- **`systemctl start` 对已 active 的本 unit 是 NO-OP**（RemainAfterExit=yes 的
  oneshot 特性）：重跑必须 `systemctl restart livox-ntp-once`。
- 校时只向前：RTC 腐到未来时方向门拒跳、保旧纪元（全链一致、绝对时间旧——
  遗留记录见 exp README）。

### 4.1.5 装载并开机自启

```bash
# 本机（把文件 scp 到板端）：
sshpass -p root scp linuxptp.cfg root@10.112.148.37:/etc/linuxptp.cfg
sshpass -p root scp livox-ptp4l.service livox-phc2sys.service \
  root@10.112.148.37:/etc/systemd/system/
sshpass -p root scp livox-ntp-once.service root@10.112.148.37:/etc/systemd/system/
sshpass -p root scp livox-ntp-once.sh sntp_epoch.py root@10.112.148.37:/usr/local/bin/

# 板端（装载 → 禁 ntp → 开机自启 → 启动）：
chmod +x /usr/local/bin/livox-ntp-once.sh
systemctl daemon-reload
systemctl disable --now ntp ntp-systemd-netif.path   # 不铲这个敌手纪元战争必回归
systemctl enable livox-ptp4l livox-phc2sys livox-ntp-once
systemctl start livox-ptp4l
sleep 3
systemctl start livox-phc2sys
```

- 新板部署完建议**整机重启一次**验证自启：`systemctl is-active` 三 unit 直接
  `active`、ntp 两 unit 保持 `disabled`，`/tmp/livox-ntp-once.log` 出现
  `done. step=+…` 行。
- 若板上曾长期跑旧版 unit（没有 `StartLimitIntervalSec=0`），替换文件后先
  `systemctl reset-failed livox-ptp4l livox-phc2sys` 再 start。

## 4.2 上电后 SSH 验证：服务与校时怎么算正常

上电后 SSH 上板（纪元门闩要等 one-shot 只向前拉正或好 RTC 到位再播种，主钟判定
通常出现在上电后约 90s…3 分钟；无网时约 6 分钟兜底），一条命令全查：

```bash
sshpass -p root ssh root@10.112.148.37 '
  echo "== units =="; systemctl is-active livox-ptp4l livox-phc2sys livox-ntp-once; \
  echo "== ntp =="; systemctl is-enabled ntp ntp-systemd-netif.path 2>&1; \
  echo "== ptp0 =="; ls -l /dev/ptp0; \
  echo "== ptp4l =="; journalctl -u livox-ptp4l -n 3 --no-pager; \
  echo "== phc2sys =="; journalctl -u livox-phc2sys -n 3 --no-pager; \
  echo "== one-shot =="; journalctl -u livox-ntp-once -b -n 3 --no-pager 2>/dev/null; \
  echo "== epoch =="; date -u +%s'
```

逐项判据：

| 检查项                     | 健康输出示例                                                                                       | 判读                                                                                                                                                                                                    |
| -------------------------- | -------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `systemctl is-active` 三行 | `active` / `active` / `active`                                                                     | 三行都 active；任何 `inactive(dead)` 见 §4.6 现象二                                                                                                                                                     |
| `systemctl is-enabled` ntp | `disabled` / `disabled`                                                                            | 两项都 disabled（根治件在位）。任何一项 enabled = 纪元战争会回归（§4.6 现象四），立即 `disable --now`                                                                                                   |
| one-shot 日志尾            | `done. step=+49342307s wall=… epoch=1798388980, RTC persisted`                                     | 本次 boot 校时完成、`step` 符号 `+`（只向前）；`hwclock` ≈ 真实时间（RTC 已自愈）。没有此行的可能：boot 未够 ~90s（再等）；无网退场（§3.1，两域同纪元仍可配对）                                         |
| `ls -l /dev/ptp0`          | `crw------- 1 root root 245, 0 ... /dev/ptp0`                                                      | 节点存在；不存在 = eth0 硬件时间戳没起来（`ethtool -T eth0` 查）                                                                                                                                        |
| ptp4l 日志尾               | `ptp4l[993]: [12032.114] selected best master clock ...` 随后 `... assuming the grand master role` | 起服约 3s 内必须出现主钟判定行；之后 offset 稳定在 µs 级（参考 −15µs 量级）                                                                                                                             |
| phc2sys 日志尾             | `phc2sys[995]: [12042.446] CLOCK_REALTIME phc offset   -11 s2 freq    -4 delay   691`              | 持续刷行 = 在纪律；offset 收敛到 ns~µs 级、freq 个位数 ppb。**开机一次性大步进属正常**（纪元对齐步进）；若 offset 持续停在 1e16 ns 级且 freq ±100000000 打满 = 纪元战争（§4.6 现象四）                  |
| `date -u +%s`              | `1798388980`（2026 年真实纪元）                                                                    | 正常收敛后 = 真实纪元（one-shot 拉正后播种，雷达同纪元）。显示旧纪元且两域同纪元 = 无网/方向门拒跳的合法状态，**不影响配对**；若 img/lidar 两流不同纪元 = phc2sys 没在纪律或栈起早了，见 §4.6 现象一/五 |

全部判据通过 = 第 1 层健康，可以起栈。**起栈前务必确认 phc2sys active 且 one-shot
已完成**——phc2sys 不在则两流戳域分离；栈起得比 one-shot 早则相机戳留旧纪元
（相机域锚，§3.3/§4.6 现象五），两者都会让 sync_check 零输出。

## 4.3 起同步栈：`run_sync_all.sh`

### 脚本内容（板端现役原文；仓库同路径文件已与其保持一致）

```bash
#!/bin/bash
#
# RDK X5 雷达-相机-IMU 同步栈统一启动（Mid360s + A1P 双目 + ICM-42688-P）
# 一个 launch 拉起 livox_ros_driver2 + dstereo_cam 两个节点，替代
# run_mid360s.sh + run_dstereo_cam.sh 分启。
#
# PTP 主钟 / 系统时钟纪律由 systemd 服务 livox-ptp4l / livox-phc2sys 常驻
# 管理（开机自启），不在本脚本内启动。雷达自行锁定 PTP 主钟，相机门闩时间戳
# 取自被 phc2sys 纪律后的系统时钟域。
#
# 用法:
#   ./run_sync_all.sh
#   ./run_sync_all.sh --native_width 640 --native_height 400
#   ./run_sync_all.sh --rectify_width 960 --rectify_height 540
#   ./run_sync_all.sh --odr 400
#   ./run_sync_all.sh --gravity 9.80665   # IMU 加速度发布单位变回 m/s²
#   ./run_sync_all.sh --compressed_enable True   # 发布 JPEG 压缩图给 FAST-LIVO2
#
# 参数 (均可省略, 用下方默认值):
#   --native_width --native_height   native 流单目分辨率 (默认 1088x1280 竖屏)
#   --rectify_width --rectify_height rectify 流单目分辨率 (默认 1088x1280 竖屏)
#   --odr                            IMU 输出频率, Hz (默认 200)
#   --gravity                  IMU 加速度每 1g 对应的 m/s² 换算系数 (默认 1.0,
#                                    即加速度直接以 g 为单位发布; 设为 9.80665
#                                    时发布单位变回 m/s²)
#   --compressed_enable        True=每个 combined 帧发布 JPEG 压缩图
#                                    (/camera/*/combined/compressed; 默认 True)
#   --compressed_scale         压缩图降采样系数 0.5/1.0 (默认 1.0; 1.0 全幅走
#                                    NV12 直喂快路径 ~73ms 落进 100ms 网格, 0.5 半幅给 30fps 部署)
#   --jpeg_quality             JPEG 质量 1-100 (默认 85)
#
# 同步部署的其余配置固定写死不暴露: device=A1P、fps=10（帧挂雷达 100ms
# 网格）、timestamp_exposure_start=True（曝光起点对齐雷达）、native/rectify
# 双流均开启、拼接布局均 top_bottom。
# 其它 launch 参数（如网格目标相位 grid_phase_us）仍可不改脚本直接透传覆写。

source /opt/tros/humble/setup.bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/install/setup.bash"
export ROS_DOMAIN_ID=52
# .so 路径无需手写 export：source install/setup.bash 时包的 ament 钩子已把
# install/lib 前置进 LD_LIBRARY_PATH（部署的 libdstereocam/livox SDK 优先于系统旧库）。
# M1 插桩（测试期）：tracker 每 FSYNC 打印 count/dt/measured/period 一行，
# 野值拒绝另打 REJECTED 行；定位 IMU 戳 +2.1s 阶跃根因后关掉此行。
export DSC_TRACKER_FSYNC_DEBUG=0

odr=200                 # IMU output data rate, Hz
gravity=1.0             # IMU 加速度每 1g 对应的 m/s² 换算系数；默认 1.0 即单位 g，设 9.80665 则发布 m/s²
compressed_enable=True  # JPEG 压缩图发布（/camera/*/combined/compressed，供 FAST-LIVO2 等外部消费）
compressed_scale=1.0    # 压缩图降采样系数 0.5/1.0；1.0 全幅走 NV12 直喂快路径（~73ms 落 100ms 网格），0.5 半幅给 30fps 部署
jpeg_quality=85         # JPEG 质量 1-100
native_width=1088       # native eye width
native_height=1280      # native eye height (竖屏)
rectify_width=1088       # rectify eye width
rectify_height=1280      # rectify eye height

LAUNCH_ARGS=""
while [[ $# -gt 0 ]]; do
  case $1 in
    --odr) odr=$2; shift 2 ;;
    --gravity) gravity=$2; shift 2 ;;
    --compressed_enable) compressed_enable=$2; shift 2 ;;
    --compressed_scale) compressed_scale=$2; shift 2 ;;
    --jpeg_quality) jpeg_quality=$2; shift 2 ;;
    --native_width) native_width=$2; shift 2 ;;
    --native_height) native_height=$2; shift 2 ;;
    --rectify_width) rectify_width=$2; shift 2 ;;
    --rectify_height) rectify_height=$2; shift 2 ;;
    *) LAUNCH_ARGS="$LAUNCH_ARGS $1"; shift ;;   # 其余参数透传给 ros2 launch
  esac
done

exec ros2 launch dstereo_cam sync_all.launch.py \
  device:=A1P \
  fps:=10 \
  timestamp_exposure_start:=True \
  native_enable:=True \
  rectify_enable:=True \
  native_stitch:=top_bottom \
  rectify_stitch:=top_bottom \
  odr:="$odr" \
  gravity:="$gravity" \
  compressed_enable:="$compressed_enable" \
  compressed_scale:="$compressed_scale" \
  jpeg_quality:="$jpeg_quality" \
  native_width:="$native_width" \
  native_height:="$native_height" \
  rectify_width:="$rectify_width" \
  rectify_height:="$rectify_height" \
  $LAUNCH_ARGS
```

### 启动与日志解读

SSH 上板后留一个终端前台常驻：

```bash
cd /root/zhikang.zeng/mid360
bash run_sync_all.sh                                            # 默认同步配置（无参）
bash run_sync_all.sh --rectify_width 960 --rectify_height 540   # 手动控制 rectify 分辨率
bash run_sync_all.sh --native_width 640 --native_height 400     # 手动控制 native 分辨率
bash run_sync_all.sh --odr 400                                  # 手动控制 IMU 频率
bash run_sync_all.sh --compressed_enable False                  # 关掉压缩图（省 CPU）
bash run_sync_all.sh --compressed_scale 0.5                     # 压缩图降至半幅（30fps 部署档）
bash run_sync_all.sh grid_phase_us:=250                         # 其余 launch 参数仍可透传
```

按打印顺序应看到以下七个签名（示例数值每次运行略有不同）：

1. **相机节点初始化行**
   `[INFO] [...] [dstereo_cam_node]: device A1P, eeprom hardware, calibration loaded, IMU present (ICM-42607-C)`
   —— 设备/标定/IMU 探测全部通过（IMU 型号是 dsc_init 时经 WHO_AM_I 探测出来的，装机不同会不同）。
2. **网格伺服收敛行**（本仓同步改动的核心动作，开流后立刻出现）
   `[grid-lock] servo attempt=1 phase=217us resid=+33us target=250us ... -> converged`
   —— 曝光起点相位已收敛到格点 +250µs（判据 ±50µs）。`attempt` 从 1 到最多 6；偶见先 `reopen` 后重开再测。
3. **相机发布行**（每 5 秒一行，仿 livox 驱动同款日志）
   `[INFO] [...] [dstereo_cam]: publish FPS: native = 10.0 Hz, rectify = 10.0 Hz, imu = 200.0 Hz`
   —— native/rectify 出帧 10.0 fps、IMU 按 `--odr` 频率；未开启的流与无 IMU 时对应字段不打印。
4. **雷达发布行**
   `publish FPS: lidar = 10.0 Hz, imu = 200.0 Hz`
   —— 雷达驱动正常出点云与 IMU。
5. **雷达 PTP 锁定汇报**（约每 5s 一行）
   `status: Synchronized by PTP!`
   —— 雷达固件确认锁到板端 PTP 主钟。
6. **tracker 调试行**（脚本 `export DSC_TRACKER_FSYNC_DEBUG` 门控：`1` 开例常行、
   `0` 或不设关闭，拒绝行常开）
   `[tracker] fsync#N imu_samples_per_fsync=... fsync_edge_phase=...ms imu_measured_period=...ms imu_estimated_period=...ms accept`
   —— 每 FSYNC 一行，正常应全是 accept；偶尔 `reject`（野值过滤拦下毛刺）也属正常。
7. **压缩图编码行**（压缩流每流每 5 秒打一行，实现见第 7 章）
   `native compressed 1088x2560 q85 jpeg -> 8xx KB in ~5x ms`（rectify 流同款）
   —— 全幅 NV12 直喂编码落在 100ms 网格内（典型 52-80ms）；不打印即 `--compressed_enable` 关闭。

1–3 是相机的（第 3 条每 5 秒一次），4–5 与雷达相关，6 是 tracker（IMU 侧）调试行，
7 是压缩图流（后台线程，不影响 3 的节拍）。1–5 全部出现即第 2 层健康。

## 4.4 观察同步质量：`run_sync_check.sh`

### 脚本内容

```bash
#!/bin/bash
#
# RDK X5 相机<->雷达时间戳同步观察节点（sync_check_node）。
# message_filters::ApproximateTime 把两条 10 Hz 流逐对同步，每配上一对
# 打印一行：img 戳、lidar 戳、delta=图戳-雷达戳（ms）。不做统计、不设
# 阈值，持续打印，操作者直接看戳差并自行判断。
#
# 前置：在另一个终端先起整个同步栈（./run_sync_all.sh）。本脚本只拉
# 观察节点，可随时独立启停，不影响相机/雷达节点。
#
# 话题取 sync_check.launch.py 的 launch 默认值（同步部署配置）：
#   image_topic=/camera/native/combined  lidar_topic=/livox/lidar
# 如需改话题，直接跑
#   ros2 launch dstereo_cam sync_check.launch.py image_topic:=/xxx

source /opt/tros/humble/setup.bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/install/setup.bash"
export ROS_DOMAIN_ID=52
# .so 路径无需手写 export：source install/setup.bash 时包的 ament 钩子已把
# install/lib 前置进 LD_LIBRARY_PATH（部署的 libdstereocam/livox SDK 优先于系统旧库）。

ros2 launch dstereo_cam sync_check.launch.py
```

### 启动与输出解读

在**另一个** SSH 终端：

```bash
cd /root/zhikang.zeng/mid360
bash run_sync_check.sh
```

1. 启动行：
   `[INFO] [...] [sync_check_node]: stamp sync: /camera/native/combined <-> /livox/lidar, printing delta per pair (delta = image stamp - lidar stamp)`
   —— 近似时间同步器就绪，开始配对。
2. 之后**每配上一对打一行**（10Hz，即每秒约 10 行）：
   `[sync] img=1798389089.300245000 lidar=1798389089.300119058 delta=+0.126 ms`
   —— img/lidar 两个戳各自九位纳秒小数，delta = 图戳 − 雷达戳。秒部正常都是
   真实纪元（one-shot 拉正后两者同纪元）；无网保旧纪元的合法路径下两个秒部会
   **一起**变旧（如 1.749e9），只要相同就配对正常。

**判定**：持续出 `[sync]` 行且 `delta` 亚 ms 级（实测典型 −0.31 ~ +0.05 ms，
含雷达固件三帧相位循环的小幅波动）= 相机与雷达时间戳与相位都已对齐。

## 4.5 「雷达-相机-IMU 正常同步」核对清单

三层全部绿，自顶向下逐层确认：

| #   | 层   | 检查                                                           | 通过标准                                                                                                                                                                                          |
| --- | ---- | -------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 1   | 服务 | `systemctl is-active livox-ptp4l livox-phc2sys livox-ntp-once` | 三 active                                                                                                                                                                                         |
| 2   | 服务 | ntp 禁用 + one-shot 完成（§4.2 全查命令）                      | ntp 两项 `disabled`；one-shot 日志出现 `done. step=+…`（只向前）；`hwclock` ≈ 真实时间                                                                                                            |
| 3   | 服务 | ptp4l / phc2sys 日志（§4.2 全查命令）                          | 主钟判定行出现；phc2sys 持续刷 offset 行（ns~µs 级）                                                                                                                                              |
| 4   | 栈   | `run_sync_all.sh` 输出                                         | 相机初始化行 + `[grid-lock] ... -> converged` + 相机 `publish FPS: native = 10.0 Hz, rectify = 10.0 Hz, imu = 200.0 Hz` + `publish FPS: lidar = 10.0 Hz, imu = 200.0 Hz` + `Synchronized by PTP!` + 每流每 5s 的 `xxx compressed 1088x2560 q85 jpeg -> ... in ~5x ms` |
| 5   | 栈   | 四话题 `ros2 topic hz`（IP 同域 52，各测 ~16s）                | native/rectify 的 combined 与 combined/compressed 四话题均 ~10.0 Hz；压缩图 `imdecode` 解出全幅 (2560,1088,3)（§7.3 实测表）        |
| 6   | 栈   | 伺服意外降级                                                   | 极少数情况出 `servo did not converge: ... camera keeps last phase`：保留末次相位继续出流，属设计内降级，相位仍接近目标带（只是没进 ±50µs 判据）                                                   |
| 7   | 观测 | `run_sync_check.sh` 输出                                       | 持续 `[sync]` 行且 delta 亚 ms 级                                                                                                                                                                 |

1、2、3、4、5、7 全绿 = 雷达-相机-IMU 已正常同步且压缩图流满帧：三源同域（PTP 墙钟）、
相机曝光起点落网格 +250µs、雷达帧戳落网格 +246µs（固件天然）、IMU 与相机同沿锁相、
两条全幅 JPEG 压缩流各 10Hz（每流独立编码线程，不挤占 raw/IMU 节拍）。

## 4.6 常见异常与停机

**现象一：sync_check 只有启动行，一条 `[sync]` 都没有，但两流 FPS 照常打印。**
根因：两流戳不同纪元，ApproximateTime 永不配对。两个变体按 §4.2 判据区分：
① **phc2sys 没在纪律**（中途被 kill，或起栈前就没起）→
`systemctl restart livox-phc2sys`，域重合后配对立即恢复，**不用重启同步栈**；
② §4.2 全绿但 img 秒部是旧纪元 = **相机域锚**：栈起得比 one-shot 早（现象五），
重启栈即愈。
预防：起栈前先跑 §4.2 的全查。

**现象二：`systemctl is-active` 出现 `inactive(dead)`。**
看 `systemctl status livox-ptp4l livox-phc2sys --no-pager` 与
`journalctl -u livox-phc2sys -b -n 30 --no-pager` 的尾行：

- 尾行 `failed to open /dev/ptp0` / `No such device`：设备没出现 → 30s 前置等待后
  仍没有 = eth0 硬件时间戳没起来，`ethtool -T eth0` 查 PTP 能力；节点已出现的
  话 `systemctl restart` 即可。
- 出现 `Result: start-limit`：跑的是旧版 unit（缺 `StartLimitIntervalSec=0`），用 §4.1 全文替换 → `systemctl daemon-reload` → `systemctl reset-failed livox-ptp4l livox-phc2sys` → start。
- 出现 `Failed with result 'timeout'` 且 unit 在 `activating (start-pre)` 与 restart 间
  循环：纪元门闩被默认 90s 的 `TimeoutStartSec` 杀掉（有门闩而没有
  `TimeoutStartSec=0` 的 unit 就是这个症状），用 §4.1 全文替换。

**现象三：每次断电重启后必现现象一（img 戳 2026 纪元、lidar 戳 2000 纪元，徽标/检查
常驻 NoSync）。**
旧版（2026-12-25 前）unit 的两个叠加病根：① ptp4l 没有纪元门闩，开机就用手里的垃圾
系统钟（死 RTC，实测 2000-01-01）`phc_ctl set` 播种 PHC → 雷达继承 2000 纪元，而板上的
`ntp.service`（ntpd -g）一两分钟后把系统钟拉正到真实时间 → 相机戳落在真实纪元；
② phc2sys 写了 `Requires=livox-ptp4l`，开机时 ptp4l 首启失败（/dev/ptp0 探测晚于
30s，实测 ptp4l `NRestarts=1`）→ systemd 把 phc2sys 的启动 job 直接**取消**，
`Restart=always` 不会重排被取消的 job → phc2sys 整个开机周期装死（判别铁证：
`NRestarts=0` + 启动时间戳全 `n/a` + boot journal 无 livox 条目）。两域从此差约
26 年（≈8.2 亿秒），ApproximateTime 永不配对。
处置：升级到 §4.1 的 unit（纪元门闩 + 删 Requires + `TimeoutStartSec=0` +
`StartLimitIntervalSec=0` 挪 [Unit]）→ `systemctl daemon-reload &&
systemctl reset-failed livox-ptp4l livox-phc2sys && systemctl restart
livox-ptp4l && systemctl restart livox-phc2sys`。若已在跑的雷达驱动锁的还是旧
纪元戳不回跳，重启一次 `run_sync_all.sh` 即可；下次断电重启由 §4.1 新版 unit +
livox-ntp-once 自愈。更深一层的「纪元战争」（本现象的两个病根补上后仍会在毒
RTC 袭来时发生）见现象四。

**现象四：纪元战争（2026-12-27/28 重启矩阵实锤的「每次重启必坏」元凶，已根治）。**
判别签名：phc2sys active 且持续刷行，但 offset 是天文数字（实测
49338153017399323 ns ≈ 571 天）且 `freq +100000000`（10% 极限拖拽，按实测
~111µs/s 收回需约 15 年，**永不自愈**）；livox 驱动逐行打 `host_time_now`
（秒部 1798xxx = 2026）与 `local_time_now`（1749xxx = 2025）二纪元，却照样报
"Synchronized by PTP!"（驱动只看短时偏移、对纪元盲）；sync_check 零配对。
机制：RTC 内容陈旧（2025 垃圾，此板常态）→ 开机迟到 rtc0 载入烂纪元 → ptp4l 把
PHC 播 2025、雷达锁 2025（此刻三域同纪元，本可配对）→ 板上出厂 enabled 的
`ntp.service`（ntpd -g）网络就绪后把**系统钟**一把 +571 天跳到 2026 → 相机戳
（系统钟域）进 2026、雷达戳（PHC 域）留 2025，域分裂。应急（仅旧板）：
`systemctl restart livox-ptp4l`（拿当前墙钟重播 PHC；雷达数秒内重锁）→
`systemctl restart livox-phc2sys`；方向注意：应急只把主钟**向前**搬，向后搬 =
雷达停发点云（现象五）。**根治** = §4.1.4 的 livox-ntp-once 三件套 +
`disable --now ntp ntp-systemd-netif.path`——**ntp 永不再 enable**（镜像出厂默认
enabled，重刷镜像/换板后必须复查 §4.2 的 ntp 行）。验收：毒 RTC → reboot 零人工，
约 90s 自动贯通全链，起栈 251 对/30s、delta ±0.05~0.21ms（exp 记录 Boot M2）。

**现象五：雷达 0.0Hz 点云停发（雷达单调律）与「栈起早了」（相机域锚）。**
- `publish FPS: lidar = 0.0 Hz, imu = 200.0 Hz`（仅 status 心跳、imu 照发）而
  `Synchronized by PTP!` 照打：PTP 主钟相对雷达内部参考**向后跳**过（如上一段
  运行主钟 2026、本 boot 播种 2025），Mid360 停发点云（tcpdump 实证抑制发生在
  设备内部）；**向前跳恢复**。这正是 livox-ntp-once 内建方向门的原因——**一切
  纪元迁移只能向前**；也说明 ntp 禁了就不能再开（ntpd -g 大跳不分方向）。
- sync_check 零配对而 §4.2 全绿、img 秒部是旧纪元（与 lidar 差 ~4.9e7s）：
  相机域锚（§3.3 第三层）——栈起得比 one-shot 早，墙钟大步进没传到已开流的相机
  戳。配方：起栈前先等 one-shot 完成（§4.2）；已迟到就重启栈（pkill 字符类），
  重开流即采新纪元（Boot K 实测重启后 256 对/30s）。

> 纪元战争的完整实验矩阵（Boot A–M2）、雷达单调律 tcpdump 实证、部署产物 md5 与
> 遗留见仓库 `exp/ntp_epoch_war_fix_r0/`。

**停机**：结束测试时先停观察节点（Ctrl+C），再停栈（Ctrl+C 或 pkill）；pkill 必须
用字符类模式防误杀 ssh 自身，并且「只杀进程」的调用与其它操作分开：
`pkill -f 'dstereo_cam_nod[e]'`、`pkill -f 'livox_ros_driver2_nod[e]'`。
三个 systemd unit 不要动，保持常驻（ntp 保持 disabled）。

部署/诊断的更多分支（雷达不锁、双 ptp4l 实例等）见 skill `x5-lidar-cam-imu-sync`。

# 5 单独启动相机+IMU：`run_dstereo_cam.sh`

不需要雷达的场合（只跑相机双流 + IMU、单独调分辨率/帧率、或排相机链路故障），
不走 §4 的同步栈，用 `run_dstereo_cam.sh` 只起相机节点。
脚本与同步栈共用同一份 `install/` 里的相机 SDK 与同一台相机，所以两脚本的
相机部分**互斥**（见 5.4）。

## 5.1 脚本内容（板端现役原文）

```bash
#!/bin/bash
#
# RDK X5 双目相机 (A1P) ROS2 节点启动脚本 (TROS humble)
# 参照 drtabmap/scripts/run_dstereo_cam.sh，参数对齐 SDK 0.2.0 双流 API：
#   native  流 = 传感器原生分辨率鱼眼图 (VIO 用)
#   rectify 流 = 矫正图 (深度/检测用, 需相机 EEPROM 标定)
# top_bottom = 左目在上、右目在下 (stereonet 输入约定)
#
# 用法:
#   ./run_dstereo_cam.sh
#   ./run_dstereo_cam.sh --rectify_enable True --rectify_width 576 --rectify_height 320
#   ./run_dstereo_cam.sh --device GS130W --fps 30
#   ./run_dstereo_cam.sh --native_stitch none
#   ./run_dstereo_cam.sh --timestamp_exposure_start False
#
# 参数 (均可省略, 用下方默认值):
#   --device --eeprom_file --fps --odr
#   --native_enable --native_width --native_height --native_stitch
#   --rectify_enable --rectify_width --rectify_height --rectify_stitch
#   --log_level
#   --timestamp_exposure_start (True=曝光起点/触发沿, False=曝光中点近似)
#
# 话题 (固定): /camera/native/{left,right,combined}(/camera_info) 原生流
#              /camera/rectify/{left,right,combined}(/camera_info) 矫正流
#              /imu                    IMU (若相机带 IMU)
#
# native_stitch/rectify_stitch 取值: none | left_right | right_left | top_bottom | bottom_top
# rectify_enable True: 双流。主线程同时发布原生流与矫正流。
# rectify_enable False (默认): 仅发布原生流, 适合先验证相机/链路本身。

source /opt/tros/humble/setup.bash
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
source "$SCRIPT_DIR/install/setup.bash"
export ROS_DOMAIN_ID=52
# .so 路径无需手写 export：source install/setup.bash 时包的 ament 钩子已把
# install/lib 前置进 LD_LIBRARY_PATH（部署的 libdstereocam/livox SDK 优先于系统旧库）。

device=A1P              # camera model: GS130W | GS130WI | A1 | A1P | YG_U211A
eeprom_file=            # EEPROM calibration bin: empty = from hardware
fps=30                  # camera frame rate
odr=200                 # IMU output data rate, Hz
timestamp_exposure_start=True # 帧时间戳语义: True=曝光起点(触发沿), False=曝光中点近似
native_enable=True      # native stream: sensor-resolution fisheye
native_width=1088       # native eye width
native_height=1280      # native eye height (竖屏)
native_stitch=top_bottom # native combined layout
rectify_enable=True    # rectify stream (needs calibrated EEPROM)
rectify_width=640       # rectify eye width
rectify_height=352      # rectify eye height
rectify_stitch=top_bottom # rectify combined layout
log_level=INFO          # node log level

while [[ $# -gt 0 ]]; do
  case $1 in
    --device) device=$2; shift 2 ;;
    --eeprom_file) eeprom_file=$2; shift 2 ;;
    --fps) fps=$2; shift 2 ;;
    --odr) odr=$2; shift 2 ;;
    --timestamp_exposure_start) timestamp_exposure_start=$2; shift 2 ;;
    --native_enable) native_enable=$2; shift 2 ;;
    --native_width) native_width=$2; shift 2 ;;
    --native_height) native_height=$2; shift 2 ;;
    --native_stitch) native_stitch=$2; shift 2 ;;
    --rectify_enable) rectify_enable=$2; shift 2 ;;
    --rectify_width) rectify_width=$2; shift 2 ;;
    --rectify_height) rectify_height=$2; shift 2 ;;
    --rectify_stitch) rectify_stitch=$2; shift 2 ;;
    --log_level) log_level=$2; shift 2 ;;
    *) echo "unknown param: $1"; exit 1 ;;
  esac
done

EEPROM_ARGS=""
[ -n "$eeprom_file" ] && EEPROM_ARGS="-p eeprom_file:=$eeprom_file"

exec ros2 run dstereo_cam dstereo_cam_node --ros-args \
-p device:=$device \
-p fps:=$fps -p odr:=$odr \
-p timestamp_exposure_start:=$timestamp_exposure_start \
-p native_enable:=$native_enable \
-p native_width:=$native_width -p native_height:=$native_height \
-p native_stitch:=$native_stitch \
-p rectify_enable:=$rectify_enable \
-p rectify_width:=$rectify_width -p rectify_height:=$rectify_height \
-p rectify_stitch:=$rectify_stitch \
$EEPROM_ARGS \
--log-level $log_level
```

> 注意：脚本注释里 `rectify_enable False (默认)` 是历史遗留文字，实际默认已是
> `True`（以下方变量块为准）。

## 5.2 使用方法

```bash
cd /root/zhikang.zeng/mid360
bash run_dstereo_cam.sh                                  # 默认：A1P 30fps 双流 + IMU 200Hz
bash run_dstereo_cam.sh --fps 10 --odr 200               # 10fps（触发周期整 100ms，无网格伺服，见 5.3）
bash run_dstereo_cam.sh --native_width 640 --native_height 400
bash run_dstereo_cam.sh --rectify_width 960 --rectify_height 540
bash run_dstereo_cam.sh --rectify_enable False           # 只要 native 流
```

参数默认值（板端现役）：

| 参数                                   | 默认                              | 说明                                                      |
| -------------------------------------- | --------------------------------- | --------------------------------------------------------- |
| `--device`                             | `A1P`                             | 相机型号；本场景固定 A1P                                  |
| `--eeprom_file`                        | 空                                | 标定 bin；空 = 读相机硬件 EEPROM                          |
| `--fps`                                | `30`                              | 相机帧率（触发周期 = 1/fps）                              |
| `--odr`                                | `200`                             | IMU 输出频率 Hz（发布 `/imu` 的周期 = 1/odr）             |
| `--timestamp_exposure_start`           | `True`                            | 帧时间戳语义：True=曝光起点（触发沿），False=曝光中点近似 |
| `--native_enable/width/height/stitch`  | `True / 1088 / 1280 / top_bottom` | native 流开关与单目分辨率、拼接布局                       |
| `--rectify_enable/width/height/stitch` | `True / 640 / 352 / top_bottom`   | rectify 流开关与单目分辨率、拼接布局（需相机带标定）      |
| `--log_level`                          | `INFO`                            | 节点日志级别                                              |

话题固定：`/camera/native/{left,right,combined}(/camera_info)`、
`/camera/rectify/{left,right,combined}(/camera_info)`、`/imu`。
环境（domain 52、`install/lib` 优先）与 §4.3 的同步栈脚本同款，脚本自带。
只跑相机不拉 livox 驱动，`run_sync_check.sh` 也不适用（它需要雷达流配对）。

## 5.3 健康签名

启动后按顺序应看到：

1. `[dstereo_cam]: image timestamp semantics: exposure start`
   —— 戳语义参数生效（曝光起点即触发沿）。
2. `[dstereo_cam]: device A1P, eeprom hardware, calibration loaded, IMU present (ICM-42607-C)`
   —— 设备/标定/IMU 探测全过（`IMU present (型号)` = 探测成功，
   `IMU absent` = 探测失败，转到 5.5）。
3. `[dstereo_cam]: native stream 1088x1280 with stitch` / `rectify stream 640x352 with stitch`
   —— 两路开流成功。随后节点每 5 秒打印一行发布频率（仿 livox）：
   `publish FPS: native = 30.0 Hz, rectify = 30.0 Hz, imu = 200.0 Hz`，
   帧率应约等于 `--fps`/`--odr` 值；未开启的流或 IMU absent 时对应字段不打印。
4. `/imu` 话题约 odr Hz：`ros2 topic hz /imu` 观察（默认 200Hz 附近）。
5. **不会出现 `[grid-lock]` 行，属预期**：本脚本不传 grid 参数（节点默认关闭），
   触发仍按 `--fps` 的周期打（`--fps 10` 时周期恰为整 100ms），但相位伺服不跑、
   曝光起点**不**落雷达格点。单独启动要的是自由帧率（如 30fps），不存在网格语义；
   有网格对齐需求走 §4.3 的同步栈。

## 5.4 与同步栈的互斥

`run_sync_all.sh` 与 `run_dstereo_cam.sh` 启动的是**同一个** `dstereo_cam_node`、
打开**同一台**相机，不能同时跑。单独起相机前先确认没有栈进程残留：

```bash
pgrep -af dstereo_cam_nod[e] || echo "no camera node"
```

除相机本体互斥外，IMU 探测也有互斥：IMU 经 I2C（bus 4/6、地址 0x68）探测，
SDK 用 `I2C_SLAVE_FORCE` 打开总线，要求总线上内核绑定的驱动保持空闲。栈进程
还活着时再起第二个相机节点，探测偶发失败、启动行打 `IMU absent`；清空栈后
单独起（多次实测）全部 `IMU present`。所以 5.5 的排查顺序是「先清进程、再怀疑
硬件」。手动确认芯片在位：`i2cget -f -y 6 0x68 0x75` 返回 `0x61`（ICM-42607-C；
芯片挂在 bus 6，bus 4 直读失败属正常，别误判）。

PTP/校时三个 systemd unit（§4.1）与单独相机场景互不影响：跑着即可，相机戳一直
在系统钟域；要不要把系统钟纪律进 PTP 域只影响与雷达的配对。

## 5.5 常见异常

- **`IMU absent`**：① 按 5.4 先 `pgrep` 清残留栈进程再重试；② 仍 absent 时用
  上述 `i2cget` 手动探芯片字节，读不出 `0x61` 再怀疑硬件/接线。
- **帧率与 `--fps` 不符**：确认没有第二个进程打开相机（互斥见 5.4）；
  帧率参数只改触发周期，改完按 5.3 第 3 条的出帧统计核实。
- **只要一路流**：`--rectify_enable False`（只要 native）或 `--native_enable False`。
- **标定读不到**：默认从相机硬件 EEPROM 读；异常时改 `--eeprom_file <标定 bin>` 用文件覆盖。

PTP 服务与同步栈的部署/诊断分支见 §4 与 skill `x5-lidar-cam-imu-sync`。

# 6 长稳量测记录：无线（不接线）方案 62min 连跑（2026-12-29）

对 37 板现役无线（不接线）同步栈做一次连续长时运行量测，回答三个问题：
**能否长时间运行？时间同步是否漂移？雷达-相机同步误差是否始终在 1ms 内？**
摘要：连续 61.9 分钟配对 37,117 对戳差（9.99Hz、零掉对）；戳差斜率
−0.02ppm ≈ 0（不漂）；全程没有一对越过 ±0.3ms（≤1ms 判据 4× 余量）。

## 6.1 背景与启动指令

**被测对象**：现役同步栈（§4），无任何接线——PTP 主钟 + phc2sys 纪律系统钟 +
SDK 网格伺服（grid-lock）。E-D 有线探针的 pps_gpio overlay 已全量回退
（`/sys/class/pps` 无 pps2），纯无线。版本：core so `af486cd1` + 节点
`f3ec65a1`。

**启动指令**（板 37，`ssh root@10.112.148.37`，三个终端）：

```bash
cd /root/zhikang.zeng/mid360

# 终端 1：同步栈（相机 + 雷达，§4.3）——常驻
bash run_sync_all.sh

# 终端 2：戳差观察（本次量测的采集端，§4.4）
bash run_sync_check.sh

# 终端 3（可选）：web 可视化（徽标可旁证同步状态）
bash run_pointcloud_web_viewer.sh
```

量测版采集端（后台 + 日志落盘，本次实际用法；checker 无内置超时，结束靠
§4.6 的 pkill 惯例干净停机）：

```bash
mkdir -p /root/zhikang.zeng/mid360/c3_longrun_1229
setsid nohup bash run_sync_check.sh </dev/null >c3_longrun_1229/check.log 2>&1 &
```

起栈健康签名（§4.5 核对清单全绿后开始计时、观测）——本次实测：

```
[grid-lock] servo attempt=2 phase=242us resid=-8us target=250us -> converged
publish FPS: native = 10.0 Hz, rectify = 10.0 Hz, imu = 199.2 Hz
publish FPS: lidar = 10.0 Hz, imu = 200.0 Hz        (+ 每 5s Synchronized by PTP!)
```

[sync] 行秒部全程 1.798e9（2026 真实纪元）——开机纪元贯通（§4.1.4
livox-ntp-once + 纪元门闩）在本次会话同样成立。

## 6.2 测试过程

**采集**：sync_check_node（§4.4）逐对打印
`[sync] img=<s>.<ns> lidar=<s>.<ns> delta=<±x.xxx> ms`，10Hz；
62min 落盘 37,121 行（37,117 对有效），后端配速 9.99Hz 无掉对。
三条 systemd unit（livox-ptp4l/phc2sys/ntp-once）全程 active。

**分析**：对采集日志做两个正交统计量——

1. **delta 序列**：对时间 OLS（斜率 ms/h 与 ppm）、σ、极值带、越限计数；
2. **网格相位**：img 戳 µs 分量 mod 100ms（触发沿在 100ms 网格的落点）——
   相位若稳定 = 戳速严格等于墙速，是"长期漂移"的最直接探针。

全段总表（n=37,117，span=61.9min，rate=9.99Hz）：

| 量                                       | 值                                                         |
| ---------------------------------------- | ---------------------------------------------------------- |
| delta OLS 斜率                           | **−0.00 ms/h（−0.02 ppm）**                                |
| delta σ（去趋势）                        | 139 µs（= 雷达格内戳抖动）                                 |
| delta 均值 / 极值                        | −0.009 ms ／ −0.250 … +0.234 ms                            |
| \|delta\|>0.3 / 0.5 / 0.75 / 1.0 ms 计数 | **0 / 0 / 0 / 0**                                          |
| img 网格相位 均值 / 带 / 斜率            | 240.8 µs ／ **[239,246] µs（7µs）** ／ **+0.028 µs/h ≈ 0** |

逐 10min 窗（分段稳定性证据；短窗斜率振荡属噪声，交替正负、无趋势）：

| 窗 (min) | n    | delta 斜率 ms/h | delta 带 ms      | 相位 µs | 相位带 µs |
| -------- | ---- | --------------- | ---------------- | ------- | --------- |
| 0–10     | 6000 | +0.016          | [−0.250, +0.232] | 240.8   | [239,245] |
| 10–20    | 5979 | −0.001          | [−0.250, +0.232] | 240.8   | [239,244] |
| 20–30    | 6001 | +0.010          | [−0.250, +0.232] | 240.7   | [239,245] |
| 30–40    | 6000 | +0.009          | [−0.250, +0.234] | 240.8   | [239,246] |
| 40–50    | 6000 | +0.012          | [−0.250, +0.232] | 240.8   | [239,245] |
| 50–60    | 6000 | +0.013          | [−0.250, +0.233] | 240.8   | [239,246] |
| 60–61.9  | 1137 | −0.236          | [−0.245, +0.226] | 240.9   | [239,243] |

收尾：checker 干净停止（`pkill -f 'sync_check_nod[e]'`，chk_procs=0）；
栈+viewer+三 unit 保持运行未动。viewer 徽标同刻旁证（WS 直读）：
`lidar_cam_sync: true, lidar_cam_delta_ms: 0.13`。

## 6.3 测试结论

**1. 能长时间运行 ✅**：61.9min 连续配对零掉对、零断流，栈与观测节点全程稳定。

**2. 时间同步不漂移 ✅**：戳差斜率 −0.02ppm ≈ 0（±0.7ppm 噪声内）；相机触发
网格相位全时段锁死 7µs 带（240.8±3µs），斜率 +0.028µs/h ≈ 0。

**3. 误差始终 ≤1ms ✅**：最坏 −0.250/+0.234ms，37,117 对无一越过 ±0.3ms——
1ms 验收线有 4× 余量，且与运行时长无关。

**相位长期恒定的机理**：触发波形由驱动侧每 1 秒重触发（供应商驱动提交记录所
载的 1Hz retrigger），把触发网格重新对齐到墙秒边界——任何媒体时钟速率偏差都
只能在一个 1 秒窗口内积累、不跨秒累积。因此网格相位长期稳定、戳速长期等于
墙速；本量测的 7µs 相位带是这一机理的运行期直接证据。

**误差预算（实测分解，均为离线项、与运行时长无关）**：

- 雷达格内戳抖动 ±0.25ms 带内（本测 σ=139µs）——硬件下限；
- 启动锚点残差 ≤0.5ms（启动随机误差验收：10 次重启矩阵，2026-12-28，
  全局最坏 424µs）。

**局限**：单板（37）单次连续 ~1h 会话的结论；跨重启与更长时长的行为不在
本量测范围内。原始采集日志留存板端 `/root/zhikang.zeng/mid360/c3_longrun_1229/`。

# 7 压缩图流：NV12→JPEG 直喂实现与测试（2026-12-29）

## 7.1 动机与话题

FAST-LIVO2 等消费端订阅一张图即可多格式解码（CompressedImage 走 cv::imdecode），
但原始路径 cv_bridge 只认 bgr8，读不了本节点发布的 NV12 Image。因此节点为每个
combined 帧直发一张 JPEG 压缩图，与原始话题并存：

| 话题 | 类型 | 默认分辨率 |
| --- | --- | --- |
| `/camera/native/combined/compressed` | `sensor_msgs/msg/CompressedImage` (JPEG) | 1088×2560 全幅 top_bottom |
| `/camera/rectify/combined/compressed` | `sensor_msgs/msg/CompressedImage` (JPEG) | 1088×2560 全幅 top_bottom |

frame_id 沿用对应流。控制参数：`--compressed_enable`（默认 True）、
`--compressed_scale`（0.5/1.0，默认 1.0）、`--jpeg_quality`（默认 85）；
scale 传其它值被节点参数校验拒绝并回落 0.5（打 WARN 日志）。

## 7.2 实现：NV12 → JPEG 的两条路径

**异步线程模型（关键边界）**——同步编码会把单线程 executor 饿死（实测 raw 掉到
12Hz、IMU 掉到 6.6Hz）。落法：

- camera_callback 只 memcpy NV12 进每流最新帧槽（latest-wins，worker 忙时直接
  覆盖旧槽）+ notify；mutex 不进编码
- 每个流一个后台编码线程（共 2 个），槽 ⇄ 工作缓冲 `swap` 乒乓零分配
- **每流独立 tjhandle**：libjpeg 的 setjmp/longjmp 出错恢复非线程安全，两个线程
  共用一个 handle 时 A 线程的 jmp_buf 被 B 覆盖，出错 longjmp 进失效栈帧 → glibc
  直接 abort（板端实测 `*** longjmp causes uninitialized stack frame ***`，exit -6）。
  独立 handle 根治。析构先 notify+join 全部线程再 release_stream/tjDestroy
- 参数 `compressed_scale`/`jpeg_quality` 在每个 combined 帧上即时生效

**scale=1.0（sync 部署默认）——NV12 平面直喂**：

1. 把 NV12 交织的 UV 区剥离成独立 U/V 平面（各 w/2 × h/2，步长 w/2）——纯内存搬移；
2. `tjCompressFromYUVPlanes(handle, {Y, U, V}, w, {w, w/2, w/2}, h, TJSAMP_420,
   quality, TJFLAG_FASTDCT)`——turbojpeg 直接吃 YUV 平面，**整体跳过 BGR 转换**。
   板端实测单帧 52–80ms、677–839KB（旧 BGR 管线的 0.5 半幅≈35ms、全幅 118–142ms，
   快路径全幅只比旧半幅贵约一倍，才让 10Hz 网格装得下）。

**scale=0.5（30fps 部署档）**——2×2 箱式 BGR 降采样 + `tjCompress2`，544×1280
约 35ms。`run_dstereo_cam.sh`（30fps）默认 `compressed_enable=False` 不变，需要时显式开。

## 7.3 测试结果（37 板，2026-12-29）

起栈：`run_sync_all.sh` 无参（即 enable=True / scale=1.0 / q85，native 与 rectify
均为 1088×1280）。四个 combined 话题逐次 `ros2 topic hz` 测 ~16s：

| 话题 | 实测频率 | 分辨率验证 |
| --- | --- | --- |
| `/camera/native/combined` | 10.001 Hz | 原始 1088×2560 |
| `/camera/rectify/combined` | 9.999 Hz | 原始 1088×2560 |
| `/camera/native/combined/compressed` | **10.011 Hz**（26s 稳态窗） | cv2.imdecode 解出 **(2560, 1088, 3)** 全幅 |
| `/camera/rectify/combined/compressed` | 10.006 Hz | cv2.imdecode 解出 **(2560, 1088, 3)** 全幅 |

要点：

- **两路压缩与两路原始全部跑满 10Hz**，达成「compressed 也是 1088×1280 全分辨率」
  的要求（无半幅）。启动后最先一帧编码约 80ms 属首帧分配瞬态，之后稳态 ~52–68ms；
  首次测量曾得 9.922Hz（128 样本里落 1 帧）即此瞬态所致，长窗复测 10.011Hz。
- **raw/IMU 节拍完全不受压缩负载影响**：相机 `native=rectify=10.0 Hz, imu=199.2 Hz`、
  雷达 `lidar=10.0 Hz, imu=200.0 Hz`、PTP 锁定全程不变（编码在独立后台线程）。
- 容量模型（供调参参考）：压缩 Hz ≈ 每帧编码耗时倒数 ÷ 流数。v1 单 worker + BGR
  管线全幅只能 4.2Hz/流；v2 每流 worker + YUV 直喂后 10Hz 源双流全幅满覆盖。
- 停机干净：相机节点 `process has finished cleanly`、无 core；三 unit 存活。
  livox 节点 TERM 退出 exit -11 是既有驱动退出怪癖（SDK deinit 后段错误），与本特性无关。
- 编码日志签名：`native compressed 1088x2560 q85 jpeg -> 838 KB in 53.0 ms`（每流每 5s）。
