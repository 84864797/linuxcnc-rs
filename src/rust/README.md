# LinuxCNC 全栈 Rust 迁移

以 2.9.10 的公开接口和行为作为对照。现有 C、C++、Python 用于过渡和回归测试。每个模块分别记录“可独立编译”“通过对照”“接入仿真”“接入默认构建”四种状态。

| 子系统 | 当前实现和范围 | 验证重点 |
| --- | --- | --- |
| 刀路预览 | Rust 存储、坐标变换、圆弧离散、范围、路程、九轴绘制、停顿与选取高亮已接入 | 真实解释器、Mesa 离屏对照及 Xvfb 中的 AXIS 文件切换和点击选取通过 |
| 运动控制 | 默认 USPACE motmod 的命令处理、关节指令、主轴控制和伺服输出计算由 Rust 执行，C 对接模块和 HAL 接口 | 离线对照、三轴回环和 AUTO 仿真已通过，实时最坏执行时间待测 |
| 轨迹规划 | 已离线验证队列、插补、换段、抛物线混合、XYZ 过渡段自动入队、可选逐轴约束、短直线合并、有界前瞻、反向历史回退、主轴等待与同步、攻丝、同步 IO 和主循环 | Rust 队列、过渡参数、裁剪、插补、非同步段的单周期速度及抛物线混合速度计算已通过独立 tpmod 和无界面 G 代码仿真，待验证更多刀路及实时性 |
| 回零 | [Rust 回零状态机](homing/src/lib.rs) 处理单关节、分组、同步、开关和索引、旋转轴解锁、取消和解除回零 | 15 种场景逐周期对照，另有同步顺序和解除回零单元测试 |
| 运动学 | XYZAC、XYZBC、CoreXY、Rotatekins、5axiskins 的正逆变换和 trivkins 的 identity 变换、公共坐标/关节映射已接入 Rust，C 保留插件接口、HAL 和生命周期。GenSerKins、GenHexKins、PumaKins、ScaraKins 等机器人算法仍由 C 提供 | 多轴同步和运动学切换 |
| 解释器 | 预览桥增加批量接口，RS274NGC 语义仍由 C++ 实现 | 官方解释器测试、模态状态、宏、参数文件、刀补和重映射 |
| 任务、IO、通信 | tooldata 的刀具表行解析、格式化、load/save 与索引查找已接入 Rust（mmap/NML 存储与 DB 进程协议仍为 C++）；INI 扫描、轴与关节参数、主轴速度、轨迹配置和 HAL 变更判断已接入 Rust；io/ioV2 的输入采样、换刀握手、abort/estop、命令派发与刀具表修改已接入 Rust（NML/HAL/INI/主循环外壳仍为 C++）；task 的执行状态机、pre/post 判定、系统命令解析与执行、任务模式/状态机（SetMode/SetState/Abort/StateRestore/Update 状态判定）、readahead/MDI 辅助状态机（checkInterpList、readahead_reading/waiting、mdi_execute_abort/hook、allow_while_idle_type）、emcTaskPlan 调度状态机、emcTaskIssueCommand 命令派发及 emctask.cc 的 plan/解释器适配函数已接入 Rust（NML 字段提取/emc* ABI 桥在 src/emc/task/task_rust_bridge.cc，解释器 pinterp/canon 桥在 src/emc/task/task_rust_interp_bridge.cc；解释器加载、用户 M 代码、NML/Python 接口与主循环仍为 C++）；NML 待移植 | 状态机、命令序号、错误传播和 ABI |
| RTAPI、HAL 和驱动 | 待移植实时层、组件、HostMot2、hm2_eth 等 | 线程周期、共享内存、引脚与参数、看门狗、断连 |
| 用户界面和工具 | 待迁移 AXIS、GMOCCAPY、QtVCP、配置及诊断工具 | 原配置兼容、事件循环、扩展脚本和安装升级 |

## USPACE 运动模块的实现边界

默认构建把 Rust 内核链接进原有的动态模块。启动、HAL 引脚和 RTAPI 注册、共享内存布局、外部运动学调用、消息输出以及部分配置和状态读写仍使用 C。打包脚本检查下列八个模块均已安装。

- `motmod.so` 由 [setup.rs](motion/src/setup.rs) 安排启动顺序和插补周期，[dispatch.rs](motion/src/dispatch.rs) 处理命令路由、点动与回零互锁和主轴选择，[bounds.rs](motion/src/bounds.rs) 检查轴与关节终点。命令编号在 C 侧做编译期检查。
- `tpmod_rust.so` 直接使用 Rust 的几何、速度、队列和周期计算。删除了原有 tc.c、blendmath.c、spherical_arc.c 和链接时的函数重定向。非有限的周期、速度、加速度和位置请求会被拒绝。
- `homemod.so` 保留 0–25 的 HAL 状态编号。回零开关、索引、限位和同步组通过固定大小的关节数据交互。混合正负序号的同步组按序号绝对值匹配，避免后处理的正序号关节被错误清除同步标记。越界的关节号不会进入状态数组。
- `xyzac-trt-kins.so` 和 `xyzbc-trt-kins.so` 共享 [TRT 正逆变换](kinematics/src/trt.rs)。参见[插件差分测试](../../docs/rust-migration/P1-01-trt-kinematics.md)。
- `corexykins.so` 和 `rotatekins.so` 分别使用 [CoreXY](kinematics/src/corexy.rs) 和 [Rotatekins](kinematics/src/rotate.rs) 正逆变换。参见[插件差分测试](../../docs/rust-migration/P1-02-corexy-rotatekins.md)。
- `5axiskins.so` 使用 [桥式铣床 s2r](kinematics/src/bridge5.rs) 计算球坐标偏置，每次调用读取 `pivot-length` HAL 引脚。参见[插件差分测试](../../docs/rust-migration/P1-03-5axiskins.md)。
- `trivkins.so` 与 `kins_util.c` 共享 [坐标/关节映射](kinematics/src/mapping.rs)：坐标字母解析、主关节选择和重复关节展开在 Rust 中完成，映射状态固定在 C 侧并只建立一次。`genhexkins.so`、`genserkins.so`、`scarakins.so`、`pumakins.so` 及上述 switchkins 插件通过 `kins_util.o` 使用同一实现。参见[插件差分测试](../../docs/rust-migration/P1-04-trivkins-mapping.md)。

开发验证使用独立软件回环，覆盖 XYZ 回零、点动、限位、故障、G64、G33、G33.1、探针和外部偏置。非实时 POSIX 环境的最终联测中，用户态任务循环有两次超过 50 ms，最长约 81.4 ms。该结果不能用于推断实时伺服周期或实机性能。

- `libtooldata.so.0` 的刀具表行解析、格式化、load/save 和索引查找使用 [tooldata](tooldata/src/lib.rs)；mmap/NML 存储和刀具数据库进程协议仍为 C++。参见[差分测试](../../docs/rust-migration/P2-01-tooldata.md)。
- `liblinuxcncini.so.0` 的 INI 扫描（section/tag、重复 key、续行、注释、错误码、`%i`/`%lf` 与枚举映射）使用 [inifile](inifile/src/lib.rs)；C++ 保留 `IniFile` 类、文件锁、异常、boost lexical_cast 与上层配置解析。参见[差分测试](../../docs/rust-migration/P2-02-ini.md)。
- `io` 与 `iov2` 的 IO 状态机（HAL 输入采样、v1/v2 换刀握手、`toolchanger` fault/abort/start-change、refresh 状态动作、全部 IO 命令派发、`load_tool`/`reload_tool_number`、初始化和刀具表修改）使用 [io](io/src/lib.rs)；NML/HAL 注册与主循环、INI 读取和 tooldata 桥接保留 C++。参见[差分测试](../../docs/rust-migration/P2-03-io.md)。
- `milltask` 的执行状态机（`emcTaskExecute` 的 ERROR/DONE/等待 motion、IO、延时、spindle 定向、系统命令、单步门控）、pre/postconditions 判定、`argvize` 与 `emcSystemCmd` 使用 [task](task/src/lib.rs)；NML 消息、解释器列表、`emcTaskIssueCommand`、`emcTaskPlan`、任务状态/接口和主循环仍为 C++。参见 [P2-04 文档](../../docs/rust-migration/P2-04-task.md)。
- `milltask` 的任务模式/状态机（`determineMode`/`determineState`、`emcTaskSetMode`/`SetState`、`emcTaskAbort`、`emcTaskStateRestore`、`emcTaskUpdate`）也使用 [task](task/src/lib.rs)；解释器对象、NML 命令、`emcTaskPlanInit`/`emcTaskPlan*` 接口与主循环仍为 C++。
- `milltask` 的 readahead/MDI 辅助状态机（`checkInterpList`、`readahead_reading/waiting`、`mdi_execute_abort/hook`、`allow_while_idle_type`）也使用 [task](task/src/lib.rs)；解释器 plan 接口、`interp_list`/MDI 队列与主循环仍为 C++。
- `milltask` 的 `emcTaskPlan` 调度状态机（状态/模式/解释器状态/命令类型嵌套分派、STEP/RUN/EXECUTE、MDI 队列、错误提示）也使用 [task](task/src/lib.rs)；`emcTaskIssueCommand`、NML 字段提取与解释器/主循环接口仍为 C++。
- `milltask` 的 `emcTaskIssueCommand` 命令派发也使用 [task](task/src/lib.rs)：Rust 负责全部命令类型分派和状态副作用；C++ 的 `task_rust_bridge.cc` 只做 NML 字段归一化与 emc* 函数 ABI 调用（97 个薄桥），不保留旧 switch。
- `milltask` 的 `emctask.cc` plan 适配函数（wait 标志、optional stop/block delete、synch、open/read/execute/close/reset/line/level/command、abort cleanup）也使用 [task](task/src/lib.rs)；`task_rust_interp_bridge.cc` 仅调用 `pinterp`/canon ABI，解释器加载与错误打印初始化仍为 C++。

自定义组件若直接包含本仓库的 homing.c，需同时链接由 [homing/module.mk](homing/module.mk) 构建的 `objects/homemod_rust.o`。历史 C 对照文件只供开发测试使用，用户安装不依赖 Git 历史。

## 运动计算的离线验证

从仓库根目录运行，使用 rustup 管理的 Rust 1.100.1（Edition 2021）、Python 3 及 GCC。项目根目录的 `rust-toolchain` 固定版本，首次运行前执行 `rustup toolchain install 1.100.1 --profile minimal`。工作区默认测试 homing、motion、kinematics、planner、tooldata、inifile、io 和 task，PathView 图形库依赖 Linux GL。

```sh
cargo test --locked --offline --manifest-path src/Cargo.toml
```

可选的 C 对照测试需要完整 Git 历史中的旧版本。以下命令把参考文件提取到临时目录，常规构建无需此步骤。

```sh
ref=$(mktemp -d)
git archive 90dfb71701bf30732e52ad75d0a4df07f584f6b6 src/emc/tp src/emc/kinematics/cubic.c src/emc/motion/simple_tp.c src/emc/motion/control.c src/emc/motion/homing.c | tar -x -C "$ref"
export LINUXCNC_REFERENCE_SRC="$ref/src"
sh src/rust/test-debian12.sh
sh src/rust/planner/tpmod/test.sh
```

对照程序将同一个 C 测试入口分别链接到历史版本的算法和 Rust 目标文件。两个版本共用 simple_tp.h 和 cubic.h。离线编译用系统数学库代替 RTAPI 数学头，未调用 HAL。每个周期比较位置指令、速度、位置、活动标志、样条系数、位置与一至三阶导数等。测试覆盖 50000 个周期，包括变周期、变限速、停用、反向、队列耗尽、偏移和清空。

SimpleTp 处理自由关节、轴点动和外部偏置的单轴运动，Cubic 把轨迹点转换成关节位置、速度和加速度。USPACE 的常规 `motmod.so` 链接 Rust Cubic 和 SimpleTp，沿用原有 C 结构体布局和运动控制调用接口。
自由关节点动、协调运动和轴点动的关节位置、速度与加速度指令更新，也由 Rust 执行。逆运动学计算通过 C 接口调用。Rust 将整组关节目标校验后再写入插补器，并在输出阶段判定关节软限位。Rust 也计算关节位置反馈、跟随误差、丝杠补偿和反向间隙滤波。离线对照涵盖 8,000 个反馈与补偿周期。 关节故障锁存、使能与模式切换、探针状态机和关节手轮也已由 Rust 执行。 轴点动与外部偏置、进给倍率、全局故障、伺服周期调度，以及命令确认和常用运行控制也已接入 Rust。

常规 `motmod.so` 由 Rust 校验直线、圆弧、探测和刚性攻丝命令是否可以入队，并处理入队结果。被忽略的零长度进给会保留待处理的主轴到速等待。轨迹规划器入口、外部运动学和 HAL 读取通过 C 接口调用。

单关节点动、主轴命令与索引握手、丝杠补偿表录入、各运动模式的关节指令调度以及电机输出和关节状态计算也已接入默认构建。软件回环用同一组命令检查 C 对照和 Rust 模块，包括主轴反向限速、增减速、定向、制动，以及拒绝越界轨迹和已触发的探测命令。

## 多轴规划的离线验证

planner/compare.py 使用原版 tcq.c 以及从 tc.c、tp.c、blendmath.c、spherical_arc.c 和 _posemath.c 提取的计算函数或代码片段。两边使用同一份 C 头文件和输入。queue_adapter.c 传递轨迹段大小，bridge.c 负责数值快照，避免在 Rust 中复制几何联合体的布局。打包脚本先运行测试，再构建 LinuxCNC。

| 对照范围 | 输入与检查内容 |
| --- | --- |
| 22,332 次队列操作 | 8 种容量，满队列、回绕、反向历史、批量移除、同步 IO 数据复制 |
| 100,000 个周期 | 预先给定倍率调整后的速度，比较梯形与斜坡算法、正反向位移、速度、加速度及减速标志 |
| 12,000 组拐角参数 | 容差、过渡半径、修剪距离、弧长、限速、短段合并及同步 IO、主轴等待等禁止合并条件 |
| 9,888 条前瞻记录 | 500 组队列的反向速度规划及提前终止条件 |
| 12,120 个几何点和 12,120 个九轴位置 | 比较几何求值以及 XYZ、ABC、UVW 插值结果 |
| 24,830 个连续周期和 880 次换段 | 80 条路径，每条 12 段，覆盖纯直线和直线与相切圆弧交替的路径。另以 1e-12 容差逐轴检查相邻段端点，并检查精停段是否提前切换 |
| 5,151 个抛物线混合周期 | 72 组直线交接，检查两段进度、速度、混合标志和合成位置，覆盖倍率、暂停及恢复 |
| 12,000 个主轴反馈样本 | 速度同步、位置同步、启动追速、偏移修正、下一段进度补偿和同步速度传递 |
| 240 个攻丝样本 | 24 组预设进度和反馈序列，检查两次换向、退刀路径、最终定位和退出同步 |

| 6,038 次 tpRunCycle 调用 | 56 组场景，覆盖 2 或 8 个主轴到速、索引、旋转轴解锁与重锁、暂停、中止、反向同步拒绝、刚性攻丝、直线与圆弧混合、九轴累计位置和剩余距离 |
| 208 次数字和 104 次模拟输出 | 以记录回调代替硬件，检查通道、时机、顺序、值和单次触发 |
| 540 组三维直线拐角 | 由给定的半径、修剪距离和夹角生成过渡圆弧，对照圆心、端点、切向、长度与采样位置。另用 13 条路径验证带前导直线或独立圆弧的累计位置，覆盖 0 和 10 Hz 斜坡截止频率 |
| 16 组换向路径 | 9,332 个周期，正向运行、暂停、跨段回退、再次暂停并正向走完。验证运动中和等待主轴时拒绝换向 |
| 7,200 组交接计算 | 直线接圆弧、圆弧接直线和圆弧接圆弧各 2,400 组，比较返回码及成功时的圆心和两段修剪量 |
| 2,048 组尺寸调整 | 每组分别调整直线长度和圆弧角度，覆盖固定起点或终点、变半径、过短段及螺旋线拒绝条件 |

三维直线拐角要求前后段共享端点。对零半径、共线、接近零角和精确半圆等退化输入，Rust 构造器返回错误。以上修剪对照从给定的过渡参数开始。自动入队另用独立集成测试验证。

主循环对照直接提取原版 tpRunCycle，使用模拟状态与反馈。runtime.rs 处理每周期最多三个轨迹段，bridge.c 负责转换快照、回写并调用 Rust 队列。测试按位比较选取的浮点字段，不检查 pmErrno。保持原版 tcqPopBack 在队列已满时保留 allFull 的行为。攻丝的上次主轴位置由每个规划器实例保存。

原版 tpToggleDIOs 的掩码使用 1 << i，不能作为 32 位及以上移位的可靠基准。C 对照配置 6 个数字通道和 4 个模拟通道。Rust 使用 64 位掩码，另以单元测试验证通道 32 和 63。尚未验证完整三维相交几何、主轴闭环、实时调度或硬件输出。

## 自动过渡与周期接口

在仓库根目录运行 `python3 src/rust/planner/compare.py --archive /tmp/liblinuxcnc_planner_sim.a`。需要 rustc、GCC 和 ar。测试通过后才导出当前平台的仿真静态库。头文件为 `planner/runtime.h`，完整调用示例见 `planner/enqueue_test.c`。静态库含同名队列和几何符号，应在独立仿真进程中使用。

1. 将 TP_STRUCT 清零，设置 cycleTime（秒）、vLimit、currentPos 和 nextId。用 tcqCreate 绑定预分配的队列，调用 runtime_init 并传入 sizeof(Runtime) 和 PLANNER_ABI_VERSION。所有调用由同一线程串行执行。
2. runtime_enqueue 接收已初始化的直线或圆弧 TC_STRUCT。它检查九轴起点，尝试在未开始的队尾与新段间插入圆弧。预留反向历史空间，容量不足时返回失败并保留原队列。调用方应检查返回码再读取 mode。相切、抛物线和圆弧分别对应 TANGENT_SEGMENTS_BLEND、PARABOLIC_BLEND 和 ARC_BLEND。
3. 在周期前更新 Runtime 的倍率、主轴反馈、到速、索引与解锁输入。默认 IO 回调为空操作，测试回调必须有界且不可重入。runtime_cycle 接收配置周期（纳秒）并输出 PlannerStatus。负返回码时不得使用本次输出。runtime_command 处理暂停、恢复、中止。runtime_direction 在静止且未等待主轴时切换方向。

### 2026-12-22 进度和限制

早期 Debian 12 amd64 回归使用 rustc 1.63.0、Cargo 1.65.0、Python 3.11.2 和 GCC 12.2.0。提交 `665380b` 修复了运动模块的 `core::fmt` 链接错误。在 `c275d8b` 上，14 项单元测试和 50,000 周期运动对照通过，规划器链接时首次失败于 `planner_item` 的 `core::panicking::panic` 引用。将队列索引取余改为 `checked_rem` 后，全部离线测试通过，包括 22,332 次队列操作和 100,000 个规划周期。使用 rustup 安装的 rustc 和 Cargo 1.100.1 也通过了同一套离线测试。

ABI 已升至 2。请使用本次的头文件重新编译调用方。初始化后可在队列和反向历史均为空时调用 `runtime_configure`，传入 `PlannerLimits`。速度和加速度依次对应 X、Y、Z，单位为机床单位/秒和机床单位/秒²，必须为有限正数。

- 默认使用段级限制。显式配置逐轴限制后，直线按方向分量限速，定半径圆弧和过渡弧按平面投影限速并为向心加速度留出余量。该模式只接受非同步 XYZ 直线和定半径平面圆弧。非相切拐角无法生成过渡圆弧时停车。不可修改的抛物线队尾会拒绝新段，调用方需检查返回码。
- `gap_cycles` 默认 4，设为 0 可关闭合并。若裁剪后直线按规划速度通过所需时间短于阈值，就把余长并入过渡弧的直线部分。带同步 IO、等待到速或已与前段混合的直线保留独立记录。
- `depth` 默认 50，可设 1 至 256。成功入队后从队尾逐对回算，遇到执行中或同步段停止。使用固定大小的临时记录。该流程尚未验证与上游所有在线规划行为一致。

在仓库根目录运行 `sh src/rust/test-debian12.sh`。默认只运行 Rust 单元测试。设置 `LINUXCNC_REFERENCE_SRC` 后另行对照历史版本。

## LinuxCNC 2.9.10 独立 tpmod 对照

按上文设置 `LINUXCNC_REFERENCE_SRC` 后，在仓库根目录运行 `sh src/rust/planner/tpmod/test.sh`。需要 GCC、binutils、Rust 和常用 Linux 命令行工具。脚本使用仓库的 2.9.10 源码和头文件，按 USPACE 的导出记录生成符号表。通过后，两个模块位于 `src/target/tpmod-sim/{c,rust}/tpmod.so`，可用 CARGO_TARGET_DIR 更改输出根目录。

- C 基线由历史源码构建。当前 `tpmod_rust.so` 仅链接模块入口、C 接口和 Rust 规划内核，直接调用 Rust 几何计算。
- Rust 负责过渡容差、半径与速度计算、短段合并判定，以及直线接圆弧、圆弧接直线、圆弧接圆弧的过渡圆心和两侧裁剪量。直线以长度裁剪，圆弧以弧度裁剪。pmCartLineStretch 和 pmCircleStretch 也使用 Rust。适配器只读取该组合实际初始化的几何字段。
- Rust 通过 arcPoint、arcTangent 和 arcLength 计算球面过渡弧的位置、切向与总长，pmCartLinePoint 计算直线位置。过渡弧位置计算覆盖合并后保留的前导直线。普通圆弧的初始化、弧长拟合、螺旋总长、进给距离转角度和角度转 XYZ 位置也由 Rust 计算。Rust 根据轴加速度约束完成拐角限速，选择近切向、抛物线和球面过渡弧，并处理构造失败后的回退。Rust 的统一构造流程处理四种线弧配对，负责共面检查、裁剪、圆弧重新拟合、切向校验、短前段合并和过渡弧入队。交接处的局部几何、凸凹性以及 XYZ 速度与加速度向过渡平面的投影也由 Rust 计算。C 提供各轴上限和配置值。两版均由 tpCreate 提供 TC_STRUCT 存储。当前对照检查位置、几何和返回值，不验证 posemath 的全局 pmErrno。
- Rust 计算进给倍率、目标速度、末速度和切向加速度上限，并复用离线的梯形与斜坡计算更新非同步段及 G95、G33、G33.1 同步段的段内速度、进度和末段减速标志。

- 两个独立进程调用模块导出的 tpAddLine、tpAddCircle 和 tpRunCycle。每组连续加入 320 段交替 XY 短线及一段带额外一圈的 450° 圆弧（turn=1），检查队列环绕、暂停、恢复、每周期位移和最终位置。比较导出名称及每周期的返回值、执行 ID、深度、XY 位置、速度和数字输出次数。
- 过渡弧开启时为 10,486 个周期，关闭时为 11,291 个周期。此用例有 8 次 tpSetDout 请求。原版在启用过渡弧时把同步输出复制到过渡弧，产生 16 次回调。当前 C 和 Rust 模块均只触发 8 次。带待执行同步 IO 的段无法被消耗。裁剪后仍由原段执行输出，插入的过渡弧没有待执行输出。

另有一组与 corners.ngc 对应的 32 段阶梯刀路。在 1 ms 周期下，1,673 个周期的两版记录逐字节一致，到编程折线的最大距离为 0.001414192 mm，低于 0.002 mm。两条数字输出指令和两条模拟输出指令各执行一次，数字电平变化 2 次。前三组共 23,450 条记录。

混合刀路由直线、两个半径为 0.2 mm 的四分之一圆和直线组成，正反向各运行一次。测试要求每处连接均插入球面过渡弧，检查两根直线和两个圆弧都被裁剪。正向 2,140 个周期、反向 2,137 个周期，最大偏差分别为 0.001354038 和 0.001343150 mm，均在 G64 P0.002 以内。加上六条过渡几何记录，合计 27,733 条记录，两版逐字节一致。

新增非共面直线接圆弧和半径 0.0000003 mm 的极短圆弧用例，均保留两条原始轨迹段并到达终点。极短逆时针用例复现了 2.9.10 的 pmCircleInit 方向错误。叉积与法向量的点积具有长度平方量纲，旧代码把它和距离容差比较，将该四分之一圆当成了 270°。改为按符号判定方向，同点整圆仍由后续的平面端点距离检查识别。

新增四组普通圆弧对照，覆盖顺时针整圆、逆时针 810° 圆弧、半径增大的逆时针螺旋和半径减小的顺时针螺旋。按周期核对扫角、半径、Z 位移和终点。C 与 Rust 共 33,902 条记录逐字节一致。

单直线测试在 1 ms 周期下，将请求速度 0.8 限制至 0.5 mm/s，再将进给倍率降至 25%，验证 0.2 mm/s 稳态、暂停保持和恢复限速。完成场景检查到达终点，中止场景检查受控减速和队列清空。两场景共 2,393 个周期，纳入后全部 36,295 条 C/Rust 记录逐字节一致。

抛物线混合的两段限速、容差限幅、合成速度估算和下一段临时目标速度由 Rust 计算。Rust 计算两段的可达速度、切向加速度和交接角，并负责混合调度、换段和同步 IO 的触发时序。C 提供共享状态和 HAL 回调。禁用过渡弧的两段直线用例确认实际发生重叠，覆盖重叠区暂停、保持及恢复和两次数字输出。加入该用例后，C/Rust 共 37,721 条记录逐字节一致。两版也通过 [parabolic.ngc](planner/motmod/parabolic.ngc) 的 G64 自动运行，观察到拐角处两轴同时运动，DOUT0 依次为 0、1、0。

段末判定也使用 Rust。它计算当前位置是否已到终点、是否需要在下个周期中拆分两段、前段所需时间和交接速度。C 根据结果更新队列、执行状态和同步 IO。2.9.10 原先在更新下一段之后比较两段用时，此时下一段的用时可能已重置。修复后使用更新前分配的时间，前段占 0.70 ms 时下一段的写回调推迟到下一周期，前段占 0.26 ms 时仍在换段周期执行。两项用例共 1,412 条记录，累计 39,133 条 C/Rust 记录逐字节一致。

在线前瞻的速度计算接入 Rust，包括对未定长尾段的保守末速度、已定长段的反向可达速度、相切限速和周期采样限速。8 段连续短线用例在每次入队后对照规划状态。2 µm 尾段先将前一段的计划末速度限制到 0.2 mm/s，继续入队后重新规划。执行中的首段超过 25% 后，入队更新保留其末速度。加入这项用例时，C/Rust 共 39,515 条记录逐字节一致。

G95 主轴速度同步已接入 Rust。以主轴反馈转速的绝对值乘每转进给量，并按原版算法扣除重叠段进度。C 读取反馈、处理状态并将结果传给下一同步段。新增 1,279 个周期覆盖正转、停转、反转、暂停恢复、进给倍率和退出同步。C/Rust 共 40,794 条记录逐字节一致。无界面 AUTO 运行 spindle-velocity.ngc，以软件模拟 10 转/秒反馈，验证 G95 F0.04 的 0.4 mm/s 轴进给及切回 G94 后的终点。

G33 主轴位置同步复用 Rust 的启动追速、相位偏移和随动误差修正，并使用 Rust 周期更新与段末判定。C 负责选择主轴、处理到速与编码器索引握手及传递下一段的目标速度。独立测试覆盖正反转、索引前保持、追速、停转、恢复跟踪及终点，累计 42,430 条 C/Rust 记录逐字节一致。

G33.1 刚性攻丝复用 Rust 的阶段判断、位置同步与周期计算。C 按阶段切换下达主轴反转指令、构造回退和最终定位直线、切换同步状态。反转检测的编码器历史保存在各自的攻丝段。独立模块以两个主轴方向和两种反转倍率验证攻入、等待实际反转、回退、恢复原转速和回到起点，累计 45,052 条 C/Rust 记录逐字节一致。

规划器直接调用 Rust 的 planner_pose，根据当前进度返回直线、普通圆弧与螺旋、球面过渡弧和刚性攻丝的 XYZ、ABC、UVW 位置。取起点和终点也使用同一入口。几何计算失败时返回错误，不再进入旧 C 计算分支。新增四段用例，逐周期核对联动直线、联动螺旋、纯 ABC 和纯 UVW 运动的九轴位置及各段终点。累计 46,554 条记录逐字节一致。离线回归还验证未知段类型返回错误并保留输出位置。

同步输出复用 Rust 的记录暂存、入段、清空和单次触发逻辑。C 提供配置通道数和硬件回调，并继续在换段或混合周期决定由哪段触发。修复原版用 32 位移位操作 64 位掩码的问题，越界通道返回失败。新增独立高位通道用例验证四次数字和三次模拟回调，累计 46,561 条记录逐字节一致。Rust 也负责等待主轴到速、等待索引以及中止时能否清空队列的判定。

圆弧和螺旋的二次弧长拟合及段总长已接入真实的入队和裁剪路径。整圆、多圈、半径增大和半径减小的四个用例额外核对拟合系数、平面长度及螺旋总长，累计 46,565 条 C/Rust 记录逐字节一致。

前瞻在 Rust 中遍历实时环形队列，保护已经运动到四分之一进度或已经拆分、混合的段。两组队列回绕用例验证第二处非相切接头及累计五个速度峰值的停止条件，共增加 22 条记录。

实验 tpmod 的 tpRunCycle 由 Rust 调度等待、普通周期、拆分周期和段间 I/O 归属。新增 899 周期的真实接口反向用例，确认运动中不能换向，暂停后可跨过反向历史段，再切回正向到达终点。

段激活、段内插补、位置与运动状态发布、主轴同步、旋转轴重新锁定和退队已接入 Rust。接口由 C 提供共享状态字段偏移、运动限制和 HAL 回调。旋转轴延迟锁定用例检查主轴偏移在退队时才更新一次，G33 用例检查索引确认前后执行标签何时切换。累计 47,640 条 C/Rust 记录逐字节一致。

直线、普通圆弧和刚性攻丝复用 Rust 的构段及队列发布入口。圆弧初始化覆盖非单位法向量、圆心修正、平面投影与螺旋分量。新增斜平面变半径螺旋测试，并验证零长度请求或队列已满时，同步输出仍可用于下一条可接收的指令。队列只剩一个槽位时直接入队编程段，避免过渡弧先占用该槽位。累计 47,889 条 C/Rust 记录逐字节一致。

此测试使用模拟运动状态和回调，未调用 HAL 初始化，也未启动 motmod、AXIS 或真实硬件。生成的模块仅用于独立对照。常规 USPACE 构建默认生成 Rust 规划器。

## LinuxCNC 2.9.10 USPACE 模块

常规 USPACE 构建生成 `rtlib/tpmod_rust.so`，启动脚本默认加载此模块。INI 无需新增 `[TRAJ] TPMOD`。仅重建规划器时可执行 `make -C src rust-planner`。构建使用项目固定的 Rust 1.100.1。

## LinuxCNC 2.9.10 的 motmod 仿真

[仿真目录](planner/motmod) 提供无界面的三轴软件回环。与上一节的独立进程测试分开运行。需要 LinuxCNC 2.9.10 的 USPACE 构建依赖、rsync 和 Rust 1.100.1。先关闭其他 LinuxCNC 实例。不要用 sudo，不要执行 make setuid，也不要把这里的模块安装到系统。

首次在仓库根目录执行以下命令。prepare.sh 在 src/target 下创建一份新的源码快照，输出路径以 Prepared 开头。若本机缺少开发包，可通过 SIM_DEPS 指向已解包的 Debian 12 开发前缀（包含 bin、lib 和 include）。

```sh
sh src/rust/planner/motmod/prepare.sh
```

将实际输出路径赋给 rip 后复测。

```sh
sh src/rust/planner/motmod/test.sh "$rip" motion
sh src/rust/planner/motmod/test.sh "$rip" gcode
```

- 两个入口均使用当前构建的 `tpmod_rust.so`、`homemod.so` 和 `motmod.so`。
- 仿真使用独立的 HAL 与运动共享内存键和本地 RTAPI 套接字。loopback.hal 仅加载 trivkins、tpmod、homemod、motmod，将三个关节的 motor-pos-cmd 接回 motor-pos-fb，伺服周期为 1 ms。直连驱动和 G 代码任务层分开运行，避免同时写入运动命令。
- motion 从运动接口验证直线、同步数字输出、暂停保持、恢复、四分之一圆、运动中止和队列清空。仿真使用 1 ms 轨迹和伺服周期。直线加速和匀速时，使用四个连续轨迹点复算插补位置、速度和加速度，并核对关节输出。规划器到位后再等待 5 个周期，检查关节指令、回环反馈和零速度、零加速度。另验证协调运动与轴点动切换、自由关节点动的反向、限速、中止保持和回零位。
- gcode 使用本次构建的 io、milltask 和 Python linuxcnc 模块。sim.nml 仅配置本地共享内存。每次创建临时工具表和参数目录，执行虚拟回零和 [path.ngc](planner/motmod/path.ngc)，检查直线、圆弧和 Z 轴运动。两版均到达 (0.5, 0.1, 0.15) mm。继续运行 [corners.ngc](planner/motmod/corners.ngc)，在 G64 P0.002 Q0 下检查 32 段 0.02 mm 短线、DOUT0 的 0 → 1 → 0 变化和 XYZ 终点 (0.82, 0.42, 0.15) mm。接着运行 [mixed.ngc](planner/motmod/mixed.ngc)，按顺序检查 G3 正向与 G2 返回的九个位置，核对实际反馈回到起点。随后运行 [helix.ngc](planner/motmod/helix.ngc)，检查 G2 整圆和 G3 双圈螺旋的有符号扫角及反馈终点。最后执行 [abort.ngc](planner/motmod/abort.ngc)，在首段运动中中止，检查队列清空、停止位置和下一段的 M62 未使输出置位。Python 客户端先退出，随后停止 milltask 和 io，由缓冲区所有者回收本地 NML 资源。

- [spindle-position.ngc](planner/motmod/spindle-position.ngc) 通过 `sim_encoder` 和 `encoder` 的 A/B/Z 回环验证 G33。两版均在等待索引时保持 Z0.18 mm，收到索引后进给至 Z0.28 mm，再以 G94 返回并核对 XYZ 反馈。
- [rigid-tap.ngc](planner/motmod/rigid-tap.ngc) 将主轴速度命令经过速率限制后送入虚拟编码器。测试检查攻丝深度 Z0.08 mm、+120 → −180 → +120 RPM 的命令顺序和返回 Z0.18 mm 的 XYZ 反馈。后续普通进给用例把到速信号设为低电平，验证 G33.1 消耗了待处理的到速等待。

这里只验证 POSIX 非实时仿真。回环反馈不模拟驱动器动态特性，不能据此判断硬件实时性。G 代码测试按任务层状态采样，逐周期比较仍由上一节的独立测试完成。

## P2-04 最终状态

- task 调度与执行状态机（A–E）及 emctask.cc 解释器/plan 适配层（F）已迁移到 Rust `src/rust/task`。
- 保留 C++ 的 NML/RCS/Python/解释器加载/用户 M 代码/主循环接口见 `docs/rust-migration/P2-04-task.md`。
- 验证：cargo 全量 190 项；task 基线差分 A 173 / B 19 / C-D 25 / E 110 行一致；正式 Debian 构建成功并打包（`linuxcnc-rs_2.9.10+rs3_amd64.deb`，SHA-256 `88d1ef545e17988bfc99703974a157a3d77797cab80dc0c008ac738ffcbab7f5`）；最终 deb 上 25 项 headless 回归通过（含 toolchanger m61、io-startup 4 项、startup-state、mdi-while-queuebuster-waitflag、18 项 HAL）。
