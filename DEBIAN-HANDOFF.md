# LinuxCNC-RS 开发交接 · Debian 12

更新于 2026-12-23，本次修复基于 [c275d8b](https://github.com/84864797/linuxcnc-rs/commit/c275d8b4c4eb1847c6aeeec098f23dade6be000e)。仓库为 [84864797/linuxcnc-rs](https://github.com/84864797/linuxcnc-rs)，分支为 `main`。

**开发、编译和回归测试统一使用 Rust 和 Cargo 1.100.1。** 项目根目录的 `rust-toolchain` 固定版本。LinuxCNC 2.9.10 的 USPACE 构建可用 `make -C src rust-planner` 生成 `rtlib/tpmod_rust.so`。Rust 处理实际 tpmod 的轨迹几何、入队、前瞻、周期调度、换段、主轴同步与同步输出时序。LinuxCNC-RS 的 USPACE 版默认构建并加载 Rust 模块。本次验证范围为软件仿真。

**全项目重构约定。** 每次重构都可以修复或优化本次范围内发现的 LinuxCNC 2.9.10 原版问题。用可复现用例记录原行为，验证修复后的结果，并在交接中注明行为变化。C/Rust 一致性测试以应用同一项修复后的 C 实现为对照。

## 1. 在现有 Debian 工作目录继续

以下命令用于 Bash。先检查当前分支和本地改动。若有未提交工作，先保留改动，避免覆盖。仓库首页另有[首次下载步骤](README.md)。

```bash
cd ~/桌面/linuxcnc-rs
. "$HOME/.cargo/env"
git status -sb
git remote -v
```

确认位于 main，origin 指向本项目后运行以下命令。拉取失败时先检查分支差异，保留本地提交。

```bash
git pull --ff-only &&
git merge-base --is-ancestor 665380b HEAD && (
    set -o pipefail
    log="$HOME/linuxcnc-rs-$(date +%Y%m%d-%H%M%S).log"
    echo "日志保存在 $log"
    sh src/rust/test-debian12.sh 2>&1 | tee "$log"
)
```

脚本不需要 sudo，不加载 HAL，也不安装或启动 LinuxCNC。缺少依赖时可安装 `git build-essential python3`。首次准备工具链时使用 `rustup toolchain install 1.100.1 --profile minimal`。

**通过标准**为命令退出码 0，最后出现 `PASS - offline motion and planner tests`。脚本默认导出 `src/target/liblinuxcnc_planner_sim.a`，设置过 CARGO_TARGET_DIR 时输出到该目录。旧文件可能来自此前的运行，请以本次日志为准。静态库仅供独立仿真使用，不可直接当作 tpmod 加载。

## 2. 上一次测试停在哪里

| 环境或提交 | 已确认的结果 |
| --- | --- |
| Debian 12 amd64 | rustc 1.100.1、Cargo 1.100.1、Python 3.11.2、GCC 12.2.0 |
| Debian 上的 7ce3250 | motion 2 项、planner 12 项单元测试通过。GCC 链接 motion.o 时出现 `undefined reference to core::fmt::Formatter::debug_list` 等错误。运动对照未完成，规划器对照尚未运行 |
| 修复 665380b | 两个模块仅在单元测试中派生 Debug，Linux 对照程序链接时增加 `-Wl,--gc-sections`。Debian 上 14 项单元测试和 50,000 周期运动对照通过，规划器链接失败 |
| c275d8b 及本次修复 | 复现 `planner_item` 引用 `core::panicking::panic`。改用 `checked_rem` 后，14 项单元测试、50,000 周期运动对照、规划器 C/Rust 对照和 15 组接口场景全部通过 |
| Windows 本机回归 | 14 项单元测试、50,000 周期运动对照、规划器 C/Rust 对照和 15 组接口场景通过。两个目标文件未发现 core::fmt 引用 |

若仍有链接错误，先记录日志中的提交号和第一条错误。可在仓库根目录单独执行失败的测试，或检查 GCC 需要解析的符号。

```bash
python3 src/rust/motion/compare.py
python3 src/rust/planner/compare.py
```

```bash
work=$(mktemp -d) && (
    set -e
    for module in motion planner; do
        rustc --edition=2021 --crate-type=lib --emit=obj -Cpanic=abort -O \
            "src/rust/$module/src/lib.rs" -o "$work/$module.o"
        nm -u "$work/$module.o"
    done
)
```

数学函数和内存函数由系统库提供。若有 `core::fmt` 或 `core::panicking`，定位相应的派生代码、断言或边界检查。不要通过忽略未定义符号、跳过测试或直接升级编译器来标记通过。若出现数值差异，保留首个不一致的记录和对应 C/Rust 输出。

## 3. 代码地图

长期目标是逐步用 Rust 重构完整 LinuxCNC，以 2.9.10 行为为对照，兼容现有 INI、HAL 配置和界面。当前重点为协调运动规划。详细状态见[全栈迁移进度](src/rust/README.md)。

| 入口 | 用途 |
| --- | --- |
| [一键测试](src/rust/test-debian12.sh) | 顺序运行工作区单元测试、motion 和 planner 对照，失败即停止 |
| [运动内核](src/rust/motion/src/lib.rs) 与 [Cubic](src/rust/motion/src/cubic.rs) | SimpleTp 自由运动和 Cubic 三次插补已接入私有 motmod 仿真 |
| [过渡选择](src/rust/planner/src/geometry/junction.rs) 与 [几何裁剪](src/rust/planner/src/geometry/trim.rs) | XYZ 直线与共面定半径圆弧的交接、轴限投影、裁剪及过渡弧生成 |
| [规划路径](src/rust/planner/src/path.rs) 与 [队列](src/rust/planner/src/queue.rs) | 逐对反向前瞻、换段、队尾提交与反向历史保护 |
| [运行时](src/rust/planner/src/runtime.rs)、[C 适配器](src/rust/planner/bridge.c) 和 [接口头](src/rust/planner/runtime.h) | ABI v2，单线程串行调用。初始化、配置、入队、周期、暂停、恢复、中止和方向切换 |
| [接口场景](src/rust/planner/enqueue_test.c) 与 [差分测试](src/rust/planner/compare.py) | 新增自动规划策略由场景断言检查，原版算法由同输入 C/Rust 对照检查 |
| [构建入口](src/Makefile)、[原版 tpmod](src/emc/tp/tpmod.c) 和 [原版规划器](src/emc/tp/tp.c) | USPACE 默认构建 Rust 模块。C 实现用于导出接口和逐周期行为对照 |

逐轴约束需在初始化后、队列与历史为空时通过 `runtime_configure` 启用。当前仅支持非同步 XYZ 直线和定半径平面圆弧。启用轴限后，非相切拐角无法生成合规过渡弧时停车。短线合并默认阈值为 4 个周期，前瞻默认回看 50 对段。尚未证明这些策略与上游所有在线规划行为一致。

## 4. 本机 2.9.10 仿真与后续任务

当前私有构建位于 `src/target/sim-2.9.10.EdTokb`，该目录未纳入 Git。不要清理该目录中的本地依赖。需要新建快照时使用 `SIM_DEPS="$rip/deps/usr" sh src/rust/planner/motmod/prepare.sh`，然后将 rip 改为新输出目录。详见 [motmod 仿真说明](src/rust/README.md#linuxcnc-2910-的-motmod-仿真)。

```sh
rip="$PWD/src/target/sim-2.9.10.EdTokb"
sh src/rust/planner/motmod/test.sh "$rip" motion &&
sh src/rust/planner/motmod/test.sh "$rip" gcode
```

原版 C 与 Rust 实验模块均通过三轴软件回环和 AUTO 模式的 G1、G3、G1 程序。XYZ 最终反馈在 1e-7 mm 容差内等于 (0.5, 0.1, 0.15) mm。非实时任务循环有延迟告警，不能用于评估实时性能。测试客户端在 milltask 之前退出，以便任务层释放本地 NML 缓冲区。脚本检查私有 IPC 是否清空并还原 motmod.so。C 与 Rust 规划器分别按 tpmod 和 tpmod_rust 的模块名加载。


1. Debian 离线测试已通过，详见 [Rust 进度](src/rust/README.md)。
2. 运行 `sh src/rust/planner/tpmod/test.sh` 复测 2.9.10 独立模块。C 和 Rust 队列、过渡容差、半径及速度计算、短段合并判定已逐周期对照，覆盖短段拐角、圆弧、环绕、暂停恢复及数字输出。修复后，启用过渡弧时 8 次输出请求对应 8 次写回调。
3. 已增加 G64 密集拐角、M62/M63 和中止用例。阶梯刀路回归逐次检查两次数字和两次模拟输出。插入的过渡弧不复制原段的同步输出。
4. [混合刀路](src/rust/planner/motmod/mixed.ngc) 的正反向验证已通过。每个方向都有三处插入过渡弧，未退回抛物线混合。无界面 AUTO 验证九个有序位置。已覆盖非共面和极短圆弧回退，并修复原版 pmCircleInit 误判极短逆时针圆弧方向的问题。当前本机私有构建已同步本项目的 C 修复。普通圆弧插补已覆盖整圆、多圈和双向螺旋，并通过 G2 整圆与 G3 双圈螺旋的 AUTO 验证。
5. 已在非主轴同步段接入 Rust 梯形与斜坡周期计算，新增单段限速、进给倍率、暂停保持、恢复、完成与中止回归。C 提供周期计算所需的进给、加速度和末速度上限。
6. 已接入 Rust 抛物线混合速度计算，独立两段回归覆盖重叠、暂停恢复及同步 IO。C 负责混合调度。
7. 非主轴同步段的段末判定、周期拆分时间和交接速度已接入 Rust。相切换段的执行状态和同步 IO 现在按两段实际占用的伺服时间选择，修复了原版用更新后的下一周期时长判定归属的问题。C 仍执行换段、队列更新、IO 和主轴同步。
8. 在线前瞻由 Rust 从环形队列尾部回算。Rust 负责交接速度、采样限速、前瞻深度、已执行段保护和停止条件。C 提供轨迹段字段及可用加速度、进给上限。短尾段、尾段定长、执行中追加短段及跨队列边界均已对照。
9. G95 主轴速度同步和 G33 主轴位置同步的目标速度、周期更新与段末判定已接入 Rust。两版的 AUTO 测试均使用虚拟 A/B/Z 编码器验证了 G33 等待索引、到达 Z0.28 mm 并以 G94 返回 Z0.18 mm。
10. G33.1 刚性攻丝的阶段判断、主轴位置追踪、周期更新和段末判定已接入 Rust。运行中的攻丝段保存自己的编码器历史。C 负责主轴命令、回退及最终定位的几何构造、编码器索引握手和状态调度。独立 tpmod 覆盖主轴两个方向及不同反转倍率，累计 45,052 条 C/Rust 记录逐字节一致。修复 2.9.10 攻丝成功入队后遗留的主轴到速等待，避免停主轴后阻塞下一条普通进给。
11. 实验模块的 tcGetPosReal 已接入 Rust 九轴位置求值，覆盖直线、普通圆弧和螺旋、球面过渡弧、刚性攻丝，以及各自的起点、当前位置和终点。新增独立用例覆盖 XYZ/ABC/UVW 联动直线与螺旋、纯 ABC 和纯 UVW 运动，累计 46,554 条 C/Rust 记录逐字节一致。未知轨迹段类型现在返回错误并保留输出位置。
12. Rust 三次插补已接入私有 motmod 仿真。在 1 ms 周期下，两版都用连续轨迹点验证加速与匀速时的关节位置、速度和加速度，并检查轨迹结束后的回环反馈及协调与轴点动模式的切换。motion 离线对照覆盖 50,000 个周期，其中包含不同插补倍率。
13. Rust SimpleTp 已接入同一私有 motmod 模块。新增自由关节 Z 点动用例，验证正向稳速、运动中反向、限加速度减速、中止后保持及绝对点动返回零位。
14. 实验 tpmod 已用 Rust 暂存、转移和触发同步数字及模拟输出。原版用 32 位移位设置和读取 64 位掩码，导致高位通道写错，现改用 64 位掩码并拒绝超出数组范围的通道。独立用例覆盖通道 32、40 和 63、同通道覆盖及单次触发。Rust 也接管了到速和索引等待的判定及中止后队列可安全清空的判定。独立模块累计 46,561 条 C/Rust 记录逐字节一致。
15. 圆弧及螺旋的二次弧长拟合和段总长已接入 Rust，覆盖入队和裁剪后的拟合更新。独立用例核对整圆、多圈圆弧和双向变半径螺旋的拟合系数及长度，累计 46,565 条 C/Rust 记录逐字节一致。
16. 实验 tpmod 的 tpRunCycle 已由 Rust 调度空队列、中止、主轴同步、普通周期和拆分周期，按速度或周期分配决定同步 IO 与状态归属。用例通过真实接口验证暂停后跨段后退，再切回正向并到达终点。
17. Rust 已接管实时段激活、旋转轴解锁和重新锁定的判断、段内插补、连续状态更新、刚性攻丝回退、主轴同步、退队和队列复位。C 提供共享状态字段位置、进给与加速度上限、HAL 回调和诊断。修复两项原版行为：等待旋转轴重新锁定时，主轴偏移只在退队时累加一次。主轴索引被确认后，才发布新段的执行标签。独立模块共 47,640 条 C/Rust 记录逐字节一致。
18. 直线、圆弧和刚性攻丝现在从真实 tpmod 接口进入同一 Rust 入队流程。Rust 构造轨迹几何、初始化运动约束、更新长度及圆弧限速、发布队列记录。零长度或队列满导致的入队失败会保留待执行的同步输出。只剩一个队列槽位时留给编程运动，避免部分插入过渡弧。新增斜平面螺旋和入队边界用例，独立模块累计 47,889 条 C/Rust 记录逐字节一致。
19. 真实 tpmod 的交接选择已迁入 Rust。Rust 校验已执行段进度和辅助轴运动，用两段切向和各轴加速度上限计算拐角限速，在近反向的交接处停车，并比较近切向、抛物线及球面过渡弧的可达速度。独立模块的 47,889 条 C/Rust 记录逐字节一致。Rust 1.100.1 下的 Debian 12 离线测试、私有 motmod 三轴回环和 AUTO 仿真均通过。
20. 四种过渡弧从真实 tpmod 入队进入同一 Rust 构造流程。Rust 负责共面检查、过渡半径和裁剪量、源段裁剪、裁剪后螺旋弧长拟合、球面弧生成、切向校验、短前段合并和入队。C 对照保留原四个构造器。独立模块对照覆盖正反向混合刀路、G64 短线、非共面回退和极短圆弧回退，47,889 条记录逐字节一致。Rust 1.100.1 下的 Debian 12 离线测试、私有三轴回环和 AUTO 仿真通过。
21. 过渡弧的初始几何也已移入 Rust。四种交接复用切向和交接点，按过渡平面投影 XYZ 的速度与加速度上限，并计算螺旋的局部圆近似、源圆弧凸凹性和可裁剪角。C 提供各轴上限和配置值。独立模块 47,889 条 C/Rust 记录逐字节一致，Debian 12 离线测试、私有三轴回环和 AUTO 仿真均通过。
22. 实时进给倍率、目标速度和段尾速度、切向加速度、抛物线交接角与可达速度均由 Rust 计算。在线前瞻复用相同的速度与加速度约束。Rust 在缺少有效加速度方向时将抛物线交接速度设为零，避免读取无效向量。独立模块覆盖暂停和恢复、反向、主轴同步、辅助轴和短尾段，47,889 条记录逐字节一致。Rust 1.100.1 下的 Debian 12 离线测试、私有三轴回环和 AUTO 仿真通过。三轴回环加强了共享状态快照的读前读后校验，避免把跨伺服周期的读数送入位置和速度断言。
23. 规划器默认初始化、清空队列、暂停与恢复、中止、运动方向、终止模式和同步配置接入 Rust。独立模块新增真实控制接口用例，检查运动中与等索引时拒绝换向、清空时保留配置与当前位置、取消待执行同步输出。
24. 分开记录离线测试、LinuxCNC 仿真和实时硬件验证。当前不连接 Mesa，不启动两套控制器，不覆盖已有 LinuxCNC 安装。

刀路预览已接入部分 Rust 存储与绘制功能。其余运动控制、回零、运动学、解释器、任务与通信、HAL、RTAPI、驱动和界面仍有迁移工作。独立包名称为 `linuxcnc-rs`，与本轮离线测试分开。

### 构建默认 Rust 轨迹规划器

2.9.10 USPACE 的常规构建会生成 `rtlib/tpmod_rust.so`。若只需要重新构建轨迹规划器，在已配置的源码树根目录运行以下命令。

```sh
make -C src rust-planner
```

USPACE 启动脚本默认加载 `tpmod_rust`，INI 无需新增 `[TRAJ] TPMOD`。私有回归通过 HAL 按实际模块名加载，并在启动前比较两版导出接口和逐周期轨迹。这里的构建入口面向 USPACE 源码树运行。本次在 Debian 12 上验证 Rust 和 Cargo 1.100.1 离线回归、47,890 条独立模块记录逐字节一致、私有三轴回环和 AUTO 仿真。Rust 模块与默认 C motmod 的三轴回环也通过。

### USPACE 的关节插补与点动

常规 `motmod.so` 已由 Rust 更新自由关节点动、协调运动和轴点动的关节指令，处理禁用时的位置保持与关节指令软限位判定。C 提供运动学、回零和 HAL 接口。Rust 在写入插补器前校验整组逆运动学输出，遇到 NaN 或无穷值时保留本周期开头的关节指令，退出协调插补补点循环并报告运动错误。原有软限位容差保留。

关节位置反馈、跟随误差及其速度相关阈值、丝杠补偿表插值和反向间隙滤波已迁入 Rust。HAL 读取和回零状态查询使用现有 C 接口。补偿表游标受有效条目范围约束。新增 8,000 个 C/Rust 周期逐字节对照，覆盖双向、换向、静止、索引和已回零的附加关节。Debian 12 离线回归、三轴回环和 AUTO 软件仿真均通过。

日常开发直接从源码构建。在已配置的 USPACE 源码树根目录可用 `make -C src ../rtlib/motmod.so` 单独重建。私有回归另建 C 对照模块。

### motmod 故障与模式切换

Rust 已负责关节硬限位、驱动器故障和跟随误差的停机判定与错误锁存，以及使能、禁用和自由／协调／轴点动模式的切换。HAL、回零取消、运动学和轨迹规划器交互经 C 回调调用。私有回环注入正向硬限位和驱动器故障，比较 C/Rust 两版的禁用、速度归零和清除故障后重新使能。

Rust 同时管理探针边沿、探测坐标记录、探测完成与异常停止，并执行关节手轮的计数差、行程限制和速度模式计算。回归覆盖 G38.2 接触、G38.4 脱离，以及正向 20 个手轮计数和反向返回。轴点动、轴手轮、外部偏置请求和轴限判定已接入 Rust。软件仿真验证协调运动中的 0.02 mm 外部偏置可在切换轴点动时保留，并在轴点动模式清零。Rust 也计算进给及主轴倍率，控制自适应进给换向，并处理运动使能输入、主轴和杂项故障的停机判定。

USPACE 伺服周期顺序和共享状态发布、命令序号确认，以及使能、禁用、自由和协调模式请求已迁入 Rust。正常执行中的暂停、继续、单步、方向切换和总中止同样由 Rust 调度。命令处理提前返回时也会发布完整的确认计数。剩余主要是 `command.c` 中的轨迹入队、单轴点动、配置和主轴控制等命令，以及电机输出和状态发布中的剩余计算。HAL 导出、共享内存布局、互斥和外部运动学接口由 C 对接。

### 旧硬件驱动的精简范围

LinuxCNC 2.10 pre2 已移除一批 RTAI 专用驱动及示例配置。将这批模块作为 RS 分支的候选清单，单独核对源码、构建入口、固件、示例配置和文档的引用。2.9.10 的 USPACE 构建已经排除了这批旧模块，因此移除主要影响源码维护和 RTAI 兼容性。[上游变更记录](https://github.com/LinuxCNC/linuxcnc/blob/master/debian/changelog)

本机 F7I92 台架配置依赖 HostMot2、hm2_eth、PID 和 xyzac-trt-kins，这些组件在精简范围之外。本轮前瞻迁移未删除旧驱动，也未改动台架配置。

## 5. 在新会话中继续

可直接将下面这段话发给 Debian 端的 Codex。

> 先读仓库根目录 DEBIAN-HANDOFF.md 和 src/rust/README.md。检查本地改动和分支，确认 planner_item 已使用 checked_rem。只用 Rust 1.100.1，运行 sh src/rust/test-debian12.sh，保存日志并处理首次失败。再运行 sh src/rust/planner/tpmod/test.sh，按第 4 节复测两版模块的 motmod 和 G 代码仿真。验证 USPACE 默认加载 Rust 模块，测试限于软件仿真。
