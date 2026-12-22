# LinuxCNC-RS 开发交接 · Debian 12

更新于 2026-12-22，代码基线为 [665380b](https://github.com/84864797/linuxcnc-rs/commit/665380b124bc5a7defa9eae2a27772a263cf41f6)。仓库为 [84864797/linuxcnc-rs](https://github.com/84864797/linuxcnc-rs)，分支为 `main`。

**接手第一件事是复测 Debian 12 的链接修复。** 当前只确认 Debian 上 14 项 Rust 单元测试通过。请保留系统自带的 Rust 1.63，先完成离线对照，再做 LinuxCNC 仿真接入。未验证实时硬件。

## 1. 在现有 Debian 工作目录继续

以下命令用于 Bash。先检查当前分支和本地改动。若有未提交工作，先保留改动，避免覆盖。仓库首页另有[首次下载步骤](README.md)。

```bash
cd ~/桌面/linuxcnc-rs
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

脚本不需要 sudo，不加载 HAL，也不安装或启动 LinuxCNC。缺少依赖时可安装 `git build-essential python3 rustc cargo`。无需重新克隆或清理现有构建目录。

**通过标准**为命令退出码 0，最后出现 `PASS - offline motion and planner tests`。脚本默认导出 `src/target/liblinuxcnc_planner_sim.a`，设置过 CARGO_TARGET_DIR 时输出到该目录。旧文件可能来自此前的运行，请以本次日志为准。静态库仅供独立仿真使用，不可直接当作 tpmod 加载。

## 2. 上一次测试停在哪里

| 环境或提交 | 已确认的结果 |
| --- | --- |
| Debian 12 amd64 | rustc 1.63.0、Cargo 1.65.0、Python 3.11.2、GCC 12.2.0 |
| Debian 上的 7ce3250 | motion 2 项、planner 12 项单元测试通过。GCC 链接 motion.o 时出现 `undefined reference to core::fmt::Formatter::debug_list` 等错误。运动对照未完成，规划器对照尚未运行 |
| 修复 665380b | 两个模块仅在单元测试中派生 Debug，Linux 对照程序链接时增加 `-Wl,--gc-sections`。Debian 复测结果待记录 |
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
| [运动内核](src/rust/motion/src/lib.rs) 与 [Cubic](src/rust/motion/src/cubic.rs) | SimpleTp 自由运动和三次插补，尚未接入默认 motmod |
| [过渡选择](src/rust/planner/src/geometry/junction.rs) 与 [几何裁剪](src/rust/planner/src/geometry/trim.rs) | XYZ 直线与共面定半径圆弧的交接、轴限投影、裁剪及过渡弧生成 |
| [规划路径](src/rust/planner/src/path.rs) 与 [队列](src/rust/planner/src/queue.rs) | 逐对反向前瞻、换段、队尾提交与反向历史保护 |
| [运行时](src/rust/planner/src/runtime.rs)、[C 适配器](src/rust/planner/bridge.c) 和 [接口头](src/rust/planner/runtime.h) | ABI v2，单线程串行调用。初始化、配置、入队、周期、暂停、恢复、中止和方向切换 |
| [接口场景](src/rust/planner/enqueue_test.c) 与 [差分测试](src/rust/planner/compare.py) | 新增自动规划策略由场景断言检查，原版算法由同输入 C/Rust 对照检查 |
| [构建入口](src/Makefile)、[原版 tpmod](src/emc/tp/tpmod.c) 和 [原版规划器](src/emc/tp/tp.c) | 默认仍链接 C 实现。接入时检查导出符号、队列所有权和生命周期 |

逐轴约束需在初始化后、队列与历史为空时通过 `runtime_configure` 启用。当前仅支持非同步 XYZ 直线和定半径平面圆弧。启用轴限后，非相切拐角无法生成合规过渡弧时停车。短线合并默认阈值为 4 个周期，前瞻默认回看 50 对段。尚未证明这些策略与上游所有在线规划行为一致。

## 4. 后续任务和验收

1. 先复测并修复 Debian 离线测试。记录提交号、工具版本、通过项和首个失败点，更新 [Rust 进度](src/rust/README.md)。
2. 对照上游追加自动规划案例，覆盖短段密集拐角、逐轴限制、队列环绕、暂停恢复及同步 IO。检查位置连续性、实际速度与加速度、IO 次数、队列失败回滚。
3. 梳理 tpmod 导出接口与 Rust ABI 差异。先做可选的仿真构建，保留默认 C 路径。避免将同名 C 和 Rust 队列、几何符号重复链接。用 [sim 配置](configs/sim) 对照运行，记录换段、停止和异常行为。
4. 分开记录离线测试、LinuxCNC 仿真和实时硬件验证。当前不连接 Mesa，不启动两套控制器，不覆盖已有 LinuxCNC 安装。

刀路预览已接入部分 Rust 存储与绘制功能。其余运动控制、回零、运动学、解释器、任务与通信、HAL、RTAPI、驱动和界面仍有迁移工作。独立包名称为 `linuxcnc-rs`，与本轮离线测试分开。

## 5. 在新会话中继续

可直接将下面这段话发给 Debian 端的 Codex。

> 先读仓库根目录 DEBIAN-HANDOFF.md 和 src/rust/README.md。检查本地改动和分支，确认包含 665380b。保留 Debian 12 的 Rust 1.63，运行 sh src/rust/test-debian12.sh，保存日志并处理首次失败。通过后更新进度，再继续 Rust 规划器与 tpmod 的可选仿真接入。保留默认 C 构建，不操作真实硬件。
