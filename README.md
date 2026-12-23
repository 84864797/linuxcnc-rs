# LinuxCNC-RS

[Debian 12 开发交接文档](DEBIAN-HANDOFF.md) 包含上次测试结果、链接修复复测步骤、源码入口和下一阶段任务。

## Debian 12 快速测试 Rust 运动规划器

2026-12-22 更新。仿真接口已支持 XYZ 逐轴限速和限加速度、自动生成过渡圆弧、合并短直线及入队时更新前瞻。LinuxCNC-RS 的 USPACE 构建默认使用 Rust 轨迹规划器。下面的测试独立运行，不启动 LinuxCNC、不连接 Mesa、不替换已安装的程序。

首次下载请在 Debian 12 终端执行以下命令。先安装 [rustup](https://rustup.rs/)，项目通过 `rust-toolchain` 固定使用 Rust 1.100.1。

```sh
sudo apt update
sudo apt install -y git build-essential python3
. "$HOME/.cargo/env"
rustup toolchain install 1.100.1 --profile minimal
git clone --depth 1 https://github.com/84864797/linuxcnc-rs.git
cd linuxcnc-rs
sh src/rust/test-debian12.sh
```

已有仓库时，在仓库根目录执行 `git pull --ff-only && sh src/rust/test-debian12.sh`。最后出现 `PASS - offline motion and planner tests` 表示本轮全部通过。失败时保留终端开头的提交号、工具版本和首次报错。详见[进度与验证范围](src/rust/README.md)。

项目目标是逐步将 LinuxCNC 全栈迁移到 Rust，兼容原有 INI、HAL 和预览界面。[迁移计划与验证方法](src/rust/README.md)列出了控制核心、解释器、驱动和 UI 的进度。USPACE 的 `motmod.so` 已接入 Rust 三次插补和 SimpleTp。

基于 [LinuxCNC v2.9.10](https://github.com/LinuxCNC/linuxcnc/tree/v2.9.10) 的独立开发版，源码基线为 `86cdca76fa2a36274c432caa21952b23c267989a`。此仓库直接包含 LinuxCNC 源码及 PathView 改动。上游自动化工作流保存在 `.github/upstream-workflows/` 下以避免自动执行。

## Rust 轨迹规划器

LinuxCNC-RS 的常规 USPACE 构建会生成 `rtlib/tpmod_rust.so`，启动时自动加载。现有 INI 无需新增 `[TRAJ] TPMOD`。单独编译规划器可在已配置的源码树根目录运行 `make -C src rust-planner`。详见[构建与回归步骤](src/rust/README.md#linuxcnc-2910-uspace-模块)。

## 开发与构建

- [预览入口](lib/python/rs274/glcanon.py) 和 [分块存储接口](lib/python/rs274/pv_store.py)
- [Rust 图形缓存与刀段存储](src/pathview/src)
- [解释器](src/emc/rs274ngc)、[运动控制](src/emc/motion)、[HAL](src/hal)、[仿真配置](configs/sim)

在仓库根目录运行以下命令，直接编译当前工作树。

```bash
docker buildx build --platform linux/amd64 --output type=local,dest=./dist .
```

Debian 12 独立包名为 `linuxcnc-rs`。构建脚本 [package.sh](packaging/linuxcnc-rs/package.sh) 将程序安装到 `/opt/linuxcnc-rs`。安装后运行 `linuxcnc-rs`，或从桌面菜单打开 **LinuxCNC-RS**。普通上游打包流程仍会构建原包名。

独立包更名后，安装新版不会自动卸载旧版独立包。当前仅供仿真测试，尚未验证实时硬件、完整安装和各界面性能。请勿同时运行两套控制器。

## 存储变化

GLCanon 的 traverse、feed、arcfeed 使用 Rust 分块存储，保留 dwells 和原解释器。每块最多 4096 段。三轴记录每段 88 字节，包含 64 位源行号、双精度起终点 XYZ、进给和刀具偏移。块内如存在其他轴数据，则用完整九轴格式，每段 184 字节。这里仅统计净数据。自定义控件若会修改、拼接刀段列表或严格检查 list 类型，需要单独验证。

Rust 批量写入圆弧离散点，补齐连续直线的共享端点，并直接计算普通范围和反旋转范围。Linux 上兼容的 XYZ 紧凑块直接生成 OpenGL 线条和选取名称，沿用显示列表。九轴块、自定义几何等不支持的情况仍由 C++ 绘制。高亮按块筛选重复行号。

## 仿真对比

预览扩展提供批量直线回调，按当前偏移和旋转状态将最多 1024 个连续 G0 或 G1 点送到 Rust。设置 `LINUXCNC_PATHVIEW_BATCH=0` 可恢复逐段回调。AXIS、Gremlin、Qt 复用 Rust 计算路程和预估时间。这里不修改实际进给控制。

GMOCCAPY 使用的 Gremlin 可在仿真中试用 `LINUXCNC_PATHVIEW_LOAD=1 linuxcnc-rs`。它用独立进程解析文件，主界面只发布最近一次请求的结果。依赖默认 Rust 存储，默认关闭。AXIS 和 Qt 仍在原线程解析。此选项与下方 ASYNC 分块编码开关独立。

在相同仿真配置下分别启动，打开同一 NC 文件。每轮退出后再启动下一轮。

    LINUXCNC_PATHVIEW_PROFILE=1 LINUXCNC_PATHVIEW_STORE=0 linuxcnc-rs
    LINUXCNC_PATHVIEW_PROFILE=1 linuxcnc-rs
    LINUXCNC_PATHVIEW_PROFILE=1 LINUXCNC_PATHVIEW_DRAW=0 linuxcnc-rs
    LINUXCNC_PATHVIEW_PROFILE=1 LINUXCNC_PATHVIEW_ASYNC=1 linuxcnc-rs

终端输出 parse_ms（解释和回调）、bounds_ms（等待分块完成及计算范围）、display_lists_ms（构建显示列表的 CPU 耗时）。这些时间不包含完整界面启动和 GPU 执行时间。DRAW=0 只关闭 Rust 直接绘制。ASYNC=1 仅将满块编码放到后台，每类刀段最多一个待完成任务，默认关闭。解释器、界面回调和 OpenGL 仍在调用线程运行。

## 存储开关

    linuxcnc-rs --pathview-check
    LINUXCNC_PATHVIEW_STORE=0 linuxcnc-rs
    linuxcnc-rs

第二条使用原版 Python 列表，第三条默认启用 Rust。每次关闭当前进程再启动下一项。检查输出 Segments 表示新后端，list 表示旧后端。存储开关与图形缓存开关相互独立。

## 测试范围

本地已验证 Python 参考接口、模拟百万段分块读写及补丁。Docker 构建还会检查 Rust 单元测试、真实 ABI 和官方范围函数。构建输出 store-benchmark.json，对比独立进程生成的 10 万段数据，记录 append_s、extents_s、lookup_ms、peak_RSS_KiB 和边界。结果不代表真实 NC 文件解析或显卡性能。请在仿真中另行验证空文件、多轴、圆弧、刀补、G54、G92、坐标旋转、高亮、切换程序和加工范围。


