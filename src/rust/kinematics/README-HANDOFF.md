# P1-01 TRT 运动学：未验收的草案（DO NOT INTEGRATE）

本分支仅用于保存和审阅第一批试验代码，**不是可安装的 Rust 迁移成果**。源码包含 XYZAC 和 XYZBC 的 Rust 正逆计算草案，以及 C 侧 HAL/映射接口草案；正式构建仍保持 LinuxCNC-RS 基线，未把这个 crate 加入正式构建、安装包或默认启动。

基线：`ef9122a2e8355be8793d60b549d1494c145f64e8`。

- **结构**：`src/lib.rs`、`src/trt.rs`、`src/ffi.rs`、`src/math.rs`；本目录的 `Cargo.toml` 和 `module.mk` 未接入，`trt_kins.c/.h` 是拟议的 C 适配源。无生成对象、工具链、下载文件或 VM 内容。
- **FFI 草案待审查**：该版本按单个 `Module` 数据块加若干导出设计，而沿用的 `switchkins.c` 使用旧函数指针和 `kins_util.c` 的独立全局映射；请在正式集成前统一这些接口、生命周期和线程所有权。逆运算逻辑与 `evaluate/constraint` 测试没有完成一致的设计。
- **验证**：Rust 核曾通过 `x86_64-unknown-linux-musl` 的 `no_std` **诊断性编译**（不是正式 GCC 动态模块）。Windows 的原始 33 项 homing、motion、planner 内核单测通过。草案不完整模型测试仍有失败；该文件是对几何方向和往返的短小 smoke，不能代替基线 C 差分。
- **未完成**：四组各 10,000 个固定种子的 C/Rust 误差对照、完整正逆与映射测试、旧 C 删除、正式 USPACE 构建、干净源码构建、Debian 安装包和链接符号验证。缺少 Linux 构建环境；未接触硬件。

**审阅入口**：本分支相对 `main` 的 Git 差异，以及独立草案源码目录。不要把本目录的 `module.mk` 当成正式接入，不要合并到 `main`，不要在这个阶段运行实机或不带隔离的控制器。下一步是在可用 Debian 12 环境中验证行为可能与基线的差异，决定修复或撤回草案后再实现正式迁移。
