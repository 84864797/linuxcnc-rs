# LinuxCNC-RS

LinuxCNC-RS 基于 [LinuxCNC 2.9.10](https://github.com/LinuxCNC/linuxcnc/tree/v2.9.10)，使用 Rust 实现轨迹规划、运动控制核心、回零状态机、XYZAC、XYZBC、CoreXY、Rotatekins、5axiskins 运动学计算、公共坐标关节映射、刀路预览、刀具表、INI 配置解析、换刀握手和任务调度核心。仓库包含完整源码，可在 Debian 12 上直接编译并安装为独立的 USPACE 应用。

## 下载、编译和安装

在 Debian 12 的普通用户终端运行。也可以从 GitHub 下载 ZIP，解压后进入项目根目录，从 `bash build.sh deps` 开始。

```bash
git clone https://github.com/84864797/linuxcnc-rs.git
cd linuxcnc-rs
bash build.sh deps
bash build.sh
sudo apt install ./dist/linuxcnc-rs_2.9.10+rs3_$(dpkg --print-architecture).deb
```

首次执行 `deps` 会通过 sudo 安装 Debian 构建依赖，并为当前用户准备 [rust-toolchain](rust-toolchain) 指定的 Rust 工具链。如果没有 rustup，脚本会从 rustup.rs 下载安装器。编译阶段使用普通用户权限，默认并行两个任务，可用 `JOBS=4 bash build.sh` 调整。生成的 deb 位于 `dist/`。

安装目录为 `/opt/linuxcnc-rs`，启动命令为 `linuxcnc-rs`。无需预先安装 LinuxCNC。卸载请运行 `sudo apt remove linuxcnc-rs`。

## 启动和自行测试

从桌面菜单打开 **LinuxCNC-RS** 选择配置，或在终端指定自己的 INI 文件。

```bash
linuxcnc-rs /path/to/machine.ini
```

默认运动模块为 `motmod.so`、`tpmod_rust.so` 和 `homemod.so`。启动器兼容原有的 `[TRAJ] TPMOD = tpmod`。手动在 HAL 中加载规划器时使用 `loadrt tpmod_rust`。可选命令 `linuxcnc-rs --pathview-check` 用于检查 Python 模块和 Rust 预览库的加载路径。

编译和安装不会自动启动控制器或运行仿真。请勿同时启动两套控制器。本项目尚未完成实机实时性和硬件验证。独立包不设置 setuid，硬件访问权限和实时调度需要按目标系统单独配置。

## 开发

- [Rust 迁移范围和可选回归测试](src/rust/README.md)
- [PathView 刀路预览](src/pathview/README.md)
- [Debian 打包脚本](packaging/linuxcnc-rs/package.sh)
- [上游项目说明](README.upstream.md)
