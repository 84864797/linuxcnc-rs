# P1-02 CoreXY 与 Rotatekins 运动学

基线为 `e7da29ff47b9ab820b96656909a27e56eaac8e9b`，`src/emc/kinematics/corexykins.c` 和 `src/emc/kinematics/rotatekins.c` 是唯一行为基准。

## 实际迁移范围

本次只迁移两个插件的正逆运动学数学计算：

| 保留的 C 插件入口 | Rust 计算函数 | 导出名 |
| --- | --- | --- |
| `corexykins.c: kinematicsForward` | `corexy::corexy_forward` | `rust_corexy_forward` |
| `corexykins.c: kinematicsInverse` | `corexy::corexy_inverse` | `rust_corexy_inverse` |
| `rotatekins.c: kinematicsForward` | `rotate::rotate_forward` | `rust_rotate_forward` |
| `rotatekins.c: kinematicsInverse` | `rotate::rotate_inverse` | `rust_rotate_inverse` |

CoreXY 正运动学为 `0.5 * (J0 + J1)` 和 `0.5 * (J0 - J1)`，逆运动学为 `X + Y` 和 `X - Y`。Rotatekins 正运动学用负 C 角度、逆运动学用正 C 角度，角度按 `angle * PI / 180` 转为弧度后再调用 `sin`/`cos`。两者都保持 `Z A B C U V W` 的逐轴透传。正逆两向都完成，不改变加减法顺序、角度换算顺序。

## 已删除的旧实现

- `corexykins.c` 中四条正逆数学表达式和不再需要的 `rtapi_math.h` 头。
- `rotatekins.c` 中正逆两套 `c_rad`、`cos`、`sin` 表达式和 `rtapi_math.h` 头。
- 重复的 `rtapi.h` 包含，以及 CoreXY 从未使用的关节数组和对应 HAL 内存分配。

C 保留 `kinematicsForward`、`kinematicsInverse`、`kinematicsHome`、`kinematicsType`、`rtapi_app_main`、`rtapi_app_exit`、`hal_init`/`hal_ready`/`hal_exit`、`KINS_NOT_SWITCHABLE`、`EXPORT_SYMBOL`、`MODULE_LICENSE` 和原有 `comp_id` 生命周期。返回值和 `flags` 语义不变；这两个插件都不写 `fflags`/`iflags`，`kinematicsHome` 仍清零 flags 后调用 `kinematicsForward`。

## 保留 C 接口的原因

LinuxCNC 通过动态模块按符号名加载 `kinematicsForward` 等入口，参数是 `const double *`、`EmcPose *` 和两种 flags 指针。`EmcPose` 的布局、HAL 生命周期和 RTAPI 注册属于宿主接口，不复制到 Rust。C 只在栈上组装 9 个 `double`，调用 Rust 后把结果写回原有字段。

## FFI 数据结构

两个新插件没有 HAL 参数引脚，所以比 P1-01 的 TRT 接口更小：Rust 只接收一个 `&mut [f64; 9]` 的 `XYZABCUVW` 数组并原地更新，不返回其它数据，也不保留地址。

```c
typedef void corexy_transform(double axes[9]);
extern corexy_transform rust_corexy_forward, rust_corexy_inverse;
```

四个运动学插件共用 `objects/kinematics_rust.o`；该对象由同一个 `lib.rs` 以 `--crate-type=lib --emit=obj -Cpanic=abort -Crelocation-model=pic -O` 编译。数学函数在 `no_std` 下只做 `f64` 算术和 libm 的 `sin`/`cos`，实时路径没有分配、IO、锁、格式化、panic、`unwrap`、`expect` 或无界循环。

## 正式构建接入方式

- `src/rust/kinematics/module.mk` 统一声明四个插件的 Rust 依赖。修改任一计算源文件后只编译一次，四个插件分别链接。仅这些插件使用 `--gc-sections` 清理未引用的函数。
- 正式 USPACE 插件直接链接 Rust 对象，不依赖旧版源码，没有额外的动态 Rust 运行库依赖。
- `packaging/linuxcnc-rs/package.sh` 的存在性检查增加了 `corexykins` 和 `rotatekins`。

## 测试命令

```sh
cargo test --locked --offline --manifest-path src/Cargo.toml
sh src/rust/test-debian12.sh
# 在已配置的 USPACE 构建目录：
make -C src -j2 ../rtlib/corexykins.so ../rtlib/rotatekins.so \
  ../rtlib/xyzac-trt-kins.so ../rtlib/xyzbc-trt-kins.so
make -C src check-axes KINS_REFERENCE=/path/to/baseline/rtlib
make -C src check-trt TRT_REFERENCE=/path/to/baseline/rtlib
```

## 测试样本数量

- 原有 Rust 测试 35 项全部通过；新增 `tests/corexy.rs` 8 项和 `tests/rotate.rs` 9 项，共 17 项，合计 52 项。
- CoreXY 覆盖零位、正负位置、两关节相同、两关节相反、单一关节、大小坐标、非整数坐标、九轴透传、正逆往返和特殊浮点输入。
- Rotatekins 覆盖 0°、±1°、±30°、±45°、±90°、±180°、±270°、±360°、±720°、超两圈角度、接近零和非整数角度，并分别验证正运动学取负角、逆运动学取正角的方向（X=1、Y=0、C=90° 时正向得到 X=0、Y=-1，逆向得到 X=0、Y=1）。
- `tests/compare_axes.c` 从基线 SHA 构建的原版动态插件和正式链接 Rust 后的动态插件加载到同一进程，用种子 12345 各生成 10000 组输入，每组同时调用正逆两个方向。每个插件 10000 次 forward + 10000 次 inverse，CoreXY 与 Rotatekins 合计 40000 次方向对照。

## 实际误差统计

两个插件均以 `abs(actual - expected) <= 1e-9 + 1e-12 * abs(expected)` 为标准：

| 对照 | 样本 | 最大绝对误差 | 最大相对误差 | 失败 |
| --- | --- | --- | --- | --- |
| CoreXY Forward | 10000 | 0 | 0 | 0 |
| CoreXY Inverse | 10000 | 0 | 0 | 0 |
| Rotatekins Forward | 10000 | 0 | 0 | 0 |
| Rotatekins Inverse | 10000 | 0 | 0 | 0 |

比较内容包括全部九个坐标、九个关节输出、未映射到标准顺序的哨兵位置、`fflags`/`iflags` 透传和函数返回值；`kinematicsType` 返回一致。`kinematicsHome` 在 2.9.10 中未导出到插件符号表，其函数体只是清零 flags 后调用 `kinematicsForward`，因此由 forward 对照覆盖共享计算，C 继续保留 flag 清零。

## 正式插件编译结果

在独立源码目录复用 Debian 12 USPACE 的 configure 输出，重新编译四个插件。通过 `nm -D --defined-only` 对比基线导出名称，通过 `nm` 确认每个插件只保留对应的 Rust 正逆变换入口。CoreXY 与 Rotatekins 的 40000 次方向对照以及 TRT 的 120000 次方向回归均通过。完整打包情况见下文。

## Debian 打包结果

`packaging/linuxcnc-rs/package.sh` 的模块存在性检查已包含 `corexykins`、`rotatekins`。本机缺少 Debian 构建依赖（`debhelper-compat`、`dh-python`、`docbook-xsl`、`asciidoc`、`imagemagick`、`intltool`、`libboost-python-dev`、`libgtk2.0-dev`、`libmodbus-dev`、`libgpiod-dev`、`libeditreadline-dev`、`libusb-1.0-0-dev`、`libxmu-dev`、`netpbm`、`po4a`、`tcl8.6-dev`、`tk8.6-dev`、`xvfb`、`yapps2`），完整 deb 构建和安装未执行。

## 尚未完成的验证

- 完整 Debian 打包（`bash build.sh`）和安装后的运行。
- 真实 HAL 调度下的插件加载、最坏执行时间与实时性。
- 使用真实机床配置、Mesa 卡或实际电机的验证。

上述都只做了离线软件层面的验证，不是实机验证。

## 已知风险

- Rotatekins 的角度换算沿用 `angle * PI / 180` 的运算顺序；本实现与基线在 40000 次对照中最大绝对误差为 0，但不同编译器或 libm 版本仍可能有极小的 last-bit 差异。
- 基线对照只覆盖 C 插件动态库加载后的公开函数，不覆盖 HAL 内部的调用顺序和调度。
