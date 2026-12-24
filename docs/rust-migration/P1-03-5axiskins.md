# P1-03 五轴桥式铣床运动学（5axiskins）

基线为 `0877cfcb300c2383ac4c1c2833678c78e4286208`，`src/emc/kinematics/5axiskins.c` 是唯一行为基准。该插件是 XYZBCW 五轴桥式铣床运动学，经 switchkins 提供 5axiskins、identity 与 userk 三种可切换模式。

## 迁移的算法对应关系

| 保留的 C 插件入口 | Rust 计算函数 | 导出名 |
| --- | --- | --- |
| `5axiskins.c: s2r` | `bridge5::s2r` | 内部函数 |
| `fiveaxis_KinematicsForward` | `bridge5::bridge_forward` | `rust_bridge5_forward` |
| `fiveaxis_KinematicsInverse` | `bridge5::bridge_inverse` | `rust_bridge5_inverse` |

算法保持原样：

- 半径 `r = pivot_length + W`，方位角 `t = C`，极角 `p = 180.0 - B`。
- `TO_RAD = (PM_PI / 180.)`，即先除以 180 得到常量再乘以角度，与 C 一致。
- 球坐标：`rx = r * sin(p) * cos(t)`、`ry = r * sin(p) * sin(t)`、`rz = r * cos(p)`，乘法和调用顺序保持左结合。
- 正运动学：`X = jx + rx`、`Y = jy + ry`、`Z = jz + pivot_length + rz`；`B = jb`、`C = jc`、`W = jw`。
- 逆运动学：`X = px - rx`、`Y = py - ry`、`Z = pz - pivot_length - rz`。
- `A/U/V` 可选轴保持原有条件：`JA/JU/JV` 未定义时写 0，否则透传。
- `B` 轴方向沿用原文档的「与常规方向相反」定义，未作修改。

## 已删除的旧代码

- `5axiskins.c` 中 `static PmCartesian s2r(...)` 函数。
- 正运动学中 `s2r(...)` 调用与 `pos->tran.x/y/z` 的 C 计算公式。
- 逆运动学中 `s2r(...)` 调用与 `P.tran.x/y/z` 的 C 计算公式。
- 不再需要的 `rtapi_math.h`、`posemath.h` 头文件。
- `src/Makefile` 中 `5axiskins-objs` 对应的 `libnml/posemath/_posemath.o` 与 `libnml/posemath/sincos.o $(MATHSTUB)`，经确认本插件及其链接的 `kins_util.o`、`switchkins.o`、`userkfuncs.o` 都不再引用这些对象；其他插件（pentakins、rotarydeltakins 等）的规则未动。

## 保留的 C 接口

C 保留 `kinematicsForward`、`kinematicsInverse`、`kinematicsSwitch`、`kinematicsSwitchable`、`kinematicsType`、`rtapi_app_main`、`rtapi_app_exit`、`hal_init`/`hal_ready`/`hal_exit`、`EXPORT_SYMBOL`、`MODULE_LICENSE` 及 switchkins 的 `RTAPI_MP_STRING` 参数。以下内容未改：

- `fiveaxis_KinematicsSetup` 的坐标解析、必需坐标检查、重复字母与 principal joint 选择逻辑。
- `switchkinsSetup` 中的 `identityfirst` 判断与 `kset0/1/2`、`kfwd0/1/2`、`kinv0/1/2` 分配。
- `map_coordinates_to_jnumbers`、`position_to_mapped_joints` 公共映射（未修改 `kins_util.c`）。
- `pivot-length` HAL 引脚：名称 `%s.pivot-length`、`HAL_IN`、`hal_float_t`、默认值 250。C 在每次正逆调用入口读取 `*haldata->pivot_length`，不做缓存；Rust 不保存 HAL 地址。
- 返回值和 flags 语义：正逆函数在初始化成功且指针有效时返回 0，不写 `fflags`/`iflags`；switchkins 的返回值保持原样。

公共 switchkins 未检查各个 setup 回调返回值。本插件在 HAL 分配或引脚注册失败后拒绝桥式正逆计算，返回 -1。check-bridge5 包含引脚注册失败测试。

## FFI 边界

Rust 接收一个 `&mut [f64; 9]` 的 `XYZABCUVW` 数组和一个 `&[f64; 1]` 参数数组（仅 `pivot_length` 当前值），原地更新数组；仅借用调用方的两个栈数组、不保留地址、不复制 `EmcPose` 布局。

```c
typedef void bridge5_transform(double axes[9], const double params[1]);
extern bridge5_transform rust_bridge5_forward, rust_bridge5_inverse;
```

`EmcPose` 仍由 C 读写字段。逆运动学结果由 C 组装成 `EmcPose P` 后调用既有 `position_to_mapped_joints` 写入全部映射关节，未在 Rust 中重建公共映射。

## 构建方式

- `src/rust/kinematics/module.mk`：`KINEMATICS_RUST` 增加 `bridge5.rs`；`KINEMATICS_PLUGINS` 增加 `../rtlib/5axiskins.so`，沿用 P1-02 的单一 `objects/kinematics_rust.o`，五个插件共享，不重复编译 crate，并使用 `-Wl,--gc-sections` 清除本插件未引用的其他变换函数。
- `src/Makefile`：仅删除 5axiskins 的 posemath/sincos 冗余链接项；未新增任何 Rust 对象。
- `packaging/linuxcnc-rs/package.sh`：模块存在性检查加入 `5axiskins`。

## 差分测试方法

从基线 SHA 把 `src/` 提取到独立目录，复用已有 USPACE configure 输出，重新编译原版纯 C 的 `5axiskins.so`；新版本在另一独立构建目录编译。`rust/kinematics/tests/compare_bridge5.c` 把两个插件以 `RTLD_LOCAL` 同时载入同一进程，通过真实导出的 `kinematicsForward`、`kinematicsInverse`、`kinematicsSwitch`、`kinematicsType` 调用，并用 `rtapi_info_address_coordinates`/`rtapi_info_address_sparm` 设置模块参数。

每个场景在三种 switchkins 类型下各跑 10000 组：每组生成新的 `XYZBC`、`W` 和 `pivot_length`，调用正运动学与逆运动学，比较全部九个坐标、全部关节输出（未映射关节用 -9999 哨兵）、flags 透传与返回值，并在桥式模式（默认类型 0，identityfirst 时为类型 1）再跑 10000 组正逆往返。`kinematicsSwitch` 额外验证合法类型 0/1/2 返回 0、非法类型 3 返回 -1，且随后 forward 也失败。另以固定输入确认 sparm 是否把类型 0 设为 identity（`identityfirst`）或桥式，避免参数未生效却互相「一致」。

五个场景：默认 `xyzbcw`、自定义顺序 `ZYXBCW`、重复字母 `xyzbcwy`、可选轴 `xyzabcuvw`、`xyzbcw` + `identityfirst`。随机种子固定为 12345。

## 实际测试结果

- 原有 52 项 Rust 测试全部通过；新增 `tests/bridge5.rs` 16 项，合计 68 项，`sh src/rust/test-debian12.sh` 通过。
- Rust 单元测试覆盖：全零、B=0/C=0、B=±90、B=90/C=±90、B=±180、C=±360 与多圈、近零角、正负/大小 XYZ、W 正负与 W=0、pivot_length=0 与非零、pivot_length 动态变化、pivot_length+W=0、可选 A/U/V 透传、正逆往返与逆正往返，并用独立公式计算期望值。
- 差分测试每个场景 3 类型 × 20000 次方向调用（正+逆）+ 10000 次往返；共 300000 次方向对照（其中 100000 次为桥式变换），另有 50000 组桥式往返。逐关节核对恢复值，重复关节以首个对应关节为准，最大往返绝对误差为 5.68434e-13。

| 场景 | 正运动学样本 | 逆运动学样本 | 最大绝对误差 | 最大相对误差 | 失败 |
| --- | --- | --- | --- | --- | --- |
| `xyzbcw` 默认 | 30000 | 30000 | 0 | 0 | 0 |
| `ZYXBCW` 自定义顺序 | 30000 | 30000 | 0 | 0 | 0 |
| `xyzbcwy` 重复关节 | 30000 | 30000 | 0 | 0 | 0 |
| `xyzabcuvw` 可选轴 | 30000 | 30000 | 0 | 0 | 0 |
| `xyzbcw` + `identityfirst` | 30000 | 30000 | 0 | 0 | 0 |

浮点标准为 `abs(actual - expected) <= 1e-9 + 1e-12 * abs(expected)`；flags 和返回值精确比较。`check-trt`（120000 次方向对照）和 `check-axes`（40000 次）继续通过，均无回归。

## 正式插件编译结果

在独立源码目录（复用 `p0-build.iN4kSb` 的 configure 输出）中执行：

```sh
make -C src -j2 ../rtlib/5axiskins.so ../rtlib/corexykins.so \
  ../rtlib/rotatekins.so ../rtlib/xyzac-trt-kins.so ../rtlib/xyzbc-trt-kins.so
```

五个插件均成功生成。`5axiskins.so` 导出符号与基线 `nm -D --defined-only` 完全一致（`kinematicsForward/Inverse/Switch/Switchable/Type`、`rtapi_app_main/exit`、`rtapi_info_*`）；`objdump -t` 仅有 `rust_bridge5_forward/inverse`，其余 Rust 函数被 `--gc-sections` 清除；未定义符号只剩 `hal_*`、`rtapi_*`、`sin`/`cos` 和 glibc 常规项，不再有 `acos`/`atan2`/`fmax`/`sqrt`；`ldd` 只依赖 libm 和 libc。修改 `bridge5.rs` 后确认会重新调用 rustc 并重新链接五个插件。五个插件的导出符号与各自基线一致，`objects/kinematics_rust.o` 只编译一次。

## 尚未完成的验证

- 完整 Debian 打包（`bash build.sh`）：本机缺少 Debian 构建依赖，`dpkg-checkbuilddeps` 报告 `debhelper-compat (= 13)`、`dh-python`、`docbook-xsl`、`asciidoc`、`imagemagick`、`asciidoc-dblatex`、`intltool`、`libboost-python-dev`、`libgtk2.0-dev`、`libmodbus-dev (>= 3.0)`、`libgpiod-dev`、`libeditreadline-dev`、`libusb-1.0-0-dev`、`libxmu-dev`、`netpbm`、`po4a`、`tcl8.6-dev`、`tk8.6-dev`、`xvfb`、`yapps2`，完整 deb 构建和安装未执行。
- 全量 `make modules`：在复用配置的构建目录中因 `hostmot2-serial.h` 搜索路径缺失而失败（`mesa_uart.c`/`mesa_7i65.c`），与本次修改无关；本次只编译并验证了五个运动学插件。该问题需要在具备完整依赖和头文件安装步骤的标准构建中复核。
- 真实 HAL 调度下的插件加载、最坏执行时间与实时性。
- 使用真实机床配置、Mesa 卡或实际电机的验证。

以上仅完成离线软件层面的验证，不是实机验证，也未启动机床或连接任何硬件。

## 已知风险

- Rust 只保留 `rust_bridge5_forward/inverse` 两个入口；`s2r` 为内部函数。若以后需要单独测试或调用 `s2r`，需另行导出。
- `s2r` 的三角函数调用顺序为 `sin(p)`、`cos(p)`、`sin(t)`、`cos(t)`，与原 C 的调用位置不同但数学等价；差分对照最大误差为 0，不同 libm 版本仍可能有 last-bit 差异。
- 差分测试的 HAL 桩只模拟 `kinstype.is-*`、`pivot-length`、`userk.fct/ict` 引脚分配，不覆盖真实 HAL 调度与引脚变化时机。
- `compare_bridge5.c` 的 `kinematicsSwitch(3)` 后 forward 必须失败这一断言依赖 switchkins 的现状；如果未来 switchkins 改变非法类型行为，需要同步更新测试。
