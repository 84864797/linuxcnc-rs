# P1-04 Trivkins 与公共关节映射

基线为 `417b493fb5767f29023eb032ebdcf76e64c5c964`，`src/emc/kinematics/kins_util.c` 和 `src/emc/kinematics/trivkins.c` 是唯一行为基准。本次迁移坐标字母解析、主关节选择、重复关节展开和 identity 正逆变换核心，供 `trivkins.so` 以及所有链接 `kins_util.o` 的运动学插件共用。

## 迁移前后架构

迁移前，`kins_util.c` 用 9 个主关节静态变量（`JX`..`JW`）、9 个关节位图（`X_joints_bitmap`..`W_joints_bitmap`）、`map_initialized` 和 `used_coordinates` 保存映射，并逐字符解析 coordinates 字符串、逐位检查位图完成两个方向的转换。`identityKinematicsForward/Inverse` 和 `map_coordinates_to_jnumbers`、`mapped_joints_to_position`、`position_to_mapped_joints` 都在 C 中实现。

迁移后：

- C 侧 `kins_util.c` 保留一个固定容量的 `struct kins_map`（每个插件一份，静态分配）和错误消息。
- `rust/kinematics/src/mapping.rs` 实现解析、主关节选择、重复关节展开和两向转换。
- C 的公开函数保留原签名，内部调用 Rust 入口；`identityKinematicsSetup/Forward/Inverse` 仍为 C 实现，按其语义调用上述转换。
- `trivkins.c` 代码没有改动：它原本就通过 `identityKinematicsForward/Inverse` 和 `identityKinematicsSetup` 工作。

## C 函数与 Rust 函数对应关系

| 保留的 C 公开函数 | Rust 入口 | Rust 函数 |
| --- | --- | --- |
| `map_coordinates_to_jnumbers()` | `rust_kins_map_parse` | `AxisMap::map_coordinates` |
| `mapped_joints_to_position()` | `rust_kins_joints_to_pose` | `AxisMap::for_principals` |
| `position_to_mapped_joints()` | `rust_kins_pose_to_joints`、`rust_kins_axis_mask` | `AxisMap::for_joints`、`AxisMap::axis_mask` |
| `identityKinematicsForward()` | `rust_kins_joints_to_pose`（经 `mapped_joints_to_position`） | `AxisMap::for_principals` |
| `identityKinematicsInverse()` | `rust_kins_pose_to_joints`（经 `position_to_mapped_joints`） | `AxisMap::for_joints` |

`rust_kins_map_parse` 的参数为：coordinates 指针和长度、`max_joints`、`allow_duplicates`、输出的 `axis_for_joint[16]`、`struct kins_map *`、`detail *`。返回值与错误类别如下（C 与 Rust 各定义一份常量，值一致）：

| 代码 | 含义 | `detail` |
| --- | --- | --- |
| 0 | 成功 | - |
| -1 | coordinates 超过 32 字符 | - |
| -2 | 与首次建立的 coordinates 不一致（不区分大小写比较） | - |
| -3 | `max_joints` 不在 1..16 | - |
| -4 | 非法字符 | 该字符 |
| -5 | 坐标数量超过 `max_joints` 或 16 | - |
| -6 | 没有解析到任何字母（空串、纯空白、以空白结尾） | - |
| -7 | 不允许重复字母时出现重复 | 轴字母序号 |
| -8 | 空指针或长度参数非法 | - |

C 按原来的 `rtapi_print_msg` 文本输出对应错误消息。

## 公共映射的数据结构

`struct kins_map`（C）与 `#[repr(C)] struct AxisMap`（Rust）布局一致，`kins_util.c` 中有 `_Static_assert` 校验 `sizeof` 和各字段偏移，Rust 测试也检查同一组数值（大小 152 字节，对齐 4）：

| 字段 | 类型 | 含义 |
| --- | --- | --- |
| `principal[9]` | `int32_t` | 每个轴字母的首个关节，未配置为 -1 |
| `joint_axis[16]` | `int32_t` | 每个关节对应的轴字母，未映射为 -1 |
| `configured` | `uint32_t` | 已配置轴字母集合 |
| `njoints` | `int32_t` | 解析出的关节数量 |
| `initialized` | `int32_t` | 成功建立映射后为 1 |
| `used_len` | `int32_t` | 已记录 coordinates 长度，0 表示尚未记录 |
| `used[33]` | `uint8_t` | 首次 coordinates 的原文（NUL 结尾），用于后续比较 |

映射只在 setup 阶段写入；实时路径只读取。Rust 没有任何全局可变状态，也不在实时调用中解析字符串或分配内存。

## 主关节选择规则

与基线相同：按 coordinates 从左到右，每个字母依次占用一个关节号（关节号从 0 开始）；同一字母第一次出现的关节号是该轴的 `principal`，每个关节都记录在 `joint_axis` 中。例如 `XYYZ` 和 `XYZY` 的 Y 主关节都是 1，逆向分别写回 1、2 和 1、3。

正运动学使用主关节：`pose[axis] = joints[principal[axis]]`。逆运动学把 `pose[axis]` 写入该轴的全部关节。

## 双驱关节展开规则

逆运动学的展开依据 `joint_axis[j]`：对每个 `j < max_joints` 且 `joint_axis[j] >= 0` 的关节，写入 `pose[joint_axis[j]]`。重复关节不必相邻，`XYZY`、`xyzx`、`xyyzb` 等都按字母表逐个展开。未映射的关节保持调用者原值。正运动学只取主关节，不计算平均值，也不修正两个关节差。

## 未映射字段保留规则

- 正运动学只写 `pose` 中实际映射到的轴字段，其余字段保持调用者原值。
- 逆运动学只写 `joints[0..max_joints]` 中实际映射到的关节，其余元素保持调用者原值。
- C 侧通过 Rust 返回的轴掩码决定读写哪些 `EmcPose` 字段：正向只对掩码中的轴字段赋值；逆向只从掩码中的字段取值。因此不会读取调用者未初始化的字段，也不会把整份 `EmcPose` 清零。

`max_joints` 的效果与基线一致：只有关节号小于 `max_joints` 的映射参与该次转换；`max_joints <= 0` 时不写任何字段（返回 0）；大于 16 时按 16 截断（基线会对超过 31 的位移产生未定义行为，实际调用方从不这样传）。

## 初始化顺序与生命周期

与基线逐条一致：

1. 首次调用记录 coordinates（非空时写入 `used`，`used_len` 置为长度；空串仍保持 `used_len == 0`，等价于未记录）。
2. 后续调用与 `used` 作 ASCII 大小写不敏感比较；不同则报 `altered` 并拒绝。
3. `max_joints` 校验、临时轴表置为 -1。
4. 逐字符解析；空白（空格、制表符）跳过；非法字符或数量超限立即失败。
5. 循环结束仍没有得到字母（含空串、纯空白、末尾为空白）则报 `missing`；这是原 C 循环的实际行为。
6. 不允许重复时检查重复字母（大小写视为同一字母）。
7. 成功后才更新 `principal`、`joint_axis`、`configured`、`njoints` 并置 `initialized = 1`。
8. 失败的解析不改动已有映射，但不回滚 `used`：这一点与原 C 相同，即第一次失败后，后续不同字符串会被判为 `altered`，同一字符串可重试。

只有成功初始化后才更新有效关节数，使用 `map.njoints`，不把空格或制表符计为关节。首次初始化失败时拒绝转换。后续初始化失败时保留已生效的映射和长度。正逆入口透传底层错误。每个动态插件独立保存状态。

## FFI 安全约束

- 只在 `setup` 阶段接受 coordinates 字符串指针和长度（长度由 C 的有界 `strnlen` 给出），逐字节解析，不保留该指针。
- 实时入口按索引读取已映射的主关节或有效坐标，并只写入对应输出。有效范围为调用方指定的关节上限与 16 中较小者。未初始化的输出存储不构造 Rust 切片，调用方必须保证有效槽位的内存范围和对齐。
- 不使用受外部位影响的全局可变状态；不把 Rust 引用保存到调用之外；不复制 `EmcPose` 布局，C 保留字段读写。
- 所有索引访问要么由循环迭代器限定，要么用 `get`/`get_mut` 处理；没有 `unwrap`、`expect`、`panic!`，Rust 对象中没有 `panic_bounds_check` 引用（用 `nm -u` 验证）。
- 只有 `sin`/`cos`（既有数学模块）和 `memcpy` 由 libc 提供，不引入动态 Rust 运行库依赖。

## 所有受影响插件

`kins_util.o` 被 8 个插件链接：`trivkins.so`、`genhexkins.so`、`genserkins.so`、`xyzac-trt-kins.so`、`xyzbc-trt-kins.so`、`scarakins.so`、`pumakins.so`、`5axiskins.so`。这些插件都在 `KINEMATICS_PLUGINS` 中取得 `objects/kinematics_rust.o` 依赖并使用 `--gc-sections`；`corexykins.so`、`rotatekins.so` 只依赖各自的 Rust 变换（未被 `kins_util` 引用），`genhexkins`、`genserkins`、`scarakins`、`pumakins` 的机器人数学算法未修改。其他两个 Rust 模块 `motmod.so`、`homemod.so`、`tpmod_rust.so` 的构建不受影响。

## 已删除的旧代码

- `kins_util.c` 中的逐字符 `switch` 解析循环、`dups` 重复检测、`found` 检查、按 `axis_idx_for_jno[jno]` 的 9 路 `if` 主关节/位图赋值循环。
- 9 个 `JX..JW`、9 个 `*_joints_bitmap` 静态变量及其 `if (bit & X_joints_bitmap) pos->... = joints[JX]` 形式的正逆转换循环、`map_initialized`、`used_coordinates` 静态数组、`MAX_COORDINATES_CHARS` 宏（移入结构体常量）。
- `mapped_joints_to_position`、`position_to_mapped_joints` 中直接访问上述变量的循环。

保留：`kinematics.h` 声明的 6 个公开函数（`map_coordinates_to_jnumbers`、`mapped_joints_to_position`、`position_to_mapped_joints`、`identityKinematicsSetup/Forward/Inverse`）及签名；`trivkins.c` 全部代码与模块参数；`identityKinematicsSetup` 的打印与 `islathe` 判断；HAL/RTAPI 生命周期；错误消息。

## 测试命令

```sh
cargo test --locked --offline --manifest-path src/Cargo.toml
sh src/rust/test-debian12.sh
# 在已配置的 USPACE 构建目录：
make -C src -j2 ../rtlib/trivkins.so ../rtlib/genhexkins.so ../rtlib/genserkins.so \
  ../rtlib/xyzac-trt-kins.so ../rtlib/xyzbc-trt-kins.so ../rtlib/scarakins.so \
  ../rtlib/pumakins.so ../rtlib/5axiskins.so ../rtlib/corexykins.so ../rtlib/rotatekins.so
KINS_REFERENCE=/path/to/baseline/rtlib make -C src check-mapping
TRT_REFERENCE=/path/to/baseline/rtlib make -C src check-trt
KINS_REFERENCE=/path/to/baseline/rtlib make -C src check-axes
KINS_REFERENCE=/path/to/baseline/rtlib make -C src check-bridge5
```

`check-mapping` 做两件事：

1. `compare_trivkins.c` 把基线（基线 SHA 构建的纯 C `trivkins.so`）与新版 `trivkins.so` 以 `RTLD_LOCAL` 载入同一进程，用 `rtapi_info_address_coordinates`/`rtapi_info_address_kinstype` 设置模块参数；每个配置 10000 组正运动学 + 10000 组逆运动学，种子 12345，随机 `joints[16]` 和 `pose[9]`，对全部输出逐位比较（`memcmp`），并独立计算期望映射验证主关节、重复展开、未映射字段保留，比较 flags 与返回码，`kinematicsType` 也按 kinstype 参数核对。
2. `kins_util_test.c` 直接链接 `objects/rtemc/kinematics/kins_util.o` 与 `objects/kinematics_rust.o`，每个用例单独进程：未初始化调用、基本映射、重复初始化（相同/大小写变体/不一致拒绝）、失败后的状态、空指针、非法字符、空白/末尾空白/空串、超长字符串、`max_joints` 越界、坐标多于 `max_joints`、17 字母边界（检查数组哨兵）、不允许重复的重复字母（大小写等价）、`identityKinematicsSetup/Forward/Inverse` 及初始化失败。

## 实际测试结果

- 原有 68 项 Rust 测试全部通过；新增 `tests/mapping.rs` 24 项，合计 92 项。
- Rust 单元测试覆盖：XYZ 三轴、XZ 车床、四轴、五轴、九轴、自定义顺序、大小写混排、空格和制表符、重复关节、不连续重复关节（`XYZY`）、主关节选择、多个重复坐标（`XYYZZ`、`XXYZ`）、允许/禁止重复、未映射轴保留、未映射关节保留、`max_joints` 边界、非法 `max_joints`、非法字符、空串、超长字符串、重复初始化、错误后的状态、未初始化调用，以及 FFI 入口的空指针/错误详情、`struct` 布局。
- `check-mapping` 差分：26 次进程调用（14 个题目要求的坐标组合 + 默认 `-` + 带空格 `"X Y Z"` + 制表符分隔 + 9 个 kinstype 取值 `- b B f F i I 1 9`），每次 20000 次方向调用；另外对 `configs/` 中出现的39 种实际参数组合各跑 1 次。全部逐位一致。
- `check-trt`（120000 次方向对照）、`check-axes`（40000 次）、`check-bridge5`（5 场景 × 3 类型，含往返）继续通过，最大绝对误差 0。
- 直接 C API 测试 20 个用例在普通构建和 ASan+UBSan 构建下都通过，无 sanitizer 报告。

| 项目 | 结果 |
| --- | --- |
| 正运动学对照 | 基线/新版逐位一致，最大绝对误差 0 |
| 逆运动学对照 | 基线/新版逐位一致，最大绝对误差 0 |
| 失败样本 | 0 |
| 未映射字段检查 | 正逆两向均验证哨兵未被覆盖 |
| `configs/` 扫描 | 249 个 INI，39 种参数组合 |
| 重复初始化 | Rust 单元测试 + 直接 C API 测试通过 |

## 实际配置扫描

仅扫描 Git 跟踪的 INI，在 [KINS] 段查找直接指定 trivkins 的 KINEMATICS 行。按文件计 249 个，含 28 种显式坐标字符串。保留大小写和默认参数，共 39 种参数组合，全部逐位通过。没有执行配置或加载硬件。先在新版构建目录执行 check-mapping，再从仓库根目录复测：

```sh
python3 src/rust/kinematics/tests/check_configs.py /path/to/baseline /path/to/new-build
```

## 正式插件编译结果

在独立复制并同步本次源码的 USPACE 配置目录（`p1-04-build`，复用 `p0-build.iN4kSb` 的 configure 输出）中 `make -j2` 重新编译 10 个插件，全部成功：

- `trivkins.so`、`genhexkins.so`、`genserkins.so`、`xyzac-trt-kins.so`、`xyzbc-trt-kins.so`、`scarakins.so`、`pumakins.so`、`5axiskins.so`：`nm -D --defined-only` 的导出符号与基线逐一相同；`objdump -t` 显示 4 个 `rust_kins_*` 本地符号；`nm -u` 没有未解析的 Rust 符号；`ldd` 只有 libm/libc；没有 Rust 符号被导出。
- `5axiskins.so` 另含 `rust_bridge5_*`；`corexykins.so`、`rotatekins.so` 只含 `rust_corexy_*`/`rust_rotate_*`，未受本次影响。
- `git diff` 验证 `objects/kinematics_rust.o` 只编译一次、十个插件共享；修改 `mapping.rs` 后 `make V=1` 确认重新调用 rustc 并重新链接；清空对象后 `make -j2` 可重新生成全部 10 个插件。`motmod.so`、`homemod.so`、`tpmod_rust.so` 也仍能正常链接。

## 构建和打包验收

清除了 motion-logger 对已删除的 simple_tp.c 的依赖，复用 motmod 的 Rust 核心对象。Debian 12 隔离环境中复用已提取的依赖和配置，增量完成 build-software、暂存安装及 deb 打包。解包后核对十个插件与测试产物一致，启动器 --pathview-check 通过。未在干净系统从头安装依赖或安装软件包。

## 尚未完成的验证

- 真实 HAL 调度下的插件加载、最坏执行时间与实时性。
- 使用真实机床配置、Mesa 卡或实际电机的验证；本次只做离线软件验证，未启动机床、未加载用户配置、未连接硬件。

## 已知风险与兼容性说明

- **安全修复带来的行为差异（异常输入）**：原 C 在 `max_joints = 16` 且 coordinates 有 17 个字母时，会先写 `axis_idx_for_jno[16]`（超出 16 个元素的契约）再报错。ASan 下用基线代码验证了该越界写（对 20 元素测试数组可见 guard 被覆盖）。Rust 在写入前拒绝，返回 -1 但不越界；正常配置不受影响。
- **空指针**：原 C 对 `coordinates == NULL` 会在 `strlen` 处崩溃（ASan 下基线 SEGV）；新实现返回 -1 并打印错误。原函数内部 `if (coords == NULL) coords = "XYZABCUVW"` 的分支因前面 `strlen` 已解引用而不可达，本次没有恢复该默认行为。实际调用方（`trivkins.c` 的默认值、`switchkins.c` 回退到 `required_coordinates`）从不传 NULL。
- **`mapped_joints_to_position`/`position_to_mapped_joints` 的空指针**：原 C 未检查，新实现返回 -1。正常调用方均传有效指针。
- **`max_joints > 16`**：原 C 的循环和位移在 31 以上是未定义行为；Rust 截断到 16。现有调用方传入的都 ≤ 16。
- **失败初始化不回滚 `used`**：沿用原 C 行为（首次失败的 coordinates 仍被记录，后续不同字符串报 `altered`，同一字符串可重试）。这是有意的兼容性保留，已在 Rust 测试和直接 C API 测试中锁定。
- 末尾空白、纯空白、空串按原 C 循环的 `!found` 规则报 `missing`，不是配置错误的新行为。
- `struct kins_map` 与 `AxisMap` 的布局一致性由 C 的 `_Static_assert` 和 Rust 单元测试两侧检查；若后续修改字段必须同步两处。
- 差分测试只覆盖插件导出的公开函数与 `kins_util.c` 的公开函数，不覆盖 HAL 内部调用顺序、`motion` 的调用时机和线程模型。
- `trivkins.so` 的打包存在性检查原本就存在于 `packaging/linuxcnc-rs/package.sh`，本次没有重复添加。
