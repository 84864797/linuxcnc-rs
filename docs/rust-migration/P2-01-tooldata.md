# P2-01 Tooldata 刀具数据管理

基线为 `dbfa63e`。本次迁移 `src/emc/tooldata/tooldata_common.cc` 的刀具表算法到 Rust crate `src/rust/tooldata/`，并接入正式 `libtooldata.so.0`。

## 迁移范围

| 原 C++ 位置 | 迁移后的 Rust 实现 |
| --- | --- |
| `tooldata_entry_init` | `rust_tooldata_entry_init` / `ToolData::empty` |
| `tooldata_init`、`tooldata_set_db`、`tooldata_add_init` | `rust_tooldata_init`、`rust_tooldata_set_db`、`rust_tooldata_add_init` |
| `tooldata_read_entry`（行解析、P 刀位逻辑、随机/非随机、注释） | `rust_tooldata_read_entry` → `parse_into` |
| `tooldata_format_toolline`（字段格式） | `rust_tooldata_format_toolline` → `format_line` |
| `tooldata_load` / `tooldata_save` / 内部 `write_tool_line` | `rust_tooldata_load` / `rust_tooldata_save` |
| `tooldata_find_index_for_tool`（mmap 与 NML 的循环） | `rust_tooldata_find_index`，由两个后端分别以对应参数调用 |

仍然保留在 C++ 的部分（存储后端和系统接口）：

- `tooldata_mmap.cc`：共享内存映射、`rtapi_mutex` 锁、`tooldata_put/get/reset/last_index_*`、`tool_mmap_*`。
- `tooldata_nml.cc`：NML 表注册和 `tooldata_put/get/reset`。
- `tooldata_db.cc`：fork/exec/pipe 外部刀具数据库进程与协议收发（`db_init`、`db_getall`、`db_notify`）；其行解析/格式化仍通过上述公共函数间接使用 Rust。
- `tool_mmap_read.cc`、`tool_watch.cc`：独立工具程序。

## C 接口与 FFI

`tooldata.hh` 的公开声明保持不变。`tooldata_common.cc` 变成薄封装，模块状态 `struct tooldata_common_state` 由 C 持有（`tooldata_rust.h`），包含 `is_random_toolchanger`、`nonrandom_idx`、`add_init_initialized`、`db_mode` 四个 `int`，与 Rust `#[repr(C)] struct ToolState` 布局一致。

`CANON_TOOL_TABLE` 在 Rust 中为 `#[repr(C)] ToolData`：`i32 toolno`、`i32 pocketno`、`offset: [f64; 9]`、`f64 diameter`、`f64 frontangle`、`f64 backangle`、`i32 orientation`。C++ 一侧在 `compare.cc` 中检查了行为，Rust 测试检查 `size_of = 112`、`align_of = 8` 和字段偏移（0/4/8/80/88/96/104）。

存储后端通过 C 导出的桥接函数提供给 Rust：

- `tooldata_bridge_get` / `tooldata_bridge_put`（对应 `tooldata_get` / `tooldata_put`）
- `tooldata_bridge_reset`
- `tooldata_bridge_last_index_set`
- `tooldata_bridge_db_getall`

Rust 只在这些函数参数有效时调用它们；指针为空时返回错误或跳过，不崩溃。不保留调用方指针。Rust 用 libc 的 `strtol`/`strtod` 做 `%d`/`%lf` 前缀解析，用 `snprintf` 生成与 C 完全一致的 `%+f`/`%.0f`/`%d` 输出，用 `fopen`/`fgets`/`fclose`/`feof` 执行文件循环。

## 解析与格式语义

保持原实现的行为：

- 行首 `;` 直接忽略；按 `;` 切分第一段，剩余部分作为注释，按 `\n` 截断；空白行（第一段长度 ≤ 1）返回 0。
- 字段以空格切分（`strtok_r` 语义，仅空格），`toupper(token[0])` 决定字段：`T P D X Y Z A B C U V W I J Q`；未知 token 除了以换行开头外都使该行无效。
- `P` 字段：随机换刀器直接用 P 值作为刀套；非随机换刀器忽略 P 值并顺序使用 `nonrandom_idx`（从 1 开始），检查 `nonrandom_idx` 与 `idx` 的 `0..CANON_POCKETS_MAX` 范围并输出原来的提示文字。
- 初始化未完成或非法行返回 -1；合法行返回刀套号 `idx`；忽略行返回 0。
- 注释在写入 `ttcomments[idx]` 时保留原文（包括前导空格），与原始 `strcpy` 相同；写入限制在 `CANON_TOOL_ENTRY_LEN-1`。
- 格式化顺序为 `T%-3d P%-3d`、`D X Y Z A B C U V W I J`、`Q`，`ignore_zero_values` 时跳过零值字段，零值使用 `%.0f`，非零使用 `%+f`；最后追加 ` ;<comment>\n`。格式化写入调用者的固定缓冲，磁盘记录为换行和终止符预留空间，只截短注释。数值字段过长时保存失败。
- `find_index`：`toolno == -1` 返回 -1；mmap 非随机且 `toolno == 0` 返回 0（NML 没有这条特例）；其余从 0 扫描，遇到索引 0 的匹配后继续寻找非零刀套。
- `load` 打开文件并检查首次读取，随后清空注释、`reset` 并逐行加载；非随机时把出现在主轴袋（pocket 0）中的同号刀具复制回 pocket 0（主轴上料）；`save` 在随机模式从 0 开始写、非随机从 1 开始写；`db_mode == DB_ACTIVE` 时 `load` 只触发 `db_getall`，`save` 仅随机模式写 `./db_spindle.tbl`。

## 初始化与失败处理

与原实现一致的顺序：`tooldata_init()` 设置随机标志；`tooldata_add_init(start)` 设置计数器并记 `add_init_initialized`；`tooldata_add_init` 未调用时 `tooldata_read_entry` 返回 -1 并打印 `!!! PROBLEM no init`；`load` 内部相当于 `add_init(1)`。

安全差异（有意）：

- `tooldata_read_entry(NULL, ...)`：原实现会崩溃，新实现返回 -1。
- `tooldata_load`/`tooldata_save` 的 NULL 文件名：原实现 `filename[0]` 会崩溃，新实现分别返回 -1（`save` 在非 DB 模式且空串时仍按原流程继续尝试打开空文件并失败）；`tooldata_save(NULL, ...)` 在 DB 模式仍会被替换为 `./db_spindle.tbl`。
- 写注释使用有界复制，不再可能越过 256 字节的注释缓冲。
- `tool_mmap_base == 0` 时 `tooldata_find_index_for_tool` 返回 -1（原实现会在 `tooldata_header_t` 访问处崩溃）。

## 正式构建接入

- `src/rust/tooldata/Cargo.toml` 加入 `src/Cargo.toml` 工作区成员并更新 `src/Cargo.lock`。
- `src/rust/tooldata/module.mk` 规则编译唯一的 `objects/tooldata_rust.o`（`--emit=obj -Cpanic=abort -Crelocation-model=pic -O`），并通过 `../lib/libtooldata.so.0: objects/tooldata_rust.o` 将其加入正式库的链接依赖。
- `src/Makefile` 在 uspace 分支 `include rust/tooldata/module.mk`。`emc/tooldata/Submakefile` 未新增任何编译步骤，Rust 对象只编译一次。
- 旧的 `tooldata_common.cc` 逐字符解析、重复计数、位图循环、格式化宏、加载/保存循环和 `find_index` 循环已删除；`tooldata_mmap.cc`/`tooldata_nml.cc` 的 `find_index` 改为调用 Rust，其他存储代码保留。
- `libtooldata.so.0` 原有导出符号保持（另含新导出 `rust_tooldata_*` 与 `tooldata_bridge_*`，无同名冲突）；`ldd` 仍只依赖 libc/libm；没有 Rust 运行库依赖。

## 审查后的行为

- 超出 i32 的刀具编号、刀套编号、方向和非有限浮点数被拒绝。单行解析失败不会覆盖 P0。文件加载沿用跳过非法行的语义。
- 读取、写入和关闭失败返回错误。普通用户拥有、可写且只有一个硬链接的既有常规刀具表先写同目录临时文件，刷新成功后替换。符号链接、多硬链接、特殊设备及新文件仍走直接写入路径。替换保留普通权限位，不复制扩展属性。
- Rust 编码刀具数据库的 l、u、p 通知，C++ 负责管道和进程。数据库回调期间不持有可变状态引用。锁超时不再释放其他进程的互斥锁。
- `tests/model.rs` 单独检查长注释、整数溢出、非有限数值、读目录、写入 /dev/full 和数据库消息。异常输入不要求复现基线缺陷。

## 初次迁移测试

Rust 单元测试 `src/rust/tooldata/tests/model.rs`（12 项，模拟存储桥接）覆盖：`ToolData` 默认值、完整字段行解析、注释与行首 `;`、空行/非法行、非随机刀位计数、随机刀位、越界刀套、格式化（含 `ignore_zero`、注释、宽度）、`find_index` 两种后端规则（含 0 号刀套特例）、`load`/`save` 往返（文件读取失败行提示）、字段布局。

差分测试 `src/rust/tooldata/tests/compare.cc`：同一程序链接 `libtooldata.so.0`，分别通过 `LD_LIBRARY_PATH` 选择基线（`dbfa63e` 的 `tooldata_common.cc` 等原样、在 `p1-04-build` 目录编译出的 `libtooldata.so.0`）和新库（本次构建的 `p2-build/lib/libtooldata.so.0`），对 random 与 nonrandom 两种模式各执行：

- `tooldata_read_entry` 18 组行（正常、标签大小写、科学计数、缺省 P、非法字段、越界、注释与空行）
- 每步后完整打印所有非空刀套、注释
- `tooldata_format_toolline`（ignore 0/1、有/无注释）
- `tooldata_save` 输出文件内容
- 清空后 `tooldata_load` 及全部刀套/注释
- `tooldata_find_index_for_tool` 12 个输入
- 非法行文件的 load 提示
- 非随机计数器边界（从 1000 起）

输出逐字节比较（`cmp`）。本次结果：random 373 行、nonrandom 427 行，两模式输出完全相同。

命令：

```sh
cargo test --locked --offline --manifest-path src/Cargo.toml
# 复用已有配置的临时 USPACE 构建目录：
make -C src -j2 ../lib/libtooldata.so.0
make -C src check-tooldata TOOLDATA_REFERENCE=/path/to/baseline/lib
```

## 尚未完成

- `tooldata_db.cc` 的进程协议（fork/exec/pipe、超时与信号处理）仍为 C++，未迁移。
- 真实机床配置、外部刀具数据库后端和 mmap/NML 多进程并发未做在线验证；只做了离线进程内差分。
- `tool_watch`、`tool_mmap_read` 程序行为未单独差分。

## 已知风险

- 注释复制、格式化截断按 256 字节上限有界实现，与原始无界 `strcpy` 在超长注释时可能不同（属于安全改进）。
- `libtooldata.so.0` 新增导出 Rust 符号；若后续需要隐藏，可加 visibility/版本脚本。
