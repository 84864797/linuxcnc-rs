# P2-02 INI 配置解析

基线为 `dbfa63e`。本次迁移 `src/libnml/inifile/inifile.cc` 的 INI 扫描核心到 `src/rust/inifile/`，并接入正式 `liblinuxcncini.so.0`。

## 迁移范围

| 原 C++ 位置 | 迁移后的 Rust 实现 |
| --- | --- |
| `IniFile::Find(const char*,...)` 的 section 定位、tag 扫描、重复序号、反斜杠续行、注释/空白、值提取与尾部空白裁剪 | `rust_inifile_find` |
| `IniFile::Find(int *, StrIntPair *)` 的 `sscanf("%i")` | `rust_inifile_parse_int` |
| `IniFile::Find(double *, StrDoublePair *)` 的 `sscanf("%lf")` | `rust_inifile_parse_double` |
| 上述两个函数的枚举表 `strcasecmp` 查找循环 | `rust_inifile_lookup_int` / `rust_inifile_lookup_double` |
| `check_line_endings`（CRLF 警告、歧义 CR 错误） | Rust 内部 `check_line_endings` |
| `SkipWhite` / `AfterEqual` | Rust 内部 `skip_white` / `after_equal` |

仍保留在 C++ 的部分：

- `IniFile` 类本身、`Open`/`Close`/`LockFile`/`CheckIfOpen`/`TildeExpansion`、`ThrowException` 和异常打印。
- 返回 `const char *` 的约定：线程局部缓冲区由 C++ 持有（`(LINELEN+2)*21`），Rust 只写入该缓冲区，不保存指针。
- `Find` 模板（`Find(T *result, ...)`）使用 `boost::lexical_cast` 的数值转换，以及 `FindString`/`FindPath` 的调用方适配。
- `inifile.hh` 的公开类接口、错误码枚举、`StrIntPair`/`StrDoublePair` 布局、`iniFind`/`iniFindInt`/`iniFindDouble` C 接口未变。
- `inivar` 命令行工具未改动，只通过库获得新实现。

## 机床配置

`src/rust/inifile/src/config.rs` 负责 AXIS 外部偏置比例、JOINT 回零与跟随误差默认值、SPINDLE 正反向限速、TRAJ 坐标掩码、HOME、速度、加速度和圆弧混合参数。HAL 浮点更新判断沿用 0.00001 阈值并过滤非有限值。C++ 适配器保留类型、单位、补偿文件、HAL 引脚与参数设置调用。字段读取异常在 C++ 回调内处理。

连续的多行参数独立组装。每个线程的返回缓冲支持一行正文和最多 20 次续行。使用以下命令对照配置目录中的字面节名和键名，重复键的序号另由单元测试覆盖。

```sh
python3 src/rust/inifile/tests/check_configs.py /path/to/old/liblinuxcncini.so.0 /path/to/new/liblinuxcncini.so.0
```

## 数据结构与接口

`inifile_rust.h` 声明的 C 接口：

```c
int rust_inifile_find(FILE *fp, const char *tag, const char *section, int num,
                      char *out, size_t out_cap, int *lineno);
int rust_inifile_parse_int(const char *s, int *out);
int rust_inifile_parse_double(const char *s, double *out);
int rust_inifile_lookup_int(const void *pairs, const char *s, int *out);
int rust_inifile_lookup_double(const void *pairs, const char *s, double *out);
```

`rust_inifile_find` 返回 `IniFile::ErrorCode`：`0` 成功、`2` section 未找到、`4` tag 未找到、`8` 转换/行尾错误、`0x20` 续行过多。`lineno` 输出最后读取的行号；`out` 得到 NUL 结尾的值（最大 `out_cap-1` 字节）。`pairs` 指向以 `pstr == NULL` 结尾的 `StrIntPair`/`StrDoublePair` 表（Rust 侧用等价的 `#[repr(C)]` 结构读取），`strcasecmp` 比较。

Rust 自持的工作缓冲与原先相同：`line[257]`、`eline[257*21]`、`bracket[257]`，所有访问使用裸指针和显式长度；不使用 `Vec`、`String`、堆分配或 `unwrap`，对象中不出现 panic 符号（`nm -u` 只列出 libc 的 `rewind/fgets/strtol/strtod/strcasecmp/fprintf/stderr`）。

## 语义保持

按原 `inifile.cc` 逐条保留：

- section 匹配：`sprintf("[%s]")` 前缀 `strncmp`，匹配后继续扫描；无匹配则 `ERR_SECTION_NOT_FOUND`。
- tag 匹配：只与第一个非空白字符比较，后面必须是空格、`\t`、`\r`、`\n` 或 `=`；`[` 开头且指定了 section 时 `ERR_TAG_NOT_FOUND`；`--num > 0` 跳过重复 key。
- 值提取：`AfterEqual` 跳过 `=` 后的空白；`=` 后为空返回 `ERR_TAG_NOT_FOUND`；去掉值尾部的空格、TAB、CR；`KEY = value   ` 得到 `value`。
- 空白与注释：首字符 `;` 或 `#` 或空行跳过。
- 续行：行尾反斜杠（以 `strlen-1` 定位）拼接后续行，最多 20 次，超出返回 `ERR_OVER_EXTENDED` 并输出原提示文字；拼接长度、`elinenext` 定位与原来一致（使用 `newLinePos` 而非整行长度）。
- 行尾：CRLF 警告一次并去掉 CR；孤立的 CR 返回 `ERR_CONVERSION`。
- 数值：`sscanf("%i")` 的 `0x`/前导 0/符号/前导空白行为由 `strtol(..., base 0)` 复现；`sscanf("%lf")` 由 `strtod` 复现；枚举表大小写不敏感匹配。
- 错误打印与 `lineNo`：由 C++ 的 `ThrowException` 继续打印，`lineNo` 取自 Rust 返回值（异常中的 file/section/tag/num 由 C++ 成员保持）。

安全差异：

- `bracketSection` 对超长 section 名截断到 `LINELEN-2`（原 `sprintf` 可能溢出）。
- `eline` 拼接限制在缓冲区内并保留结尾 NUL（原实现理论上有越界风险）。
- 空 `tag`/`section` 指针与空缓冲由 Rust 检查并返回错误，不崩溃。
- 值缓冲区不足时返回 `ERR_CONVERSION`（原实现写静态缓冲区 `line[]`，不会出现该情况）。

## 正式构建接入

- `src/rust/inifile/Cargo.toml` 加入 `src/Cargo.toml` 工作区和 `src/Cargo.lock`。
- `src/rust/inifile/module.mk` 生成唯一的 `objects/inifile_rust.o`，并通过 `../lib/liblinuxcncini.so.0: objects/inifile_rust.o` 加入正式链接。
- `src/Makefile` 在 uspace 分支 `include rust/inifile/module.mk`。
- 删除 `inifile.cc` 中旧的 section/tag 扫描循环、续行、去空白、`check_line_endings` 以及 `sscanf`/枚举查找循环；仅保留 C++ 类与系统接口。
- `liblinuxcncini.so.0` 原有导出符号保留，新增 `rust_inifile_*` 导出符号；无未解析 Rust 符号。

## 测试

Rust 单元测试 `src/rust/inifile/tests/model.rs`（14 项）：基本 section/tag、`=` 两侧空白与 tag 结束符、缺失 section/tag、重复 key 序号、无 section 跨 section 查找、注释与空行、反斜杠续行、超过 20 次续行、CRLF 警告、歧义 CR、空值、`%i`/`%lf` 前缀解析、枚举表查找、下一个 section 头终止搜索。

差分测试 `src/rust/inifile/tests/compare.cc`：编译一次并分别以 `LD_LIBRARY_PATH` 载入基线（`p1-04-build/lib/liblinuxcncini.so.0`，源码与 `dbfa63e` 一致）和新库（`p2-build/lib/liblinuxcncini.so.0`）运行；脚本生成含多 section、重复 key、续行、注释、空值、非法数字、无 section key 的 INI 文件，通过 `IniFile` 公开接口执行 24 组 `Find`（含 num=0/-1）、`Find(int/double/string)`、`Find(min,max,...)`、`FindString`、保护成员枚举映射，以及异常路径（缺失 tag/section、转换失败）。两次输出逐字节一致（45 行）。

另用 `inivar` 工具对同一测试文件比较 `-var A -sec MAIN`、`-var K -sec MAIN -num 2`、`-var LONG -sec MAIN` 等 6 组调用，基线/新库输出一致。

命令：

```sh
cargo test --locked --offline --manifest-path src/Cargo.toml
make -C src -j2 ../lib/liblinuxcncini.so.0
make -C src check-inifile INIFILE_REFERENCE=/path/to/baseline/lib
```

## 尚未完成与已知风险

- `Find(T*, ...)` 模板的 `boost::lexical_cast` 数值转换、`TildeExpansion`、`inivar` 参数解析仍为 C++。
- 长 section 名与超长续行的行为改为有界处理，不再与原始未定义行为一致。
- `liblinuxcncini.so.0` 新增导出 `rust_inifile_*` 符号。
