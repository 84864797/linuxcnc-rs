# P2-04 Task 调度与执行状态机

基线为 `dbfa63e`。本阶段将 task 子系统的调度与执行状态机迁移到 Rust，按 A–E 分段提交，另补充 F 解释器/plan 适配层。当前完成 **A、B、C、D、E、F**。

## 分段计划

| 段 | 范围 |
| --- | --- |
| A（已完成） | `emcTaskCheckPreconditions` / `emcTaskCheckPostconditions`、`argvize`、`emcSystemCmd`、`emcTaskExecute` 执行状态机 |
| B（已完成） | `emctask.cc` 任务模式/状态机：`determineMode`/`determineState`、`emcTaskSetMode`、`emcTaskSetState`、`emcTaskAbort`、`emcTaskStateRestore`、`emcTaskUpdate` |
| C（已完成） | `checkInterpList`、`readahead_reading`、`readahead_waiting`、`mdi_execute_abort`、`mdi_execute_hook`、`allow_while_idle_type` |
| D（已完成） | `emcTaskPlan` 调度状态机（状态/模式/解释器状态/命令类型嵌套 switch、MDI 队列、STEP/RUN/EXECUTE、错误提示） |
| E（已完成） | `emcTaskIssueCommand` 命令派发（NML 字段归一化 + Rust 分派 + emc* ABI 桥） |
| F（已完成） | `emctask.cc` 的 plan/解释器适配函数（wait、optional stop/block delete、synch、exit、open/read/execute/close/reset/line/level/command、abort cleanup） |
| G（保留 C++） | 平台/NML/Python 接口层：`taskintf.cc`、`taskclass.cc`、`taskmodule.cc`、`emccanon.cc`、主循环/启动退出/INI 加载、解释器加载与用户 M 代码 |

## A：执行状态机与调度判定

### 迁移范围

| 原 C++ 位置 | Rust 实现 |
| --- | --- |
| `emcTaskCheckPreconditions`（NML 命令类型 → waiting 状态） | `rust_task_check_preconditions` |
| `emcTaskCheckPostconditions` | `rust_task_check_postconditions` |
| `emcTaskExecute` 的 `EXEC_ERROR` / `EXEC_DONE` / `EXEC_WAIT_MOTION_QUEUE` / `EXEC_WAIT_MOTION` / `EXEC_WAIT_IO` / `EXEC_WAIT_MOTION_AND_IO` / `EXEC_WAIT_SPINDLE_ORIENTED` / `EXEC_WAIT_DELAY` / `EXEC_WAIT_SYSTEM_CMD` / default | `rust_task_execute` |
| `argvize`、`emcSystemCmd`（fork/execvp、系统命令 PID） | `rust_task_argvize`、`rust_task_system_cmd` |

移出的 C++ 函数体：`emcTaskCheckPreconditions`、`emcTaskCheckPostconditions`、`emcTaskExecute`、`argvize`、`emcSystemCmd`，以及仅在 `emcTaskExecute` 中使用的 `STEPPING_CHECK` 宏。保留 `emcTaskExecute` 的 C++ 外壳（每个任务周期填写 `task_rust_exec_env` 并调用 Rust）和 `emcSystemCmd` 外壳（保持原函数名、参数和返回语义，内部调用 Rust）。

### 边界与所有权

`emcTaskExecute` 与 task 其他部分（`emcTaskPlan`、`emcTaskIssueCommand`、`emctask.cc`）共享状态，因此本段没有移动这些全局变量，而是由 C++ 持有并通过 `task_rust_exec_env` 指针传给 Rust：

- `emcTaskCommand`、`emcTaskEager`、`stepping`、`steppingWait`、`steppedLine`、`emcSystemCmdPid`、`taskExecDelayTimeout`、`emcAuxInputWaitIndex`、`emcAuxInputWaitType`；
- `emcStatus->task.execState/currentLine/callLevel/delayLeft/input_timeout/interpState`、`emcStatus->motion.traj.queueFull`、`emcStatus->motion.status`、`emcStatus->io.status`。

NML、解释器列表和 canon/IO 操作通过 `task_rust_exec_env` 中的 C 回调完成：`emcTaskIssueCommand`、`emcTaskAbort`、`emcIoAbort`、`emcSpindleAbort`、`mdi_execute_abort`、`emcTaskPlanClose/Reset/Level`、`emcTaskQueueCommand(&taskPlanSynchCmd)`、`emcAbortCleanup`、`emcTrajSetMotionId`、`emcOperatorError`、解释器列表 `get/get_line_number/clear`、spindle 定向状态/故障报告、`synch_di`、`etime`、命令 `type`/`now` 字段读取。Rust 只在这一个任务线程中运行，不保存回调之外的指针状态，不分配内存、不定义可变全局状态。

### 保持的语义

- 状态机与 `STEPPING_CHECK` 的单步门控、`EXEC_ERROR` 的 abort 序列（task abort → IO abort → 各 spindle abort → MDI abort → plan close/reset → 清空 command/interp list → abort cleanup → 复位行号/解释器状态/单步 → 重新排队 synch 命令）、`EXEC_DONE` 从 `interp_list` 取命令、调用 `emcTaskIssueCommand` 后进入 postconditions、`queueFull` 的两个检查点、等待 motion/IO 的 RCS_DONE/RCS_ERROR 处理、延时与辅助输入 `WAIT_MODE_*` 状态转换、spindle 定向超时/故障、系统命令 `waitpid`/`WIFEXITED`/`WIFSIGNALED`/`WIFSTOPPED` 分支。
- `preconditions`/`postconditions` 的完整消息类型映射（同原 switch），包括 `EMC_MOTION_SET_AOUT/DOUT` 的 `now` 特例；未知前置条件返回 `EMC_TASK_EXEC_ERROR`。
- `argvize` 的引号与空白规则；`emcSystemCmd` 的 fork/execvp、子进程失败 `exit(-1)`、PID 变量更新规则。
- 系统命令 PID 仍由 C++ 的 `emcSystemCmdPid` 变量承载；`rust_task_system_cmd` 通过指针写入。

### 安全/行为差异

- RTAPI/rcs 调试打印在 Rust 中省略或简化（`emcTaskExecute` 的 abandon/error 提示、`emcTaskIssueCommand` 前后的 debug 输出、postconditions 未知命令提示）。唯一的非调试输出（spindle 定向完成时的 `rcs_print("wait for orient complete: nothing to do")`）通过 `log_line` 回调保留。
- `emcAuxInputWaitIndex` 的 `synch_di` 访问在 C++ 回调中做了 `0..EMCMOT_MAX_DIO` 边界保护（原实现直接用下标）。
- `STEPPING_CHECK`/状态机对 `emcStatus` 的读取/写入与原顺序一致，但 `argvize`/`fork` 的失败诊断文本不再输出。
- `emcTaskCheckPreconditions`/`Postconditions` 的 C++ 函数体已删除，C++ 中只保留与 Rust 同名的注释；不存在两套实现。

### 构建接入

- `src/rust/task/Cargo.toml` 加入 `src/Cargo.toml` 工作区和 `src/Cargo.lock`。
- `src/rust/task/module.mk` 生成唯一的 `objects/task_rust.o`，作为 `../bin/milltask` 的链接依赖。
- `src/Makefile` 的 uspace 分支 include `rust/task/module.mk`。
- `make -C src -j2 ../bin/milltask` 成功；链接行包含 `objects/task_rust.o`，无未解析符号、无编译警告。
- 新增 `src/emc/task/task_rust.h` 描述 C/Rust 接口。

### 测试

Rust 单元测试 `src/rust/task/tests/model.rs`（15 项）：

1. `preconditions` 全类型映射（含 AOUT/DOUT now、未知类型 -> ERROR）；
2. `postconditions` 全类型映射；
3. `EXEC_DONE` 取命令、行号/调用层级/`emcTrajSetMotionId`、状态与 eager；
4. `emcTaskIssueCommand` 失败 -> `EXEC_ERROR` 且返回 -1；
5. `queueFull` 入口阻塞与 `WAIT_MOTION_QUEUE` 恢复；
6. `WAIT_MOTION/IO/MOTION_AND_IO` 的 DONE/ERROR；
7. `interpState=PAUSED` 与 `queueFull` 阻止取命令；
8. `EXEC_ERROR` 全 abort/清理序列与状态复位；
9. 单步门控（首次检查设置 `steppedLine`、行号不变时跳过、行号变化后继续）；
10. 延时超时与 `WAIT_MODE_HIGH/RISE/LOW/FALL/IMMEDIATE` 转换、未知模式报错；
11. spindle 定向 none/complete/in-progress 超时/faulted 与故障报告回调；
12. 系统命令 PID 为 0 时直接 DONE；
13. 非法 execState 返回 -1；
14. `argvize` 引号/空白/空串/未闭合引号；
15. `argvize` 目标缓冲截断。

差分测试 `src/rust/task/tests/diag_task.cc` + `run_compare.sh`（`make check-task TASK_REFERENCE_SRC=<baseline-src>`）：

- 通过 `#include` 基线 `emctaskmain.cc`（`-ffunction-sections -Wl,--gc-sections` 去除 main 与未用函数），直接调用基线 `emcTaskCheckPreconditions`、`emcTaskCheckPostconditions`、`argvize`、`emcSystemCmd`；新实现调用 `rust_task_*`。
- 场景：53 个消息类型 × now=0/1 的 preconditions、53 个 postconditions、7 个 argvize 字符串 + 截断、2 次系统命令（`/bin/true`、`true`）。
- 结果：基线与新实现输出逐字节一致（173 行）。
- `emcTaskExecute` 的完整执行状态机未做基线差分：基线 `emcTaskExecute` 依赖完整的 `emcTaskIssueCommand` 及 NML/interp 全局状态，无法在无 NML/HAL 的离线 harness 中安全驱动。它由上述 Rust 单元测试（含 mock 回调）覆盖；端到端将在后续分段或运行时回归测试中验证。

## B：任务模式与状态机

### 迁移范围

| 原 C++ 位置（`emctask.cc`） | Rust 实现 |
| --- | --- |
| `determineMode` / `determineState` | `rust_task_determine_mode` / `rust_task_determine_state`（内部 `determine_mode`/`determine_state`） |
| `emcTaskSetMode`（点动中忽略、MANUAL→TELEOP/FREE、MDI/AUTO→COORD+abort+synch、`mdiOrAuto`） | `rust_task_set_mode` |
| `emcTaskSetState`（OFF/ON/ESTOP_RESET/ESTOP 的完整动作序列） | `rust_task_set_state` |
| `emcTaskAbort`（motion abort、清空任务/解释器状态、重新排队 SYNCH、plan close/reset） | `rust_task_abort`（内部 `task_abort_ctl`） |
| `emcTaskStateRestore`（仅在 AUTO 模式调用 `restore_from_tag`） | `rust_task_state_restore` |
| `emcTaskUpdate`（模式/状态写入、离开 ON 时的 abort、motionLine、解释器 file/active modes/optional stop/block delete、heartbeat） | `rust_task_update_state` |

仍保留 C++：`emcTaskHalt`、`emcTaskPlanInit`（解释器 shlib/INI 加载与初始化）、`emcTaskPlan*` 解释器接口包装、`emcAbortCleanup`、`user_defined_add_m_code`/`emcTaskInit` 的用户自定义 M 目录扫描、`waitFlag` 与 `mdiOrAuto` 变量本身（后者以指针传入 Rust）。

### 接口与所有权

`task_rust_ctl_env`（`task_rust.h`）与 Rust `TaskCtlEnv` 布局一致：

- 状态指针：`mdi_or_auto`、`stat->mode/state`、`interpState/execState/task_paused/motionLine/readLine/command/callLevel/file/activeGCodes/activeMCodes/activeSettings/optional_stop_state/block_delete_state/heartbeat`、`motion.traj.mode/enabled/spindles/joints/id/tag`、`io.aux.estop`、`emcTaskCommand`、`stepping`、`steppingWait`。
- 回调：`jogging_is_active`、`all_homed`、`emcOperatorError`、`emcTrajSetMode/Synch/Enable/Disable/Abort`、`emcSpindleAbort`、`emcJointDisable/Enable/Unhome`、`emcMotionAbort`、`emcIoAbort`、`emcLubeOn/Off`、`emcAuxEstopOn/Off`、`emcAbortCleanup`、`emcTaskPlanClose/Reset/Synch`、`emcTaskPlanLevel` 之外的解释器列表 clear、`emcTaskQueueCommand`（内部构造局部 `EMC_TASK_PLAN_SYNCH`）、`pinterp->restore_from_tag/active_modes/active_g_codes/active_m_codes/active_settings`、`interp.file`、`GET_OPTIONAL_PROGRAM_STOP`/`GET_BLOCK_DELETE`。

`emcTaskUpdate(EMC_TASK_STAT *stat)` 包装把 `stat` 传给 `task_ctl_env_fill`，因此与基线一样写入 `stat->mode/state/motionLine/file/active*/optional_stop_state/block_delete_state/heartbeat`；`emcTaskSetMode/SetState/Abort/StateRestore` 使用 `&emcStatus->task`。`emcTaskAbort` 的队列消息构造与原实现相同（局部 `EMC_TASK_PLAN_SYNCH` + `emcTaskQueueCommand`），由回调完成。Rust 不拥有上述对象和状态。

### 保持的语义

- `determineMode`：`traj.mode` 为 FREE/TELEOP 返回 MANUAL，否则返回 `mdiOrAuto`。`determineState`：`io.aux.estop` 非零为 ESTOP，否则 `traj.enabled` 为假为 ESTOP_RESET，否则 ON。
- `emcTaskSetMode`：点动中打印 "Ignoring task mode change while jogging" 并返回 0；MANUAL 分支按 `all_homed()` 选择 TELEOP/FREE 并设 `mdiOrAuto=AUTO`；MDI/AUTO 分支先 `emcTrajSetMode(COORD)`，再执行完整 `emcTaskAbort` 序列与 `emcTaskPlanSynch()`，然后设置 `mdiOrAuto`；非法模式返回 -1。
- `emcTaskSetState` 的动作顺序逐项保持：OFF（motion abort→spindle abort→joint disable→traj disable→IO abort 4→lube off→task abort→joint unhome -2→abort cleanup 4→plan synch）、ON（traj enable→joint enable→lube on）、ESTOP_RESET（aux estop off→lube off→task abort→IO abort 5→spindle abort→abort cleanup 5→plan synch）、ESTOP（motion abort→spindle abort→aux estop on→joint disable→traj disable→lube off→task abort→IO abort 6→spindle abort→joint unhome -2→abort cleanup 6→plan synch）。
- `emcTaskAbort`：调用 `emcMotionAbort()`、清空 `emcTaskCommand`/`interp_list`、`interpState=IDLE`、`execState=DONE`、`task_paused=0`、`motionLine=0`、`readLine=0`、`command[0]=0`、`callLevel=0`、`stepping=0`、`steppingWait=0`，排队 SYNCH，然后 `emcTaskPlanClose`、`emcTaskPlanReset`。
- `emcTaskUpdate`：先写入模式/新状态；若旧状态为 ON 且发生变化，执行 abort→spindle abort→IO abort 7→abort cleanup 7；`motion.traj.id > 0` 时更新 `motionLine`；导出解释器文件名、可选 stop/block delete；`interpState != IDLE` 时调用 `active_modes`，MDI 或失败时回退到 `active_g_codes/active_m_codes/active_settings`；`heartbeat` 递增。返回 0。
- 点动中/非 auto 状态下的 mode/state 转换、`emcTaskStateRestore` 只在 AUTO 调用 `restore_from_tag` 均与基线一致。

### 行为差异与限制

- 调试打印（`emc_debug & EMC_DEBUG_INTERP` 的 plan 调用日志、`emcTaskAbort` 的 was_open 日志）仍在 C++ 或未输出；Rust 状态机不打印调试信息。
- `emcTaskUpdate` 的解释器字段导出改为回调完成，顺序与基线一致；`active_modes` 的 `StateTag` 以指针传递。
- `determineMode`/`determineState` 的 C++ 函数体已删除，仅 Rust 实现存在。
- 差分测试只覆盖纯函数 `determineMode`/`determineState`；`emcTaskSetMode/SetState/Abort/StateRestore/Update` 需要解释器、NML 和 taskintf 活动状态，未做基线差分，由 Rust 单元测试（mock 回调）覆盖。

### 测试

- Rust 单元测试（`src/rust/task/tests/model.rs`，新增 9 项，本 crate 合计 24 项）：mode/state 纯函数；abort 清空与回调；state restore 仅在 AUTO；setMode 点动忽略、MANUAL 的 TELEOP/FREE 选择、MDI/AUTO 的 abort+synch、非法模式；setState 的 OFF/ON/ESTOP_RESET/ESTOP 完整动作顺序和非法状态；Update 的模式/状态、motionLine、文件、active modes 成功/失败回退、MDI 回退、FREE→MANUAL、optional stop/block delete/heartbeat、离开 ON 的 abort。
- 差分：`diag_task_ctl.cc` 比较基线 `determineMode`/`determineState` 与 Rust，35 组输出（MODE 15 + STATE 4 = 19 行）逐字节一致；`run_compare.sh` 同时保留 A 的 173 行差分。
- 构建：`make ../bin/milltask` 成功，无警告，`objects/task_rust.o` 已链接。

## C：readahead、MDI 辅助流程与 checkInterpList

### 迁移范围

| 原 C++ 位置（`emctaskmain.cc`） | Rust 实现 |
| --- | --- |
| `checkInterpList`（解释器列表弹出 + operator error 消息转发） | `rust_task_check_interp_list` / `check_interp_list` |
| `readahead_reading`（读行/执行/错误/WAITING、programStartLine 跳过、CANON 位置更新、循环上限） | `rust_task_readahead_reading` |
| `readahead_waiting`（子系统完成后关闭文件或回到 IDLE、排队 SYNCH） | `rust_task_readahead_waiting` |
| `mdi_execute_abort`（复位解释器等待、清空 MDI 队列、queuedMDIcommands、IDLE） | `rust_task_mdi_execute_abort` |
| `mdi_execute_hook`（wait 递归等价、MDI 队列弹出、完成判定、下一轮 empty execute 消息） | `rust_task_mdi_execute_hook` |
| `allow_while_idle_type`（在 IDLE 模式允许的 jog/teleop 命令类型） | `rust_task_allow_while_idle_type` |

### 接口

`task_rust_plan_env`（`task_rust.h`）与 Rust `TaskPlanEnv` 布局一致：状态指针为 `task.interpState/execState/readLine/motionLine/command/queuedMDIcommands`、`motion.traj.queue`、`io.status`，以及 `programStartLine`、`mdi_execute_level/next/wait`、`emcTaskCommand`、`taskplanopen`、`emc_task_interp_max_len`。回调包括解释器 plan 接口（`emcTaskPlanIsWait/ClearWait/Read/Line/Command/Execute(0)/SetWait/Synch/Close/Reset/Level`）、`emcTaskQueueCommand`、解释器列表 `len/get/clear`、MDI 队列 `len/get+append/clear/empty execute`、operator-error 转发、abort cleanup、`emcTrajUpdateTag` 无关的 `CANON_UPDATE_END_POINT`、`emcCommandBuffer` 当前命令类型。列表和 MDI 队列、解释器 plan 函数和全局变量仍由 C++ 持有；Rust 不分配内存、不保存静态可变状态、无 panic 符号。

### 保持的语义

- `checkInterpList`：`while (len > 0) { cmd = get(); switch(cmd->type) { case EMC_OPERATOR_ERROR: emcOperatorError(id, "%s", error); ... } }`，返回 0。Rust 通过回调取命令、按类型转发到 C++ 的 operator error 处理。
- `readahead_reading`：`interp_list.len() <= interp_max_len` 入口；`plan_is_wait()` 时仅在 `len==0 && emcTaskCommand==0 && execState==DONE` 清除 wait；读失败（`> INTERP_MIN_ERROR` 或 ENDFILE/EXIT/EXECUTE_FINISH）置 `WAITING`；读取成功依次执行 `plan_line`、`plan_command`、`plan_execute(0)`、再次 `plan_line`，按返回值处理错误（清空列表 + abort cleanup 9 + "interpreter error"）、`-1`/EXIT、`EXECUTE_FINISH`（set wait + queue synch）、其他非零（清 motionLine/readLine + WAITING）；`programStartLine`/`plan_level`/`plan_line` 的跳过与清除逻辑、`CANON_UPDATE_END_POINT` 调用、`readLine+1 == programStartLine` 时 `plan_synch` 并复位 `programStartLine`；循环计数 `count++ < interp_max_len` 与 `interp_list.len() <= interp_max_len * 2/3` 条件保持（含先比较后自增和整数除法）。
- `readahead_waiting`：队列、命令、motion queue 全空且 IO 状态为 DONE 时，若 `taskplanopen` 则 `plan_close` + 排队 SYNCH，否则 `interpState=IDLE`，并清零 `readLine`。
- `mdi_execute_abort`：仅当 `mdi_execute_wait || mdi_execute_next` 时调用 `plan_reset`；复位 level/wait/next；记录并清空 MDI 队列（>0 时保留原 `rcs_print` 提示）；`queuedMDIcommands=0`；`interpState=IDLE`。
- `mdi_execute_hook`：wait+plan wait 时的清 wait 递归语义（改为等价 fall-through）、队列弹出并 append 到 `interp_list`、`queuedMDIcommands` 更新、MDI 完成判定（清 `command[0]`、IDLE）、`mdi_execute_next` 时的空 `EMC_TASK_PLAN_EXECUTE`（`command[0]=0xff`）入队与列表长度上限检查。
- `allow_while_idle_type`：仅 JOG_CONT/INCR/ABS/STOP 与 TRAJ_SET_TELEOP_ENABLE 返回真。

### 行为差异与限制

- Rust 边界省略了 `emc_debug` 条件的调试打印（`readahead` 的 plan 调用日志、was_open 日志由 C++ 侧或回调决定是否打印；`mdi_execute_hook` 的 MDI 完成提示通过回调在 C++ 中保留）。
- `checkInterpList` 的 C++ 函数体已删除；`readahead_reading`、`readahead_waiting`、`mdi_execute_abort`、`mdi_execute_hook`、`allow_while_idle_type` 只保留薄外壳。`mdi_input_queue`/`mdi_execute_queue` 仍是 C++ 全局对象。
- `emcTaskPlan*` 解释器函数、`emcTaskQueueCommand` 和 `interp_list` 仍为 C++ 实现；Rust 通过 env 回调调用它们。
- 基线差分：`diag_task_plan.cc` 从基线 `emctaskmain.cc` 中逐字提取 `readahead_reading`、`readahead_waiting`、`mdi_execute_abort`、`mdi_execute_hook`、`checkInterpList` 与 `emcTaskPlan`，使用同一组 plan/MDI 桩、真实 `interp_list`/MDI 队列和 `emcStatus` 状态，执行 16 个 plan 调度场景与 8 个 readahead/MDI/checkInterpList 场景，输出 25 行，基线和新实现逐字节一致。

### 测试

Rust 单元测试（`src/rust/task/tests/model.rs`，新增 10 项，本 crate 合计 34 项）：

- `checkInterpList` 的 operator error 转发与列表清空；
- readahead wait 的清除条件（list/cmd/execState）；
- 读失败、执行错误（清空 + abort cleanup 9 + 文本）、`EXECUTE_FINISH`、EOF 风格返回；
- `programStartLine` 跳过、`CANON_UPDATE_END_POINT`、`plan_synch` 与 `programStartLine` 复位；
- 读取循环的 `count++ < interp_max_len` 上限；
- `readahead_waiting` 的 close+synch / IDLE / 未完成条件；
- `mdi_execute_abort` 的 reset 条件、队列清空与日志、`queuedMDIcommands`/IDLE；
- MDI 弹出、完成判定、`mdi_execute_next` 的空 execute 入队与长度上限；
- MDI wait 清除后的 fall-through；
- `allow_while_idle_type` 的类型集合。

构建：`make ../bin/milltask` 成功，无警告、无未解析符号。

## D：emcTaskPlan 调度状态机

### 迁移范围

`emcTaskPlan` 的完整嵌套分派迁移到 Rust `rust_task_plan`（`src/rust/task/src/lib.rs`）：

- 新命令识别：`emcCommand->serial_number != emcStatus->echo_serial_number` 时取命令类型，否则视为无命令（type=0）。
- operator error/text/display 命令始终立即 `emcTaskIssueCommand` 并返回。
- 状态分派：OFF/ESTOP/ESTOP_RESET（仅 MANUAL/AUTO/MDI 模式处理）；ON 下 MANUAL、AUTO（按解释器 IDLE/READING/PAUSED/WAITING）、MDI。
- 每个上下文的立即命令类型集合、特殊命令（`EMC_JOINT_OVERRIDE_LIMITS` 仅手动模式、`EMC_TOOL_LOAD_TOOL_TABLE`/`SET_OFFSET` 入队+set wait+SYNCH、`EMC_TOOL_SET_NUMBER` 入队+SYNCH、`EMC_TASK_PLAN_EXECUTE` 手动模式先 issue SYNCH、`EMC_TASK_PLAN_RUN` 手动模式检查 `GET_EXTERNAL_OFFSET_APPLIED()`、`EMC_TASK_PLAN_STEP` 在各 AUTO 子状态的 stepping/interpResumeState/task_paused/trajPause/trajStep 行为、MDI `EMC_TASK_PLAN_EXECUTE` 的队列判定/入队或立即执行）。
- AUTO IDLE/READING/PAUSED/WAITING 和 MDI 的默认分支分别给出与基线相同的 `emcOperatorError` 文本（通过 C++ 回调使用原有 `_()` 字符串和 `emc_symbol_lookup`），READING/WAITING 分别调用 `readahead_reading`/`readahead_waiting`，MDI 在 switch 后调用 `mdi_execute_hook`。

仍由 C++ 持有：`emcCommand`/`emcCommandBuffer`、`emcStatus` 字段、`taskPlanRunCmd`/`taskPlanSynchCmd`、`interpResumeState`、`stepping`/`steppingWait`、MDI/解释器列表、`emcTaskIssueCommand`/`emcTaskQueueCommand`、plan 与 canon 接口。`task_rust_plan_cmd_env`/Rust `TaskPlanCmdEnv` 以指针和回调方式访问这些对象；Rust 不保存静态可变状态、不分配、无 panic 符号。

### 语义保持

- 类型分组从基线源码中逐项提取（OFF 37、MANUAL 63、AUTO IDLE 51、READING 39、PAUSED 47、WAITING 40、MDI 50 个 `EMC_*_TYPE`），并保留各上下文的特殊分支顺序。
- 返回值语义：issue/queue 的返回值、`retval=-1` 的错误路径、READING 立即命令提前返回、STEP 的失败短路、MDI 队列的 `queuedMDIcommands` 更新、`interpState`/`interpResumeState`/`task_paused`/`stepping`/`steppingWait` 写入均与基线一致。
- `EMC_TASK_PLAN_RUN` 手动模式的 `GET_EXTERNAL_OFFSET_APPLIED()` 检查通过回调保留。

### 行为差异与限制

- Rust 边界省略了 `rcs_print_error("invalid mode(%d)", ...)` 调试输出；错误提示文本通过 C++ 回调保持原文。
- C++ `emcTaskPlan` 函数体已删除，只保留填充 env 并调用 Rust 的外壳；旧的嵌套 switch 不再存在。
- 基线差分：与 C 共用的 `diag_task_plan.cc` 中包含 16 个 `emcTaskPlan` 调度场景（OFF/AUTO/MANUAL/ON、AUTO IDLE/READING/WAITING/PAUSED、MDI、STEP/RUN/EXECUTE、serial/echo 等），基线与新实现状态/计数输出逐字节一致（详见 C 节）。

### 测试

Rust 单元测试（`tests/model.rs`，新增 11 项，本 crate 合计 45 项）：

- operator 命令始终 issue；serial 等于 echo 时不产生命令；
- OFF/ESTOP 下未知命令→错误 kind 0；OFF 立即命令；`JOINT_OVERRIDE_LIMITS` 仅在 MANUAL issue；
- OFF 的 `TOOL_LOAD_TOOL_TABLE`/`SET_NUMBER` 队列与 set_wait/SYNCH 行为；
- MANUAL 的 EXECUTE 先 issue SYNCH、RUN 的 offset_applied 检查、未知命令 kind 1、立即命令；
- AUTO IDLE STEP 成功/失败、未知命令 kind 2、allow_while_idle_type 允许、工具表入队；
- AUTO READING 立即命令直接返回、STEP、未知命令 kind 3、readahead_reading 调用；
- AUTO WAITING 立即命令、未知命令 kind 5、readahead_waiting 调用；
- AUTO PAUSED STEP 的 motion paused/queue 分支与回退 `interpResumeState`；
- MDI EXECUTE 立即或入队（含 plan wait）、未知命令 kind 6、allow_while_idle_type、mdi_execute_hook 调用；
- 非法 interpState/模式不执行命令且返回符合基线；
- 类型分组与特殊分支由生成脚本从基线源码提取（见文档说明）。

构建：`make ../bin/milltask` 成功，无警告、无未解析符号。

## E：emcTaskIssueCommand 命令派发

### 迁移范围

- **NML 字段归一化**：新增 `src/emc/task/task_rust_bridge.cc` 中的 `task_rust_fill_issue_cmd`，按消息类型把旧 `emcTaskIssueCommand` switch 中各 `EMC_*` 消息字段复制到 `struct task_rust_issue_cmd`（opcode、字符串指针、9 轴位姿、圆弧中心/法线、所有 int/double 参数）。位姿按 EmcPose 9 个 double 顺序复制；`EMC_TRAJ_SET_*`/`PROBE`/`RIGID_TAP` 等保持原有字段来源。
- **Rust 分派**：`rust_task_issue_command(env, cmd)` 在 `src/rust/task/src/lib.rs` 完成原 switch 的全部类型分派：
  - operator error/text/display/system command；joint/jog；traj；motion AOUT/DOUT/adaptive；SetDebug；spindle；coolant/lube；tool；task/plan；exec/io plugin；未知命令返回 0。
  - 状态副作用保留在 Rust：`TRAJ_SET_OFFSET/ROTATION/G5X/G92` 写 `task` 状态；`TRAJ_PAUSE/RESUME` 写 `task_paused`；`TRAJ_DELAY`/`AUX_INPUT_WAIT`/`SPINDLE_WAIT_ORIENT_COMPLETE` 写超时与 aux 输入状态；`SET_DEBUG` 同步 `emc_debug`/IO/Motion/status；`TASK_ABORT` 顺序执行 task abort → motion abort → state restore → IO abort → 所有 spindle abort → MDI abort → abort cleanup；`TASK_SET_MODE` 的 AUTO/非 IDLE 拒绝、进入 MANUAL 时的 abort/close/清状态/stepping 清零/queue synch；`TASK_PLAN_CLOSE/OPEN/EXECUTE/RUN/PAUSE/OPTIONAL_STOP/REVERSE/FORWARD/RESUME/END/INIT/SYNCH/SET_OPTIONAL_STOP/SET_BLOCK_DELETE` 的全部返回值/状态/队列/超时语义；`EXEC_PLUGIN_CALL`/`IO_PLUGIN_CALL`。
  - MDI `TASK_PLAN_EXECUTE` 的 `all_homed/no_force_homing` 检查、MDI 模式检查、`command[0]==0xff`→NULL、`rtapi_strxcpy` 到 `task.command`、`mdi_execute_level/next/wait`、`INTERP_EXECUTE_FINISH` (set wait + SYNCH)、`INTERP_ERROR` (清 interp_list/abort/IO abort 10/spindle abort/MDI abort/abort cleanup 10, retval -1)、`INTERP_EXIT/ENDFILE/FILE_NOT_OPEN` retval -1、其他 0。
- **ABI 桥**：`task_rust_bridge.cc` 还提供 97 个薄 `extern "C" task_rust_emc_*` 函数，直接调用原 `emcJoint*/emcJog*/emcTraj*/emcMotion*/emcSpindle*/emcCoolant*/emcLube*/emcTool*/emcOperator*/emcTask*/emcTaskPlan*/emcPluginCall/all_homed/etime/interp_list.clear` 等实现函数；位姿参数在此处按 C++ 类型构造后调用。i18n 错误文案仍在该文件用 `_()` 取出。
- **C++ 侧**：`emctaskmain.cc` 的 `emcTaskIssueCommand` 旧 switch 与大量仅供其使用的消息指针全局变量已删除，只保留空命令检查、`task_rust_fill_issue_cmd` 填充、`task_rust_issue_env` 填充（状态/全局指针 + `mdi_execute_abort`/queue synch 回调）并调用 Rust。`task_rust_bridge.cc` 加入 `MILLTASKSRCS`。

### 行为差异与限制

- 原 `emcTaskIssueCommand` 中 `emc_debug & EMC_DEBUG_TASK_ISSUE` 条件的命令进入/返回/错误调试打印在 Rust 边界省略；`EMC_TASK_SET_MODE` 进入 MANUAL 时的 `emcTaskPlanClose()` 调试打印也省略。
- `emcTaskIssueCommand` 的字段来源由 `task_rust_fill_issue_cmd` 统一完成；NML 消息类与 emc* 实现函数仍为 C++。
- 基线差分：`diag_task_issue.cc` 从基线源码逐字提取 `emcTaskIssueCommand`，用同一批生成的 emc* 日志桩对比新 Rust 分派 + 生产 `task_rust_fill_issue_cmd` 的调用参数与状态副作用；覆盖约 110 个命令场景（含全部 emc* 调用参数、task abort/mode/plan/MDI 错误路径、状态字段），基线与新实现输出 110 行逐字节一致。

### 测试

- Rust 单元测试（`src/rust/task/tests/model.rs`，新增 7 项，task crate 合计 52 项；桥函数在 `issue_mocks.inc` 中以记录型 mock 提供）：
  - operator error 的参数/文本转发、简单 joint disable、未知命令；
  - homing 14 参数映射、linear move 的 update_tag + 9 轴位姿/速度/加速度/indexer 映射、tool set offset 映射；
  - rotation/offset 状态更新、SetDebug 三处 debug 同步、AUX_INPUT_WAIT 立即/超时分支及 aux 变量/超时；
  - TASK_ABORT 的调用顺序、spindle 数量循环、MDI abort/abort cleanup 参数；
  - TASK_SET_MODE 的 AUTO 非 IDLE 拒绝与进入 MANUAL 的 abort/close/clear/stepping/queue synch 状态复位；
  - PLAN_EXECUTE 未 homed 错误、EXECUTE_FINISH、INTERP_ERROR、PLAN_RUN 的 open/programStartLine/状态、PLAN_PAUSE/RESUME；
  - PLAN_CLOSE/OPEN 返回值与错误、字符串复制、plugin call 分派。
- 构建：`make ../bin/milltask` 成功，无警告、无未解析符号；`cargo test --locked --offline`（全 workspace）通过（task 52 项）。

## F：解释器/plan 适配函数（emctask.cc）

### 迁移范围

- `emctask.cc` 中以下函数迁移到 Rust（`rust/task/src/lib.rs`），C++ 只保留填充 `task_rust_interp_env` 并调用的外壳：
  - `emcTaskPlanSetWait`、`emcTaskPlanIsWait`、`emcTaskPlanClearWait`（共享 `waitFlag` 经 env 指针访问）
  - `emcTaskPlanSetOptionalStop`、`emcTaskPlanSetBlockDelete`
  - `emcTaskPlanSynch`（`INTERP_ERROR` 时调用 `emcTaskAbort()`）
  - `emcTaskPlanExit`（仅 `pinterp != 0` 时退出解释器）
  - `emcTaskPlanOpen`（清零 motion/current/read line、错误时 print_interp_error、成功后 `taskplanopen=1`）
  - `emcTaskPlanRead`（`INTERP_FILE_NOT_OPEN` 且 `task.file` 非空时重新 open、两次错误打印）
  - `emcTaskPlanExecute(command)`（命令非空且 `inpos` 且首字符非 0 时先 `interp.synch`；错误打印；命令非空时 `FINISH()`）
  - `emcTaskPlanExecute(command, line_number)`（line 版本；错误打印；命令非空时 `FINISH()`）
  - `emcTaskPlanClose`（错误打印后 `taskplanopen=0`）
  - `emcTaskPlanReset`、`emcTaskPlanLine`、`emcTaskPlanLevel`、`emcTaskPlanCommand`
  - `emcAbortCleanup`（`interp.on_abort` + 错误打印）
- 新增 `src/emc/task/task_rust_interp_bridge.cc`：`task_rust_interp_open/read/execute/execute_line/synch/close/reset/line/call_level/command/on_abort/exit` 与 `task_rust_canon_finish/set_optional_stop/set_block_delete` 薄 ABI 桥，调用 `pinterp` 的 `InterpBase` 方法和 canon 函数。
- `Submakefile` 将 `task_rust_interp_bridge.cc` 加入 `MILLTASKSRCS`。

### 保留在 C++ 的 emctask.cc 部分

- `emcTaskPlanInit`：解释器共享库 `IniFile`/`interp_from_shlib`/`new Interp` 加载、`ini_load`、`init`、`set_loop_on_main_m99`、启动代码执行。
- `emcTaskInit`：`[DISPLAY]PROGRAM_PREFIX`/`[RS274NGC]USER_M_PATH` 读取、`TildeExpansion`、可执行 M1xx 用户定义函数发现（`stat`/目录遍历/`USER_DEFINED_FUNCTION_ADD`）。
- `print_interp_error`（错误文本/堆栈日志与 `emcOperatorError` 转发）、`user_defined_add_m_code`、`emcTaskHalt`，以及 B 阶段保留的 `emcTaskStateRestore/Abort/SetMode/SetState/Update` 薄封装。

### 行为差异与限制

- F 迁移函数中原 `emc_debug & EMC_DEBUG_INTERP` 的调试打印（SetWait/ClearWait/Open/Read/Execute/Close/Line/Level/Command/Synch 的 rcs_print）在 Rust 边界省略；返回值、状态写入、错误打印调用与 `FINISH`/`synch`/`on_abort` 调用顺序保持一致。
- 解释器对象加载与用户 M 代码配置仍为 C++；`task_rust_interp_bridge.cc` 只做 ABI 调用，不包含控制流。

### 测试

- Rust 单元测试（`tests/model.rs`，新增 6 项；task crate 合计 58 项；桥函数经 `issue_mocks.inc` 记录型 mock 提供）：
  - wait 标志 set/is/clear、optional stop/block delete 的 canon 桥调用；
  - plan open 的行号清零/`taskplanopen`/错误打印、close 复位、reset 错误打印；
  - read 的 `FILE_NOT_OPEN` 重新 open（含 `task.file` 传入）、空 file 不重开、错误打印；
  - execute 的 inpos/synch、空命令、`FINISH`、错误打印，以及带 line 的重载；
  - synch 的 `INTERP_ERROR` → `emcTaskAbort`，`emcAbortCleanup` 的 `on_abort` 与错误打印；
  - line/call_level/command（命令缓冲复制）与 exit。
- 构建：`make ../bin/milltask` 成功，无警告、无未解析符号；全量 `cargo test --locked --offline` 通过（task 58 项）。
- 基线差分：F 属于解释器对象适配层，依赖 `InterpBase` 虚方法；当前以单元测试 + A–E 既有差分 + 完整构建覆盖，未单独建立基线差分 harness（与 `emcTaskPlanInit` 等解释器加载部分一起作为保留的 C++ 适配层）。

## 最终状态与验证

### 迁移完成范围

- **A–E（P2-04 核心状态机）**：执行状态机/pre-post/argvize/系统命令、任务模式/状态机、readahead/MDI 辅助状态机、`emcTaskPlan` 调度状态机、`emcTaskIssueCommand` 命令派发全部由 Rust `src/rust/task` 实现；旧 C++ 状态机/switch 函数体已删除，只保留状态指针填充与回调外壳。
- **F（适配层补充）**：`emctask.cc` 的 plan/解释器适配函数（wait、optional stop/block delete、synch、exit、open/read/execute/close/reset/line/level/command、abort cleanup）由 Rust 实现；C++ 只保留 `pinterp`/canon ABI 薄桥。
- **保留 C++ 的接口层（非调度/执行状态机）**：`emctask.cc` 的解释器加载 `emcTaskPlanInit`、用户定义 M 代码 `emcTaskInit`、`print_interp_error`；`emctaskmain.cc` 的 NML 通道与主循环/启动退出/INI；`taskclass.cc` 的 IO NML 通道/Python 覆盖；`taskintf.cc` 的 motion/IO/spindle 命令翻译；`taskmodule.cc` 的 Python 绑定；`emccanon.cc` 的 RS274NGC 规范接口。它们作为既有的 NML/RCS/Python/解释器平台接口保留，不包含本次迁移的状态机控制流；文档在此如实列出。

### Rust 单元测试

`cargo test --locked --offline --manifest-path src/Cargo.toml`：全部 workspace 测试通过，合计 **190 项**；其中 task crate **58 项**（执行状态机 15、模式/状态 9、readahead/MDI/checkInterpList 10、emcTaskPlan 11、emcTaskIssueCommand 7、解释器/plan 适配 6）。桥函数在 `src/rust/task/tests/issue_mocks.inc` 中以记录型 mock 提供。

### 基线差分测试（`make check-task TASK_REFERENCE_SRC=<baseline dbfa63e source>`）

- A：执行 pre/post/argvize/system cmd —— **173 行逐字节一致**
- B：determineMode/determineState —— **19 行一致**
- C/D：`emcTaskPlan`、readahead、MDI、checkInterpList、allow_while_idle_type —— **25 行一致**
- E：`emcTaskIssueCommand` 字段归一化 + 全命令分派/状态副作用 —— **110 行一致**
- F：解释器/plan 适配层依赖 `InterpBase` 虚方法，未单独建立基线与真实解释器的差分 harness；由 6 项 Rust 单元测试覆盖，且 A–E 差分与完整构建回归仍通过。这是明确的验证覆盖差异。

### 正式构建与打包验证（`src/target/build-local/run`，使用 `p1-04-deps`，未安装系统包）

在最终回归阶段发现并修复了 P2-03 的一处真实回归（IO HAL 引脚指针缓存过期，详见 `docs/rust-migration/P2-03-io.md`），随后对包含该修复的提交 `d571ba5` 执行最终全量 Debian 构建：

- 返回码 **0**；`7278 private package files checked`
- 生成 `dist/linuxcnc-rs_2.9.10+rs3_amd64.deb`
- SHA-256：`88d1ef545e17988bfc99703974a157a3d77797cab80dc0c008ac738ffcbab7f5`
- 日志：`src/target/p2-build-local-final2.log`
- 其后提交 `d71c63e` 只修改差分测试 harness 的一个 `.cc` 文件，最终提交只更新文档，不改变构建产物。

### 现有回归测试（隔离 bwrap；使用正式构建 deb 的 `/opt/linuxcnc-rs` 布局；无 sudo/无系统安装）

完整 `tests/` 套件需要已安装运行时及 GUI/X；本工作区在修复后的最终 deb 上运行了不需要 root 的 headless 回归子集，**25 项全部通过**：

- `tests/toolchanger/m61`（换刀/工具号，修复前曾因 E-stop 无法解除而失败）
- `tests/io-startup` 4 项（nonrandom/random × no-tool-in-P0/tool-in-P0）
- `tests/startup-state`
- `tests/mdi-while-queuebuster-waitflag`
- HAL 子集 18 项：abs.0、alias.0、and-or-not-mux.0、basic、biquad、counter-encoder.0、flipflop.0、hal-backslash、hal-stream、halrun-getopt-reset、loadrt.1、modparam.0、multiclick、mux、near.0、source.0、stepgen.0、stepgen.1
- 已有专项差分全部通过：`check-io`（v1/v2 各 55/99 行一致）；`check-task`（A 173、B 19、C/D 25、E 110 行一致）。

### 初次迁移时的行为差异

- Rust 边界省略了部分 `emc_debug` 条件调试打印（`EMC_DEBUG_TASK_ISSUE`/`EMC_DEBUG_INTERP` 下的进入/返回/中间消息），以及少量不可达/错误路径的 `rcs_print_error`；正常返回值、状态写入、NML 输出、中止/清理流程和错误提示数据保持基线一致（由 A–E 差分与单元测试验证）。
- `emcTaskIssueCommand` 的 `emcAcquire` 调试字符串、`emcTaskPlan` 的 invalid mode 打印等纯日志路径存在删减。


## 审查更新

Rust 在进入调度函数时复制回调表，底层状态仍通过指针实时读取，避免嵌套调用重填 C++ 环境时破坏引用。前瞻队列阈值计算采用 64 位中间值。fork 后命令启动失败的子进程使用 `_exit`，避免执行父进程的退出清理。恢复命令分发和主要解释器调用的调试输出。以上打包哈希和测试记录属于初次迁移，不能用于校验后续构建。
