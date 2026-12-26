# P8 GMOCCAPY 配置、偏好和布局

正式构建安装 `libgmoccapy.so` 和 `gmoccapy_rust.py`。在原有 Python GTK 界面中，以下逻辑默认使用 Rust。

| 功能 | Rust 范围 | Python 边界 |
|---|---|---|
| INI | 复用 Rust INI 扫描器，实现 37 项配置查询 | 恢复整数关节键、元组、消息列表和异常语义 |
| 偏好设置 | 解析布尔值、整数、浮点数与字符串 | RawConfigParser 统一管理节、默认值和文件写回，保留自定义节和大整数 |
| 布局 | 关节查询、点动模式、轴索引、DRO 顺序、按钮排列、颜色和图标主题 | GTK 控件创建、应用排列和信号回调 |

设置 `LINUXCNC_GMOCCAPY=0` 可对照 Python 路径。正式启动和机床业务仍由 Python 管理。[独立 GTK 检查工具](P8-gmoccapy-gtk.md)单独构建。

## 回归验证

在完成构建且可导入 linuxcnc 扩展的源码根目录中运行。若扩展安装在其他前缀，设置 `LINUXCNC_PREFIX` 和对应的动态库搜索路径。

```sh
cargo test --offline --locked --manifest-path src/Cargo.toml -p gmoccapy
python3 src/rust/gmoccapy/tests/python_bridge_check.py
python3 src/rust/gmoccapy/tests/python_layout_check.py
```

基准覆盖 300 份配置的 11,100 项查询、5 组偏好文件和布局对照。额外检查混合配置节写回、回零前后的双关节点动索引及 GTK 网格参数类型。测试按源码位置展开路径，图标结果只使用仓库内的主题。
