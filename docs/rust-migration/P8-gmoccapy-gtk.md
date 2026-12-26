# P8 GTK3 控件和信号检查

正式入口仍为 `gmoccapy`。它负责建立 LinuxCNC 连接、HAL 引脚、机床状态和 GTK 回调。[配置和布局](P8-gmoccapy.md)已接入这个入口。

`src/rust/gmoccapy-gtk` 是独立的开发检查工具。它嵌入 CPython 注册 GladeVCP 控件，在 GTK 主线程加载 Glade 并连接信号。仅支持 `--check`。原型按名称传递控件 ID 和信号名，尚未适配实际控件、事件参数、信号返回值和机床业务回调，因此不能作为操作机床的界面。正式离线构建和安装不依赖此工具。

在已配置 LinuxCNC 运行环境的源码根目录中，使用 GTK3、Python 3.11 和可用的 X11 显示器运行以下命令。独立 Cargo 工作区首次构建需要准备锁文件中的依赖。

```sh
bash src/rust/gmoccapy-gtk/build.sh
src/rust/gmoccapy-gtk/target/release/gmoccapy-rs --check
cargo test --locked --manifest-path src/rust/gmoccapy-gtk/Cargo.toml
```

回归测试检查 Glade 对象和信号清单，并在缩放按钮上触发一次 clicked，验证注册的 Python 回调收到通知。控件树检查不代表所有业务回调均已适配。
