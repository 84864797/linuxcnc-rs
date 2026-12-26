# P8 AXIS 的 GLX 和 OpenGL 接入

默认构建生成 `_togl.so`、`libaxisgl.so` 和 Python 桥。Togl 从自身所在目录加载 Rust 库，检查窗口创建、切换、交换缓冲、调整大小和释放入口。Tk 负责销毁原生窗口，Rust 释放 GLX 上下文。

AXIS 通过 Rust 执行部分 OpenGL 绘制、投影和反投影、平移旋转、拾取与显示列表操作。Tk 事件循环、鼠标绑定、视图预设和部分绘制仍在 Python 中。设置 `LINUXCNC_AXISGL=0` 可以对照原有路径。

实时绘制时每条 GL 指令只执行一次。GLX 符号表按线程缓存，GL 函数按需解析。只有显式创建的测试句柄记录轨迹。拾取缓冲区以字为单位分配，解析时按命中记录数迭代。

## 回归验证

完成源码构建并加载 LinuxCNC 运行环境后，在源码根目录运行以下命令。最后一项需要支持 GLX 的 X11 显示器。

```sh
cargo test --offline --locked --manifest-path src/Cargo.toml -p axisgl
python3 src/rust/axisgl/tests/python_bridge_check.py
python3 src/rust/axisgl/tests/live_glx.py
```

轨迹测试检查调用顺序和参数。GLX 测试另外检查 Rust 窗口入口确实被加载、投影往返、显示列表拾取、矩阵平移、重复绘制与窗口销毁。显卡驱动兼容性仍需目标机器验证。
