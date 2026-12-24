# P1-01 五轴转台运动学

基线为 `ef9122a2e8355be8793d60b549d1494c145f64e8`，数学函数来自草案 `14b3415`。

| 保留的 C 插件入口 | Rust 计算函数 |
| --- | --- |
| xyzacKinematicsForward | ac_forward |
| xyzacKinematicsInverse | ac_inverse |
| xyzbcKinematicsForward | bc_forward |
| xyzbcKinematicsInverse | bc_inverse |

删除了 `trtfuncs.c` 中上述四套公式。C 继续注册 HAL 引脚、按首次出现的关节读取坐标、向同一坐标的所有关节写回位置。每次调用读取当前旋转中心、机械偏置和刀长。初始化失败时拒绝计算。外部插件入口和 flags 参数不变。

Rust 接收两个互不重叠、只在本次调用中有效的栈数组。第一组是 XYZABCUVW 九个 double，第二组是三维旋转中心、三维偏置和刀长七个 double。Rust 原地更新前三个坐标。USPACE 构建将同一 PIC 对象链接到两个插件，不依赖历史源码。

## 开发验证

先在独立目录用上述基线构建原版两个插件。在已配置的当前 USPACE 源码根目录运行以下命令，TRT_REFERENCE 使用基线 rtlib 的绝对路径。

```sh
sh src/rust/test-debian12.sh
make -C src check-trt TRT_REFERENCE=/path/to/baseline/rtlib
```

测试通过 dlopen 加载新旧动态库，用进程内存提供 HAL 引脚，调用公开的正逆接口。每个插件分别测试标准顺序、混合大小写重排和 XXYZABCUVW 重复关节及可选轴。每种映射独立启动进程，以种子 12345 生成 10000 组输入，每组更新全部偏置。比较全部九轴、所有关节和未映射位置的哨兵值。绝对误差上限为 1e-9 加参考值绝对值的 1e-12 倍。相对误差只统计非零参考值。

本次 Debian 12 测试复用已有 USPACE 配置，在独立源码目录重新编译新旧插件。120000 次方向对照的最大绝对误差和相对误差均为 0。Rust 测试覆盖正逆双向往返、超一圈角度及刀长方向。打包脚本增加两个插件的存在性检查。本机缺少 Debian 构建依赖，完整 deb 构建和安装未验证。未验证真实 HAL 调度、最坏执行时间和机床硬件。
