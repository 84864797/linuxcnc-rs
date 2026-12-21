# LinuxCNC PathView

Upstream LinuxCNC v2.9.10 source subset and downstream patch kit. Run create-branch.sh to materialize the complete upstream tree. The Docker build uses pathview.patch.

# PathView 2 · 刀路存储测试说明

使用此包替代旧版构建材料。包含完整增量补丁、建分支脚本、构建脚本和便于阅读的新增文件。当前为实验源码，未生成安装包。未进行原生编译或硬件测试。

## 存储变化

GLCanon 的 traverse、feed、arcfeed 改用 Rust 分块存储，保留 dwells 和原解释器。每块最多 4096 段。三轴记录每段 88 字节，包含 64 位源行号、双精度起终点 XYZ、进给和刀具偏移。块内如存在其他轴数据，则用完整九轴格式，每段 184 字节。这里仅统计净数据。范围计算仍用官方 gcode.calc_extents，反旋转数据按需生成。高亮由 Rust 按块筛选重复行号。绘图时按块还原 C++ 接口所需的 Python 列表。自定义控件若会修改、拼接刀段列表或严格检查 list 类型，需要单独验证。

## 存储开关

    linuxcnc-pathview --pathview-check
    LINUXCNC_PATHVIEW_STORE=0 linuxcnc-pathview
    linuxcnc-pathview

第二条使用原版 Python 列表，第三条默认启用 Rust。每次关闭当前进程再启动下一项。检查输出 Segments 表示新后端，list 表示旧后端。存储开关与图形缓存开关相互独立。

## 测试范围

本地已验证 Python 参考接口、模拟百万段分块读写及补丁。Docker 构建还会检查 Rust 单元测试、真实 ABI 和官方范围函数。构建输出 store-benchmark.json，对比独立进程生成的 10 万段数据，记录 append_s、extents_s、lookup_ms、peak_RSS_KiB 和边界。结果不代表真实 NC 文件解析或显卡性能。请在仿真中另行验证空文件、多轴、圆弧、刀补、G54、G92、坐标旋转、高亮、切换程序和加工范围。


# LinuxCNC PathView · 2.9.10 独立包构建材料

本包采用 feature/linuxcnc-pathview 方案，替代旧的同名升级方案。没有预编译 DEB。仅作独立仿真验证，未经实机验证，不具备已验证的硬件访问或实时控制能力。构建不会安装到宿主机。需要能访问 GitHub、Docker Hub、Debian 仓库。

## 首选构建方式

在解压出的 Dockerfile 目录中运行（Linux 容器，Debian 12 amd64）。

    docker buildx build --platform linux/amd64 --output type=local,dest=./dist .

create-branch.sh 克隆官方 v2.9.10，核验 86cdca76fa2a36274c432caa21952b23c267989a 后创建分支。pathview.patch 修改共享绘图逻辑，增加 Rust 库和专用打包流程。Docker 验证阶段在临时容器内安装 Debian 仓库的 linuxcnc-uspace，安装 PathView，检查文件冲突、加载位置，再卸载 PathView 并核对原包。测试不启动运动控制。构建成功后 dist 应有以下文件。

- linuxcnc-pathview_2.9.10+pathview2_amd64.deb
- linuxcnc-pathview-source.tar.gz，配套完整源码
- coinstall.txt，含检测时原包版本。不能替代你所用官方 2.9.8 环境的验证。

## 手动开发

在 Debian 12 干净构建环境中安装 git、dpkg-dev、python3、lsb-release、build-essential，然后运行以下命令。

    sh create-branch.sh
    cd linuxcnc-2.9.10-pathview
    ./debian/configure no-docs
    sudo apt-get build-dep ./
    bash src/pathview/package.sh

包输出在仓库的上一级。手动路线不执行容器共存测试。必须使用 package.sh，普通 dpkg-buildpackage 仍走上游同名包流程。源码预览目录只供阅读，不能代替完整仓库。

## 试装与回退

先在仿真电脑上备份用户配置，退出所有 LinuxCNC 实例。在 dist 目录预演安装。

    sudo apt -s install ./linuxcnc-pathview_2.9.10+pathview2_amd64.deb

如拟删除或替换官方 LinuxCNC 包，请停止。预演符合预期后执行以下命令。

    sudo apt install ./linuxcnc-pathview_2.9.10+pathview2_amd64.deb
    linuxcnc-pathview --pathview-check
    linuxcnc-pathview

原版仍用 linuxcnc。启动器只给自身进程及子进程设置路径。PathView 文件仅位于 /opt/linuxcnc-pathview、/usr/bin/linuxcnc-pathview 和 /usr/share/applications/linuxcnc-pathview.desktop。常规配置搜索仍包含 ~/linuxcnc/configs。安装器不改用户配置，但两个版本运行时可能写入同一份参数、偏好和刀具表，首次测试使用独立副本。绝对路径、自定义 HAL、EtherCAT、外部驱动和 GUI 需要逐项验证。未打包 setuid 权限和全局 udev 规则。进程名检查只提供提示，不是互锁，两个版本不可同时运行。

原版渲染对照与卸载分别运行如下命令。

    LINUXCNC_PATHVIEW_STORE=0 LINUXCNC_PATHVIEW=0 linuxcnc-pathview
    sudo apt remove linuxcnc-pathview
