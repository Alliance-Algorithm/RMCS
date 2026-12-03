# RMCS 交叉编译使用说明（第一阶段）

本文档说明 `rmcs-develop:latest-full`、`build-rmcs-cross` 与 CI 的约定。

## 1. 镜像语义

- `qzhhhi/rmcs-develop:latest`：原有开发镜像，行为不变。
- `qzhhhi/rmcs-develop:latest-full`：`latest` 的超集，额外提供 cross 工具链与对向架构 sysroot。

对应关系：

- `latest-full` 的 `linux/amd64` 变体内置 `/opt/sysroots/arm64`
- `latest-full` 的 `linux/arm64` 变体内置 `/opt/sysroots/amd64`

## 2. 仓库内新增能力

- `rmcs_ws/toolchain.cmake`：双向 cross 参数化工具链文件。
- `.script/build-rmcs-cross`：独立 cross 构建入口，不影响现有 `build-rmcs`。

`build-rmcs-cross` 默认输出目录：

- `rmcs_ws/build-cross-<target-arch>`
- `rmcs_ws/install-cross-<target-arch>`
- `rmcs_ws/log-cross-<target-arch>`

## 3. 使用方式

在 `latest-full` 容器里，根据当前容器架构执行对向架构的交叉编译：

```bash
build-rmcs-cross --target-arch arm64
```

适用于 `linux/amd64` 的 `latest-full` 变体。

```bash
build-rmcs-cross --target-arch amd64
```

适用于 `linux/arm64` 的 `latest-full` 变体。

例如，可追加常见 `colcon build` 参数：

```bash
build-rmcs-cross --target-arch arm64 --packages-up-to rmcs_executor
```

同步交叉编译产物时，使用独立命令 `sync-remote-cross`，默认选择 `arm64`：

```bash
build-rmcs-cross --target-arch arm64
sync-remote-cross
```

目标为 `amd64` 时，显式指定架构：

```bash
build-rmcs-cross --target-arch amd64
sync-remote-cross --target-arch amd64
```

`sync-remote` 同步本机构建的 `rmcs_ws/install`；`sync-remote-cross` 同步
`rmcs_ws/install-cross-<target-arch>`。两者均同步到远端 `/rmcs_install`。
构建目录各自独立，无需创建软链接；`--target-arch` 参数仅用于 `sync-remote-cross`。

切换产物来源时，先使用 `Ctrl+C` 停止当前同步，再启动所需模式。
脚本禁止同时运行多个同步进程，并在退出时停止 Unison 及其子进程。
每次启动都会忽略旧归档，完整比较本地产物与远端内容，并以选中的本地目录为准：
替换内容不同的文件，删除远端独有的旧文件，保留内容相同的文件。
完整比较不意味着重新上传所有文件；首次对齐成功后，使用新归档持续增量同步。
监听阶段也会按内容检查变更路径，避免快速修改同长度文件时被元数据检查跳过。
安装目录缺失或不含 `local_setup.sh` 时会报错退出。

`wait-sync` 的用法不变，首次对齐和增量监听阶段均可等待同步完成。
交叉编译默认不使用 `--symlink-install`，修改配置文件后需要重新构建才能同步。

`clean-rmcs` 会同时删除本机的 `build`、`install`、`log`，以及 `arm64`、`amd64`
对应的 `build-cross-*`、`install-cross-*`、`log-cross-*`。
如果之前使用过 `--link-install`，先执行一次 `clean-rmcs` 清理旧链接和产物，再重新构建。

### OpenVINO

`rmcs_auto_aim_v2` 依赖 OpenVINO，镜像在两个架构上提供同版本（2025.2.0）运行时：

- amd64 来自 Intel apt 源；
- arm64 来自官方 archive，安装于 `/usr/local/OpenVINO-2025.2.0/runtime`。其 CMake
  目录不在标准搜索路径下，`build-rmcs-cross` 检测到后自动传 `-DOpenVINO_DIR`，
  无需额外配置。

arm64 通过 ARM CPU 插件推理（无 GPU/NPU 后端），板端运行时依赖由
`rmcs-runtime` 镜像（同样基于 `rmcs-base`）自带。

## 4. 构建环境隔离约束

`build-rmcs-cross` 会显式清理并重建以下环境，避免 host/target 串用：

- `AMENT_PREFIX_PATH`
- `CMAKE_PREFIX_PATH`
- `COLCON_PREFIX_PATH`
- `PKG_CONFIG_PATH`
- `PKG_CONFIG_LIBDIR`
- `PKG_CONFIG_SYSROOT_DIR`

并且默认启用：

- `--merge-install`
- 不使用 `--symlink-install`

## 5. 本地快速自检

```bash
test -d /opt/sysroots/arm64
command -v aarch64-linux-gnu-gcc
./.script/build-rmcs-cross --target-arch arm64 --packages-up-to rmcs_core
readelf -h rmcs_ws/install-cross-arm64/lib/librmcs_core.so
```

若目标为 `amd64`，将上述 `arm64/aarch64-linux-gnu` 替换为 `amd64/x86_64-linux-gnu`。

本地自检故意覆盖到 `rmcs_core`，用于在推送前尽早暴露 workspace 级联依赖和交叉工具链问题；CI 只保留 `rmcs_executor` 最小 smoke，避免高频业务改动阻塞镜像推送。

## 6. CI 维护约定

- CI 先构建并推送 `qzhhhi/rmcs-base` 双架构 digest。
- 构建 `latest-full` 时显式传入：
  - `SYSROOT_IMAGE_AMD64=<rmcs-base amd64 digest>`
  - `SYSROOT_IMAGE_ARM64=<rmcs-base arm64 digest>`
- `latest-full` 在每个架构 runner 上执行最小 smoke：
  - sysroot 目录存在
  - cross 编译器可执行
  - `build-rmcs-cross --target-arch <opposite> --packages-up-to rmcs_executor` 可完成构建
  - `readelf -h` 校验 `librmcs_executor.so` 架构
