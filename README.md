# K1 BLE Controller

K1 外挂式智能眼镜的 BLE 控制器参考实现，负责手机 BLE 连接、GATT 服务、OTA 分片转发、音频流转发，以及与 K1 主控之间的 UART 通信。

## 1. 职责

- 建立 BLE Peripheral 连接
- 提供 Device Information、Command、Event、OTA 和 Audio 特征
- 在手机 App 与 K1 主控之间转发业务帧
- 接收主控语音命令、电源状态和音频流
- 将 BLE 连接状态和音频订阅状态下发给主控
- 执行 OTA 控制、分片写入、校验和激活

## 2. 相关仓库

- `k1-protocol`：App 与 K1 之间的 GATT 和内部 UART 协议
- `k1-v851s-bsp`：K1 主控板级配置和非显示驱动
- `k1-docs`：开发、刷机和兼容性说明

## 3. 目录结构

```text
.
├── CMakeLists.txt
├── partitions.csv
├── sdkconfig.defaults
├── LICENSE
├── SECURITY.md
├── THIRD_PARTY_NOTICES.md
├── docs/
│   └── build.md
├── main/
│   ├── CMakeLists.txt
│   ├── main.c
│   ├── ble_gatt.c
│   ├── ble_gatt.h
│   ├── ble_protocol.h
│   ├── ota_handler.c
│   ├── ota_handler.h
│   ├── uart_handler.c
│   └── uart_handler.h
└── README.md
```

## 4. 构建入口

本项目使用 ESP-IDF 构建系统。开发环境、目标芯片、工具链版本和厂商依赖将在首个 Developer Preview 前写入 `docs/build.md` 并固定版本。

基础构建流程：

```bash
idf.py build
idf.py -p <PORT> flash monitor
```

实际目标芯片和烧录参数必须由 K1 私有 BSP 提供，不在 App 或协议文档中硬编码。

## 5. 不进入公开仓库

- 本地 `sdkconfig`
- 真实设备 MAC、序列号和生产证书
- 安全启动密钥和签名私钥
- 量产固件和工厂测试配置
- 生产校准参数
- 客户数据和供应商资料

## 6. 当前状态

固件源码、构建入口和经过筛选的配置已导入本仓库。当前版本以 Public Developer Preview 提供，尚未完成目标工具链编译验证和量产安全审查。

公开或发布 Developer Preview 前必须完成：

- 在固定版本的 ESP-IDF 环境中完成构建
- 验证 BLE、UART、音频转发和 OTA
- 完成第三方依赖审核
- 移除量产密钥和生产校准数据
- 生成可复核的测试记录

## 7. 控制器参考资料

BLE 控制器使用 ESP-IDF 构建框架。具体目标硬件、引脚、Flash 和烧录参数由 K1 私有 BSP 提供，不在本仓库硬编码。

第三方芯片厂商文档不属于本仓库公开内容。量产密钥、生产校准参数、PCB 制造与贴片资料不进入本仓库。
