<div align="center">

<img src="./docs/media/hero-wonderduck.jpg" alt="幻尔科技 WonderDuck 全栈开源双足机器鸭" width="100%" />

# WonderDuck

**面向强化学习与具身智能的国产全栈开源 15 自由度双足机器鸭**

[![License: Apache-2.0](https://img.shields.io/badge/Code-Apache--2.0-blue.svg)](LICENSE)
[![Hardware: CC BY-NC-SA 4.0](https://img.shields.io/badge/Hardware%20%26%203D-CC%20BY--NC--SA%204.0-orange.svg)](https://github.com/Hiwonder/wonderduck_hardware)
[![Rust Runtime](https://img.shields.io/badge/Runtime-Rust%20%2B%20ONNX-000000.svg?logo=rust)](#仓库模块架构)
[![Platform](https://img.shields.io/badge/Hardware-RK3566%20%2B%20AT32-green.svg)](#核心硬件与规格参数)
[![RL Stack](https://img.shields.io/badge/RL-MuJoCo%20Warp%20%2B%20PPO-FF7A2F.svg)](https://github.com/Hiwonder/wonderduck_rl)
[![Online Simulator](https://img.shields.io/badge/在线仿真器-立即体验-brightgreen.svg)](https://wonderrl.hiwonder.com.cn/WonderDuck/Simulator/)

[**体验在线仿真器**](https://wonderrl.hiwonder.com.cn/WonderDuck/Simulator/) · [**天猫官方购买**](https://detail.tmall.com/item.htm?id=1098489279281) · [**国内产品官网**](https://hiwonder.com.cn/product-detail/WonderDuck.html) · [**海外官网**](https://www.hiwonder.com/products/wonderduck) · [**中文社区**](https://forum.hiwonder.com.cn/)

[English](README.md) | **简体中文**

</div>

---

## 产品理念

**不同于功能固化、源码封闭的消费级娱乐机器人，WonderDuck 是一款面向具身智能学习和研究的全栈开源双足机器人平台。** 具身智能与双足强化学习（RL），不应被封闭的黑盒硬件或高昂的科研门槛阻挡。**WonderDuck** 从设计第一天起就坚持一个理念：**成品交付、开箱即用，同时把从结构、硬件、固件到训练栈的每一个环节都真正彻底开源。**

我们不是卖一个大众消费级玩具，也不是卖一个需要折腾几天的散件包，而是交付一台出厂即完成标定与预置动作的整机；与此同时，完全开放 **3D 结构图纸、PCB 原理图、板端 Rust 实时控制系统、Web 调试控制台以及基于 MuJoCo Warp 的强化学习训练工程**。开发者既能在几分钟内开箱上手、在浏览器中体验策略，也能自主训练全新步态与动作，并将 `.onnx` 策略无缝部署到真实机器鸭上。得益于 3D 结构完全开源，你可以使用 3D 打印创作出你的专属造型和配色，打造真正属于你自己的具身智能机器人！

---

## 核心卖点与技术优势

- **异构双脑架构（RK3566 + AT32）**：自研四核 **RK3566 Cortex-A55** Linux 主控（集成 `1 TOPS NPU`、WebRTC 实时图传、RKNN 视觉推理与 ONNX 策略运行）协同 **AT32** 实时协处理器，专职高频串行总线舵机通信与双六轴 IMU 姿态融合。
- **[空心杯磁编码舵机](https://www.hiwonder.com/products/hx-08lcm)与高强度金属承重结构**：全身关键关节采用 **[HX-08LCM](https://www.hiwonder.com/products/hx-08lcm)** 空心杯磁编码智能总线舵机（`8 kg·cm` 扭矩、`0.06 s/60°` 响应、不锈钢齿轮、金属主副舵盘）+ **[HTS-01A](https://www.hiwonder.com/products/hx-08lcm)** 微型高速总线舵机，配合**双轴支撑硬质铝合金承重框架**与防滑硅胶脚垫，经得起强化学习实机测试的反复跌倒冲击。
- **完整 Sim-to-Real 闭环**：基于 MuJoCo Warp 与 PPO，通过 [wonderduck_rl](https://github.com/Hiwonder/wonderduck_rl) 或零代码 **WonderRL 桌面端**完成并发训练与训练后仿真验证，导出 `.onnx` 即可经 [WonderDuck Studio](https://github.com/Hiwonder/wonderduck_studio) 上传真机按 `50 Hz` 运行（另提供[在线浏览器仿真器](https://wonderrl.hiwonder.com.cn/WonderDuck/Simulator/)供快速体验内置动作）。
- **多模态感知与端侧 AI**：集成 `800 万像素` 广角摄像头（IMX219）、`TOF200C`（VL53L0X，最远 `2 m`）激光测距传感器、内置麦克风与扬声器，支持 YOLO26n 目标识别、视觉跟随/巡线、测距避障与语音交互。
- **免安装 Web 控制台 & App**：开机连上 Wi-Fi 即可打开 **WonderDuck Studio**（`http://<设备IP>:8090`），实时查看 3D IMU 姿态、WebRTC 图传、在线调试舵机、编辑动作组、一键切换 ONNX 策略与 OTA 升级；配套 Android/iOS 手机 App 与手柄控制。
- **不是开源一部分，而是全栈开源**：整机成品发货、无需组装；结构件、原理图、板端控制、前端控制台与 RL 训练工程全部公开可查、协同演进。

---

## 实机动作演示

以下动作均直接运行在实体 WonderDuck 机器鸭上，涵盖动态平衡行走、自主摔倒起身、踢球、喙部抓取，以及迷宫测距避障与视觉巡线等实机能力：

<table>
  <tr>
    <td align="center" width="50%">
      <img src="./docs/media/motion-walking.gif" alt="WonderDuck 动态行走" width="100%" /><br />
      <b>动态双足行走</b><br />
      <sub>50 Hz 闭环控制 · 全向速度与头部姿态跟踪</sub>
    </td>
    <td align="center" width="50%">
      <img src="./docs/media/motion-fall-recovery.gif" alt="WonderDuck 摔倒自主起身" width="100%" /><br />
      <b>摔倒自主起身</b><br />
      <sub>支持俯卧、仰卧、侧卧等多种姿态自主恢复站立</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="./docs/media/motion-ball-kicking.gif" alt="WonderDuck 动态踢球" width="100%" /><br />
      <b>动态踢球</b><br />
      <sub>单腿动态支撑平衡 · 支持左/右脚循环踢球策略</sub>
    </td>
    <td align="center" width="50%">
      <img src="./docs/media/motion-object-grasping.gif" alt="WonderDuck 喙部抓取物体" width="100%" /><br />
      <b>喙部抓取物体</b><br />
      <sub>下蹲配合嘴部精准啄取并起身（标配 35 mm EVA 骰子）</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="./docs/media/motion-maze-avoidance.gif" alt="WonderDuck 迷宫避障穿越" width="100%" /><br />
      <b>迷宫避障穿越</b><br />
      <sub>TOF200C 激光测距实时感知障碍并自主转向避障</sub>
    </td>
    <td align="center" width="50%">
      <img src="./docs/media/motion-line-following.gif" alt="WonderDuck 视觉巡线" width="100%" /><br />
      <b>视觉巡线行走</b><br />
      <sub>800 万像素广角摄像头实时识别引导线并稳定跟踪</sub>
    </td>
  </tr>
</table>

### 官方视频与技术专栏

<div align="center">

[![WonderDuck 官方发布演示视频](https://i.ytimg.com/vi/tiY8MkiwefY/maxresdefault.jpg)](https://www.youtube.com/watch?v=tiY8MkiwefY)

*点击观看 WonderDuck 官方发布与实机演示视频（YouTube）*

</div>

- **国内视频主页**：[幻尔科技 Bilibili 官方频道](https://space.bilibili.com/470819482)
- **YouTube 专题视频**：[发布总览](https://www.youtube.com/watch?v=tiY8MkiwefY) · [为什么 WonderDuck 抓取这么稳？](https://www.youtube.com/watch?v=Abi70oFPnNg) · [舵机性能为什么决定双足强化学习上限](https://www.youtube.com/watch?v=iJJosiVP4Yg) · [踢球策略训练演示](https://www.youtube.com/watch?v=-IWX_yf1CeM)
- **工程专栏文章**：[全栈自研！幻尔 WonderDuck 凭什么与众不同？](https://forum.hiwonder.com.cn/t/wonderduck/1521) · [How WonderDuck Learns to Walk (EN)](https://www.hiwonder.com/blogs/news/wonderduck)

---

## WonderDuck 即将迎来新玩法！

全新的操控方式与硬件扩展即将登场，让机器鸭解锁更多动作与互动可能！

- **PS3 手柄控制** —— 新增 PS3 手柄操控方式，带来更灵活、直观的遥控体验。
- **翅膀扩展套件** —— 为机器鸭加装可动翅膀，解锁更多趣味动作与个性化玩法。

---

## 在线浏览器仿真器（免安装即开即玩）

直接在浏览器中**快速体验**官方内置的行走、踢球、坐立与拾取策略，无需安装软件或独立显卡（自行训练新策略后的仿真验证请在 **WonderRL 桌面端** 或 `wonderduck_rl` 中完成）：

- **国内版在线仿真器**：https://wonderrl.hiwonder.com.cn/WonderDuck/Simulator/
- **海外英文版在线仿真器**：https://wonderrl.hiwonder.com/WonderDuck/Simulator/

<table>
  <tr>
    <td align="center" width="50%">
      <a href="https://wonderrl.hiwonder.com.cn/WonderDuck/Simulator/">
        <img src="./docs/media/simulator-title-en.jpg" alt="WonderDuck 在线仿真器" width="100%" />
      </a><br />
      <sub>浏览器在线仿真器首页</sub>
    </td>
    <td align="center" width="50%">
      <a href="https://wonderrl.hiwonder.com.cn/WonderDuck/Simulator/">
        <img src="./docs/media/simulator-arena-en.jpg" alt="WonderDuck MuJoCo WASM 实时物理场" width="100%" />
      </a><br />
      <sub>浏览器内 MuJoCo 物理引擎 + 50 Hz ONNX 策略控制</sub>
    </td>
  </tr>
</table>

---

## WonderDuck 全栈开源生态

本仓库（`Hiwonder/wonderduck`）是机器人的**板端核心运行时与控制中枢**。整个 WonderDuck 生态由 4 个紧密协同的开源仓库与在线/桌面工具组成：

| 组件 | 仓库 / 入口 | 定位与职责 | 开源协议 |
| :--- | :--- | :--- | :--- |
| **板端控制运行时** | **[Hiwonder/wonderduck](https://github.com/Hiwonder/wonderduck)** *（本仓库）* | Rust 实时主控守护进程 `robotd`、ONNX 策略推理、总线舵机驱动、双 IMU/BLE/手柄/ToF/WebRTC | Apache-2.0 |
| **Web 控制台 (Studio)** | **[Hiwonder/wonderduck_studio](https://github.com/Hiwonder/wonderduck_studio)** | Web 控制台（`:8090`）：运动控制、3D IMU 标定、舵机调试、动作编辑与 `.onnx` 模型部署 *（子模块）* | AGPL-3.0 |
| **强化学习训练工程** | **[Hiwonder/wonderduck_rl](https://github.com/Hiwonder/wonderduck_rl)** | MuJoCo Warp + `mjlab` + `rsl_rl` PPO 训练、BAM 执行器建模、任务配置与 ONNX 导出 | Apache-2.0 |
| **开源硬件与结构** | **[Hiwonder/wonderduck_hardware](https://github.com/Hiwonder/wonderduck_hardware)** | 全套 45 个 3D 打印 STL 零件（躯干/头部/颈部/双腿）及 RK3566 扩展板/电源板 PCB 原理图 | CC BY-NC-SA 4.0 |
| **在线浏览器仿真器** | **[wonderrl.hiwonder.com.cn](https://wonderrl.hiwonder.com.cn/WonderDuck/Simulator/)** | 免安装浏览器快速体验内置动作策略（[海外英文版](https://wonderrl.hiwonder.com/WonderDuck/Simulator/)） | — |
| **WonderRL 桌面端** | **Windows / macOS / Linux** *（下方直链）* | 零代码可视化强化学习训练、训练后仿真验证与模型导出工作台 | — |

```mermaid
flowchart LR
    HW["wonderduck_hardware<br/>(3D 结构件 + PCB 原理图)"] --> Robot["WonderDuck 实体机器鸭<br/>(15 自由度 · RK3566 + AT32)"]
    Sim["在线浏览器仿真器<br/>(免安装快速体验内置策略)"] -.->|"了解机器鸭能力"| Robot
    RL["wonderduck_rl / WonderRL 桌面端<br/>(MuJoCo Warp PPO 训练与仿真验证)"] -->|"上传 *.onnx"| Studio["wonderduck_studio<br/>(Web 控制台 :8090)"]
    Studio <-->|"JSON-RPC / WebRTC"| Runtime["wonderduck<br/>(板端 Rust robotd · 50 Hz)"]
    Runtime --> Robot
```

---

## 四色外观、核心硬件与开箱清单

<div align="center">
  <img src="./docs/media/color-lineup.jpg" alt="WonderDuck 四种配色：白色、黄色、黑色、蓝色" width="100%" />
  <p><em>提供黄、白、黑、蓝四种模块化 3D 打印外观配色，<b>成品整机发货、开箱即用</b>。</em></p>
</div>

<table>
  <tr>
    <td align="center" width="50%">
      <img src="./docs/media/hw-rk3566.jpg" alt="自研 RK3566 主控核心板" width="100%" /><br />
      <b>自研 RK3566 主控核心板</b><br />
      <sub>四核 Cortex-A55 Linux · 1 TOPS NPU · 1 GB 内存 · 32 GB microSD</sub>
    </td>
    <td align="center" width="50%">
      <img src="./docs/media/hw-at32.jpg" alt="AT32 协处理器与供电板" width="100%" /><br />
      <b>AT32 协处理器与供电管理板</b><br />
      <sub>实时舵机总线轮询 · 双 IMU 姿态融合 · 7–12V 宽压输入</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <a href="https://www.hiwonder.com/products/hx-08lcm"><img src="./docs/media/hw-servos.jpg" alt="HX-08LCM 空心杯磁编码总线舵机" width="100%" /></a><br />
      <b><a href="https://www.hiwonder.com/products/hx-08lcm">HX-08LCM 空心杯磁编码总线舵机</a></b><br />
      <sub>磁编码反馈 · 8 kg·cm 扭矩 · 0.06 s/60° · 不锈钢齿轮与金属舵盘</sub>
    </td>
    <td align="center" width="50%">
      <img src="./docs/media/hw-frame.jpg" alt="双轴支撑铝合金承重框架" width="100%" /><br />
      <b>双轴支撑金属承重框架</b><br />
      <sub>双轴轴承固定减少虚位 · 抗跌落冲击</sub>
    </td>
  </tr>
</table>

<div align="center">
  <img src="./docs/media/unboxing-wonderduck.jpg" alt="WonderDuck 开箱清单" width="88%" />
  <p><em><b>随箱清单：</b>WonderDuck 整机 · 8.4 V 2 A 充电器 · 读卡器 · 35 mm EVA 骰子 · 配件包 · 产品单页</em></p>
</div>

### 详细硬件参数

| 项目 | 参数详情 |
| :--- | :--- |
| **产品名称** | WonderDuck 国产全开源双足机器鸭 |
| **整机尺寸与重量** | `158.6 × 143.9 × 285.8 mm` · `815 g`（包装：`283 × 205 × 165 mm`，约 `1.2 kg`） |
| **主体材质与外观** | 硬质铝合金承重框架 + 模块化 3D 打印外壳（黄 / 白 / 黑 / 蓝四色可选） |
| **自由度** | `15 自由度` |
| **关节舵机** | [`HX-08LCM`](https://www.hiwonder.com/products/hx-08lcm) 空心杯磁编码智能总线舵机（`8 kg·cm`、`0.06 s/60°`、不锈钢齿轮、金属舵盘）+ [`HTS-01A`](https://www.hiwonder.com/products/hx-08lcm) 微型高速总线舵机 |
| **主控系统** | 四核 `RK3566` Cortex-A55（`1 TOPS NPU`、`1 GB` 内存 + `32 GB` microSD 卡），运行 Linux |
| **协处理器** | `AT32` 协处理器，负责高频舵机总线通信与传感器同步 |
| **传感器与音频** | `800 万像素` 高清广角摄像头（IMX219）、双 `QMI8658` 六轴 IMU（躯干 + 头部）、`TOF200C` 激光测距（最远 `2 m`）、麦克风 & 扬声器 |
| **电池与充电** | `7.4 V 2200 mAh 10C` 高倍率锂聚合物电池，标配 `8.4 V 2 A` 充电器 |
| **通信与软件** | Wi-Fi、BLE、WebRTC 图传；WonderDuck Studio Web 控制台（`:8090`）、Android / iOS App、手柄、WonderRL 桌面端 |

---

## 购买渠道、教程资料与软件下载

### 购买链接

| 区域 | 购买渠道 | 入口 |
| :--- | :--- | :--- |
| **国内现货** | **天猫幻尔官方旗舰店（WonderDuck 专属链接）** | **[天猫立即购买](https://detail.tmall.com/item.htm?id=1098489279281)** · **[幻尔天猫旗舰店首页](https://huaner.tmall.com)** |
| **国内官网** | **幻尔科技官方产品页（介绍 / 视频 / FAQ）** | **[hiwonder.com.cn/product-detail/WonderDuck.html](https://hiwonder.com.cn/product-detail/WonderDuck.html)** |
| **海外商城** | **Hiwonder Global Store & Amazon US** | **[hiwonder.com/products/wonderduck](https://www.hiwonder.com/products/wonderduck)** · **[Amazon US](https://www.amazon.com/dp/B0HT3L5KDB)** |

### 资料文档、社区与配套软件

- **课程与资料中心**：[幻尔科技在线课程与资料](https://hiwonder.com.cn/course.html) · [海外英文 Wiki 文档](https://wiki.hiwonder.com/projects/WonderDuck/en/latest/)
- **技术交流社区**：[Hiwonder 中文社区](https://forum.hiwonder.com.cn/) · [Hiwonder Global Forum (EN)](https://forum.hiwonder.com/)
- **国内代码镜像**：[Gitee 官方仓库](https://gitee.com/hiwonder_official/wonderduck)
- **WonderRL 桌面强化学习软件下载**：
  - **国内高速下载（阿里云深圳）**：[Windows 安装包 (.exe)](https://wonder-hub.oss-cn-shenzhen.aliyuncs.com/wonderrl/releases/latest/WonderRL-windows-x64.exe) · [macOS Apple Silicon (.dmg)](https://wonder-hub.oss-cn-shenzhen.aliyuncs.com/wonderrl/releases/latest/WonderRL-macos-arm64.dmg) · [Linux (.deb)](https://wonder-hub.oss-cn-shenzhen.aliyuncs.com/wonderrl/releases/latest/WonderRL-linux-x64.deb)
  - **海外下载（阿里云美东）**：[Windows (.exe)](https://hiwonder-overseas.oss-us-east-1.aliyuncs.com/wonderrl/releases/latest/WonderRL-windows-x64.exe) · [macOS (.dmg)](https://hiwonder-overseas.oss-us-east-1.aliyuncs.com/wonderrl/releases/latest/WonderRL-macos-arm64.dmg) · [Linux (.deb)](https://hiwonder-overseas.oss-us-east-1.aliyuncs.com/wonderrl/releases/latest/WonderRL-linux-x64.deb)

---

## 仓库模块架构

本仓库为 Rust Workspace，包含机器人板端各守护进程、驱动模块与调试工具：

| 目录 / Crate | 功能说明 |
| :--- | :--- |
| `robotd/`、`duck-control/` | 机器人控制核心守护进程、ONNX 策略推理主循环、舵机总线与传感器采集 |
| `robotd-params/`、`kinematics/`、`odometry/` | `robotd` 启动参数校验与默认配置、运动学定义、里程计估计 |
| `mediad/`、`uyvy/`、`duck-detect/`、`pet-detect/` | 摄像头 UYVY 转 RGB、麦克风/音频处理、WebRTC 推流与 RKNN NPU 目标检测 |
| `btd/`、`duck-ble/`、`padd/`、`pad-imu/` | 低功耗蓝牙 GATT JSON-RPC 通信协议与无线手柄控制映射 |
| `configd/`、`tof/`、`sounds/`、`duck-ipc-proto/` | Wi-Fi 与设备标识服务、ToF 测距（`tofd`）、提示音管理与服务间 IPC 契约 |
| `updater/`、`robotctl/`、`duckctl/` | 带签名校验与回滚保护的 OTA 更新器（`updaterd`）以及本机 / BLE CLI 工具 |
| `extensions/wonderduck_studio/` | Git 子模块，指向 [WonderDuck Studio](https://github.com/Hiwonder/wonderduck_studio)（`:8090` 控制台与 `webpadd`） |
| `deploy/`、`scripts/` | Systemd 服务配置、`robotd.toml`、`updater.toml`、RK3566 / UNO Q 配置及装机更新脚本 |

---

## TODO

- [ ] 自动踢球
- [ ] 自动拾取
- [ ] 轮滑模式
- [ ] 解锁更多动作
- [ ] 进阶版本（配备可动翅膀和 PS3 手柄）
- [ ] 接入大模型

---

## 更新、编译与部署指南

OTA 升级流程、电脑交叉编译（`cargo-zigbuild`）、板端本地编译（`RK3566`）以及串口通信故障恢复的完整命令与说明已整理至独立文档：

| 文档章节 | 说明 | 入口 |
| :--- | :--- | :--- |
| **OTA 更新与恢复** | 通过 Studio（`0.2.0+`）界面更新，或终端 `update.py` 升级 | [更新与部署](docs/update-and-deployment_zh.md#更新与部署) |
| **在电脑上交叉编译** | x86-64 Ubuntu / WSL 2 交叉编译 ARM64 程序与 Studio 前端并推送到真机 | [交叉编译指南](docs/update-and-deployment_zh.md#在电脑上交叉编译) |
| **在实机上编译部署** | RK3566 板端拉取源码（含自动临时 Swap）与本地编译 | [实机编译部署](docs/update-and-deployment_zh.md#在实机上编译和部署) |
| **状态读取故障恢复** | 串口读取异常时的保护与排查恢复说明 | [恢复状态读取故障](docs/update-and-deployment_zh.md#恢复状态读取故障) |

---

## 开源协议

- 本仓库核心运行时源码采用 [Apache-2.0 License](LICENSE) 开源。
- 子模块 `extensions/wonderduck_studio` 采用 AGPL-3.0 协议；[wonderduck_hardware](https://github.com/Hiwonder/wonderduck_hardware) 中的三维结构模型采用 CC BY-NC-SA 4.0 协议。

## 致谢

- [MicroDuck](https://github.com/pollen-robotics/microduck)
- [MjLab](https://github.com/mujocolab/mjlab)
- [MuJoCo](https://github.com/google-deepmind/mujoco)
- [BAM](https://github.com/Rhoban/bam)
