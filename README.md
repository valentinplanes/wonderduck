<div align="center">

<img src="./docs/media/hero-wonderduck.jpg" alt="Hiwonder WonderDuck Open-Source Bipedal Robot" width="100%" />

# WonderDuck

**Fully Open-Source 15-DOF Bipedal Robot for Reinforcement Learning & Embodied AI**

[![License: Apache-2.0](https://img.shields.io/badge/Code-Apache--2.0-blue.svg)](LICENSE)
[![Hardware: CC BY-NC-SA 4.0](https://img.shields.io/badge/Hardware%20%26%203D-CC%20BY--NC--SA%204.0-orange.svg)](https://github.com/Hiwonder/wonderduck_hardware)
[![Rust Runtime](https://img.shields.io/badge/Runtime-Rust%20%2B%20ONNX-000000.svg?logo=rust)](#repository-architecture)
[![Platform](https://img.shields.io/badge/Hardware-RK3566%20%2B%20AT32-green.svg)](#hardware--specifications)
[![RL Stack](https://img.shields.io/badge/RL-MuJoCo%20Warp%20%2B%20PPO-FF7A2F.svg)](https://github.com/Hiwonder/wonderduck_rl)
[![Online Simulator](https://img.shields.io/badge/Browser%20Sim-Try%20Live%20Demo-brightgreen.svg)](https://wonderrl.hiwonder.com/WonderDuck/Simulator/)

[**Try Browser Simulator**](https://wonderrl.hiwonder.com/WonderDuck/Simulator/) · [**Buy on Hiwonder**](https://www.hiwonder.com/products/wonderduck) · [**Buy on Amazon**](https://www.amazon.com/dp/B0HT3L5KDB) · [**User Manual**](https://wiki.hiwonder.com/projects/WonderDuck/en/latest/docs/1.%20WonderDuck%20User%20Manual.html) · [**Official Wiki**](https://wiki.hiwonder.com/projects/WonderDuck/en/latest/) · [**Watch Launch Video**](https://www.youtube.com/watch?v=tiY8MkiwefY) · [**Community Forum**](https://forum.hiwonder.com/)

**English** | [简体中文](README_zh.md)

</div>

---

## Product Philosophy

**Unlike consumer entertainment robots with fixed features and closed-source software, WonderDuck is a full-stack open-source bipedal robotics platform built for embodied AI learning and research.** Embodied AI and bipedal reinforcement learning (RL) shouldn't stay locked behind closed black-box hardware or steep research barriers. From day one, **WonderDuck** was built around one conviction: **ship fully assembled and ready out of the box, while genuinely open-sourcing every layer from mechanics, hardware, and firmware to the RL training stack.**

We are not selling a mass-market consumer toy, nor a DIY kit that takes days to assemble — WonderDuck ships **fully assembled and factory-calibrated with built-in motions**, while fully open-sourcing its **3D mechanical CAD, PCB schematics, onboard Rust real-time runtime, web debugging console, and GPU-accelerated MuJoCo Warp reinforcement learning pipeline**. Developers can unbox it in minutes, try built-in policies in their browser, train brand-new gaits and behaviors, and seamlessly deploy `.onnx` policies straight to the real robot. And because the 3D mechanical design is completely open source, you can 3D-print your own custom shells, styling, and colorways to build an embodied AI robot that is truly yours!

---

## Why WonderDuck: Key Advantages & Highlights

- **Heterogeneous Dual-Brain Architecture (RK3566 + AT32)** — Combines an in-house quad-core **RK3566 Cortex-A55** Linux computer (`1 TOPS NPU`, WebRTC video streaming, RKNN edge vision, ONNX policy inference) with a dedicated **AT32** real-time co-processor for deterministic high-frequency serial bus servo control and dual 6-axis IMU fusion.
- **[Coreless Magnetic-Encoder Servos](https://www.hiwonder.com/products/hx-08lcm) & High-Strength Metal Frame** — Driven by custom **[HX-08LCM](https://www.hiwonder.com/products/hx-08lcm)** coreless magnetic-encoder bus servos (`8 kg·cm` torque, `0.06 s/60°` speed, stainless steel gears, metal servo horns) and an **[HTS-01A](https://www.hiwonder.com/products/hx-08lcm)** micro high-speed bus servo inside a **dual-axis hard aluminum alloy frame** with anti-slip silicone foot pads — built to absorb repeated falls during RL testing.
- **True Sim2Real Closed Loop** — Train PPO policies across thousands of parallel environments in MuJoCo Warp via [wonderduck_rl](https://github.com/Hiwonder/wonderduck_rl) or the zero-code **WonderRL Desktop** app, validate trained policies inside **WonderRL**'s simulation environment, and drop the exported `.onnx` policy straight onto WonderDuck via [WonderDuck Studio](https://github.com/Hiwonder/wonderduck_studio) (plus an [Online Browser Simulator](https://wonderrl.hiwonder.com/WonderDuck/Simulator/) for quick zero-install hands-on previews).
- **Multimodal Edge AI & Perception** — Integrated `8 MP` wide-angle camera (`IMX219`), `TOF200C` (`VL53L0X`, up to `2 m`) laser ranging sensor, microphone, and speaker — enabling YOLO26n object detection, person/target following, visual line tracking, ToF obstacle avoidance, and voice interaction.
- **Zero-Install Web Console & App Control** — Connect over Wi-Fi to **WonderDuck Studio** (`http://<device-ip>:8090`) for live 3D IMU telemetry, WebRTC FPV camera view, servo debugging, action editing, ONNX policy switching, and one-click OTA updates — plus iOS/Android App and gamepad control.
- **Fully Assembled, Full-Stack Open Source** — Zero assembly required to start playing; every mechanical part, schematic, Rust daemon, and RL reward function is open for research, coursework, and custom modifications.

---

## See WonderDuck in Action

Every movement below runs learned or pre-installed policies directly on the physical hardware — from dynamic bipedal walking, fall recovery, ball kicking, and beak grasping to ToF maze obstacle avoidance and visual line following.

<table>
  <tr>
    <td align="center" width="50%">
      <img src="./docs/media/motion-walking.gif" alt="WonderDuck Dynamic Bipedal Walking" width="100%" /><br />
      <b>Dynamic Bipedal Walking</b><br />
      <sub>Omnidirectional velocity & head-pose tracking at 50 Hz</sub>
    </td>
    <td align="center" width="50%">
      <img src="./docs/media/motion-fall-recovery.gif" alt="WonderDuck Autonomous Fall Recovery" width="100%" /><br />
      <b>Autonomous Fall Recovery</b><br />
      <sub>Self-righting from prone, supine, or side falls</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="./docs/media/motion-ball-kicking.gif" alt="WonderDuck Ball Kicking" width="100%" /><br />
      <b>Dynamic Ball Kicking</b><br />
      <sub>Single-leg balance & recurrent kick policies (left / right)</sub>
    </td>
    <td align="center" width="50%">
      <img src="./docs/media/motion-object-grasping.gif" alt="WonderDuck Beak Object Pickup" width="100%" /><br />
      <b>Beak Object Grasping</b><br />
      <sub>Coordinated squat, beak pickup & recovery with 35 mm EVA dice</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <img src="./docs/media/motion-maze-avoidance.gif" alt="WonderDuck ToF Maze Obstacle Avoidance" width="100%" /><br />
      <b>Maze Obstacle Avoidance</b><br />
      <sub>TOF200C laser ranging for autonomous maze navigation</sub>
    </td>
    <td align="center" width="50%">
      <img src="./docs/media/motion-line-following.gif" alt="WonderDuck Visual Line Following" width="100%" /><br />
      <b>Visual Line Following</b><br />
      <sub>8 MP wide-angle vision tracking along curved paths</sub>
    </td>
  </tr>
</table>

### Official Videos & Engineering Deep-Dives

<div align="center">

[![Watch WonderDuck Launch Video on YouTube](https://i.ytimg.com/vi/tiY8MkiwefY/maxresdefault.jpg)](https://www.youtube.com/watch?v=tiY8MkiwefY)

*Click above to watch the official WonderDuck launch & demo video on YouTube*

</div>

- **Launch & Order Overview**: [WonderDuck is now open for orders (YouTube)](https://www.youtube.com/watch?v=tiY8MkiwefY)
- **Engineering Deep-Dives**:
  - [Why can WonderDuck grab things so easily?](https://www.youtube.com/watch?v=Abi70oFPnNg)
  - [Why the Servo Matters on Reinforcement Learning on Biped Robot](https://www.youtube.com/watch?v=iJJosiVP4Yg)
  - [WonderDuck is learning how to kick](https://www.youtube.com/watch?v=-IWX_yf1CeM)
- **Written Articles**: [How WonderDuck Learns to Walk](https://www.hiwonder.com/blogs/news/wonderduck) · [What Makes WonderDuck Different](https://www.hiwonder.com/blogs/news/wonderduck-different)
- **Official Channel**: [Hiwonder YouTube Channel](https://www.youtube.com/channel/UCsQ9JmAk1Mjiz5AvQHUEYdg)

---

## What's Next for WonderDuck?

WonderDuck is getting new ways to move, play, and interact. Two exciting upgrades are coming soon!

- **PS3 Controller Support** — Take control with a PS3 gamepad for a more flexible and engaging remote-control experience.
- **Wing Expansion Kit** — Give WonderDuck a new look with servo-driven wings, adding more movement possibilities and playful interactions.

---

## Try It Live in Your Browser

Run the **built-in locomotion, kick, sit-stand, and ground-pickup ONNX policies** directly in your browser for a quick zero-install hands-on experience (no GPU required; for validating your own newly trained policies after training, use **WonderRL Desktop** or `wonderduck_rl`):

- **Online Simulator**: https://wonderrl.hiwonder.com/WonderDuck/Simulator/

<table>
  <tr>
    <td align="center" width="50%">
      <a href="https://wonderrl.hiwonder.com/WonderDuck/Simulator/">
        <img src="./docs/media/simulator-title-en.jpg" alt="WonderDuck Browser Simulator Start Screen" width="100%" />
      </a><br />
      <sub>Browser Simulator — Launch Screen</sub>
    </td>
    <td align="center" width="50%">
      <a href="https://wonderrl.hiwonder.com/WonderDuck/Simulator/">
        <img src="./docs/media/simulator-arena-en.jpg" alt="WonderDuck Browser Simulator 3D Arena" width="100%" />
      </a><br />
      <sub>Live MuJoCo WASM Physics + 50 Hz ONNX Policy Control</sub>
    </td>
  </tr>
</table>

---

## WonderDuck Open-Source Ecosystem

This repository (`Hiwonder/wonderduck`) is the **onboard robot runtime and control core**. All layers of the WonderDuck stack live in four tightly coupled repositories plus the online tools:

| Component | Repository / Link | Role in Ecosystem | License |
| :--- | :--- | :--- | :--- |
| **Onboard Control Runtime** | **[Hiwonder/wonderduck](https://github.com/Hiwonder/wonderduck)** *(this repo)* | Rust real-time control daemon (`robotd`), ONNX policy runner, servo bus, dual-IMU, BLE/gamepad/ToF/WebRTC | Apache-2.0 |
| **Web Console (Studio)** | **[Hiwonder/wonderduck_studio](https://github.com/Hiwonder/wonderduck_studio)** | Web UI (`:8090`) for motion control, 3D IMU calibration, servo tuning, action editing & `.onnx` deployment *(git submodule)* | AGPL-3.0 |
| **RL Training Stack** | **[Hiwonder/wonderduck_rl](https://github.com/Hiwonder/wonderduck_rl)** | MuJoCo Warp + `mjlab` + `rsl_rl` PPO training, BAM actuator model, task configs & ONNX export | Apache-2.0 |
| **Hardware & CAD/PCB** | **[Hiwonder/wonderduck_hardware](https://github.com/Hiwonder/wonderduck_hardware)** | 45 printable 3D STL parts (`01_trunk`–`05_right_leg`) and RK3566/power board PCB schematics | CC BY-NC-SA 4.0 |
| **Online Simulator** | **[wonderrl.hiwonder.com](https://wonderrl.hiwonder.com/WonderDuck/Simulator/)** | Zero-install browser sandbox for quick try-out of built-in policies | — |
| **WonderRL Desktop** | **Windows / macOS / Linux** *(links below)* | Visual no-code RL training, simulation validation & model export workbench | — |

```mermaid
flowchart LR
    HW["wonderduck_hardware<br/>(3D STL + PCB Schematics)"] --> Robot["Physical WonderDuck<br/>(15-DOF · RK3566 + AT32)"]
    Sim["Online Browser Simulator<br/>(Quick Try-Out · Built-in Policies)"] -.->|"Explore Capabilities"| Robot
    RL["wonderduck_rl / WonderRL Desktop<br/>(MuJoCo Warp PPO Training & Sim Validation)"] -->|"Upload *.onnx"| Studio["wonderduck_studio<br/>(Web Console :8090)"]
    Studio <-->|"JSON-RPC / WebRTC"| Runtime["wonderduck<br/>(Rust robotd @ 50 Hz)"]
    Runtime --> Robot
```

---

## Hardware & Visual Showcase

<div align="center">
  <img src="./docs/media/color-lineup.jpg" alt="WonderDuck Color Lineup: White, Yellow, Black, Blue" width="100%" />
  <p><em>Available in four modular 3D-printed colorways — Yellow, White, Black, and Blue — all arriving <b>100% pre-assembled</b>.</em></p>
</div>

<table>
  <tr>
    <td align="center" width="50%">
      <img src="./docs/media/hw-rk3566.jpg" alt="RK3566 Core Board" width="100%" /><br />
      <b>In-House RK3566 Core Controller</b><br />
      <sub>Quad-core Cortex-A55 Linux · 1 TOPS NPU · 1 GB RAM · 32 GB microSD</sub>
    </td>
    <td align="center" width="50%">
      <img src="./docs/media/hw-at32.jpg" alt="AT32 Co-Processor Power Board" width="100%" /><br />
      <b>AT32 Real-Time Co-Processor & Power Board</b><br />
      <sub>High-frequency servo bus polling, dual IMU sampling & 7–12V DC power</sub>
    </td>
  </tr>
  <tr>
    <td align="center" width="50%">
      <a href="https://www.hiwonder.com/products/hx-08lcm"><img src="./docs/media/hw-servos.jpg" alt="HX-08LCM Coreless Magnetic Encoder Bus Servo" width="100%" /></a><br />
      <b><a href="https://www.hiwonder.com/products/hx-08lcm">HX-08LCM Coreless Bus Servos</a></b><br />
      <sub>Magnetic encoder · 8 kg·cm torque · 0.06 s/60° · stainless steel gears</sub>
    </td>
    <td align="center" width="50%">
      <img src="./docs/media/hw-frame.jpg" alt="Dual-Axis Aluminum Alloy Frame" width="100%" /><br />
      <b>Dual-Axis Aluminum Alloy Frame</b><br />
      <sub>Dual-bearing joint mounts & metal horns for minimal backlash</sub>
    </td>
  </tr>
</table>

<div align="center">
  <img src="./docs/media/unboxing-wonderduck.jpg" alt="Unboxing WonderDuck" width="88%" />
  <p><em><b>In the Box:</b> Pre-assembled WonderDuck · 8.4 V 2 A Charger · microSD Card Reader · 35 mm EVA Dice · Accessory Pack · Quick-Start Card</em></p>
</div>

### Technical Specifications

| Specification | Detail |
| :--- | :--- |
| **Product Name** | Hiwonder WonderDuck Open-Source Bipedal Robot |
| **Dimensions & Weight** | `158.6 × 143.9 × 285.8 mm` · `815 g` (packaged: `283 × 205 × 165 mm`, ~`1.2 kg`) |
| **Structure** | Hard aluminum alloy load-bearing frame + modular 3D-printed outer shells (Yellow / White / Black / Blue) |
| **Degrees of Freedom** | `15 DOF` (bipedal legs, 2-axis neck, beak + wing actuation) |
| **Actuators** | [`HX-08LCM`](https://www.hiwonder.com/products/hx-08lcm) coreless magnetic-encoder serial bus servos (`8 kg·cm`, `0.06 s/60°`, steel gears, metal horns) + [`HTS-01A`](https://www.hiwonder.com/products/hx-08lcm) micro bus servo |
| **Main Controller** | Quad-core `RK3566` Cortex-A55 (`1 TOPS NPU`, `1 GB RAM`, `32 GB microSD`) running Linux |
| **Co-Processor** | `AT32` MCU for real-time bus I/O and sensor synchronization |
| **Sensors & Audio** | `8 MP` wide-angle MIPI camera (`IMX219`), dual `QMI8658` 6-axis IMUs (body + head), `TOF200C` (`VL53L0X`, up to `2 m`), mic & speaker |
| **Battery & Charging** | `7.4 V 2200 mAh 10C` LiPo battery with `8.4 V 2 A` charger included |
| **Connectivity & Software** | Wi-Fi, BLE, WebRTC video; WonderDuck Studio (`:8090`), Android/iOS App, Gamepad, WonderRL Desktop |

---

## Purchase, Documentation & Downloads

### Where to Buy

- **Hiwonder Official Store** (4 Colorways, Pre-Assembled): **[https://www.hiwonder.com/products/wonderduck](https://www.hiwonder.com/products/wonderduck)**
- **Amazon US**: **[https://www.amazon.com/dp/B0HT3L5KDB](https://www.amazon.com/dp/B0HT3L5KDB)**

### Documentation, Community & Software

- **WonderDuck User Manual**: [1. WonderDuck User Manual](https://wiki.hiwonder.com/projects/WonderDuck/en/latest/docs/1.%20WonderDuck%20User%20Manual.html)
- **Official Wiki / Tutorials**: https://wiki.hiwonder.com/projects/WonderDuck/en/latest/
- **Community Forum**: https://forum.hiwonder.com/
- **WonderRL Desktop App** (Visual RL Training, Post-Training Simulation Validation & Export):
  - [Windows Installer (.exe)](https://hiwonder-overseas.oss-us-east-1.aliyuncs.com/wonderrl/releases/latest/WonderRL-windows-x64.exe) · [macOS Apple Silicon (.dmg)](https://hiwonder-overseas.oss-us-east-1.aliyuncs.com/wonderrl/releases/latest/WonderRL-macos-arm64.dmg) · [Linux (.deb)](https://hiwonder-overseas.oss-us-east-1.aliyuncs.com/wonderrl/releases/latest/WonderRL-linux-x64.deb)

---

## Repository Architecture

This Rust workspace contains the robot's onboard services, hardware drivers, and development CLIs:

| Crate / Directory | Purpose |
| :--- | :--- |
| `robotd/`, `duck-control/` | Core robot control daemon, ONNX policy inference loop, servo bus & IMU sensing |
| `robotd-params/`, `kinematics/`, `odometry/` | Startup parameter validation, kinematics definitions & odometry estimation |
| `mediad/`, `uyvy/`, `duck-detect/`, `pet-detect/` | Camera UYVY-to-RGB pipeline, mic/audio, WebRTC streaming & RKNN NPU detection |
| `btd/`, `duck-ble/`, `padd/`, `pad-imu/` | Bluetooth Low Energy GATT JSON-RPC transport & gamepad controller mapping |
| `configd/`, `tof/`, `sounds/`, `duck-ipc-proto/` | Wi-Fi & identity config service, ToF ranging (`tofd`), audio prompts & IPC contracts |
| `updater/`, `robotctl/`, `duckctl/` | Rollback-safe signed OTA updater (`updaterd`) & local/BLE CLI tools |
| `extensions/wonderduck_studio/` | Git submodule hosting [WonderDuck Studio](https://github.com/Hiwonder/wonderduck_studio) (`:8090` web console & `webpadd`) |
| `deploy/`, `scripts/` | Systemd units, `robotd.toml`, `updater.toml`, RK3566/UNO Q configs & setup scripts |

---

## TODO

- [ ] Autonomous soccer kicking
- [ ] Autonomous pickup
- [ ] Roller-skating mode
- [ ] Unlock more motions
- [ ] Advanced edition with movable wings and a PS3 controller
- [ ] Large AI model integration

---

## Update, Build & Deployment Guides

Detailed OTA update workflows, computer cross-compilation commands (`cargo-zigbuild`), on-device compilation (`RK3566`), and serial troubleshooting steps live in the dedicated developer guide:

| Guide | Description | Link |
| :--- | :--- | :--- |
| **OTA Update & Recovery** | Upgrade via Studio (`0.2.0+`) or terminal `update.py` (`< 0.2.0`) | [Update and deployment](docs/update-and-deployment.md#update-and-deployment) |
| **Cross-Compile on Computer** | Cross-build ARM64 binaries & Studio frontend on x86-64 Ubuntu / WSL 2 and rsync to robot | [Cross-compile on a computer](docs/update-and-deployment.md#cross-compile-on-a-computer) |
| **Build Directly on Robot** | Pull sources on RK3566 (with auto-swap setup) and build/deploy natively | [Build and deploy on the robot](docs/update-and-deployment.md#build-and-deploy-on-the-robot) |
| **Serial / Bus Troubleshooting** | Diagnose and recover from device status read failures | [Recover from a status read failure](docs/update-and-deployment.md#recover-from-a-device-status-read-failure) |

---

## License

- Core runtime source code in this repository is licensed under the [Apache-2.0 License](LICENSE).
- Submodule `extensions/wonderduck_studio` is licensed under AGPL-3.0, and WonderDuck 3D/CAD models in [wonderduck_hardware](https://github.com/Hiwonder/wonderduck_hardware) are licensed under CC BY-NC-SA 4.0.

## Acknowledgments

- [MicroDuck](https://github.com/pollen-robotics/microduck)
- [MjLab](https://github.com/mujocolab/mjlab)
- [MuJoCo](https://github.com/google-deepmind/mujoco)
- [BAM](https://github.com/Rhoban/bam)
