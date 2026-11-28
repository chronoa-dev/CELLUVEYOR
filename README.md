# CELLUVEYOR — Omnidirectional Modular Conveyor & Automated Sorting System

[![CI](https://img.shields.io/badge/CI-GitHub%20Actions-2088FF?logo=githubactions&logoColor=white)](.github/workflows/ci.yml)
[![MCU](https://img.shields.io/badge/STM32-F103C8T6%20(ARM%20Cortex--M3)-03234B?logo=stmicroelectronics&logoColor=white)](firmware/)
[![CAN](https://img.shields.io/badge/Fieldbus-CAN%202.0A%20%40%20500%20kbps-FF6F00)](docs/protocol-spec.md)
[![.NET](https://img.shields.io/badge/.NET-8.0%20Clean%20Architecture-512BD4?logo=dotnet&logoColor=white)](software/)
[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

> **Distributed 3-tier mechatronics platform** consisting of **10 modular hexagonal omnidirectional conveyor cells** (30 DC gearmotors with quadrature encoders, 11 STM32F103C8T6 microcontrollers networked over a 500 kbps CAN bus, and an overhead computer-vision + QR-sorting desktop HMI in C# .NET 8).

**[Watch Real Hardware Demo Video (YouTube)](https://youtu.be/qK8ft3x43Fk?si=hP8MCwcm6vaR8SDM)**

<p align="center">
  <img src="docs/assets/hardware_prototype.png" alt="CELLUVEYOR 10-Cell Hardware Prototype" width="46%" />
  &nbsp;&nbsp;
  <img src="docs/assets/hex_layout_2d.png" alt="CELLUVEYOR 2D Hexagonal Layout" width="38%" />
</p>

---

## System Architecture

```mermaid
flowchart LR
    subgraph PC["Tier 1: Host PC (.NET 8 Clean Architecture)"]
        CAM["Overhead Camera & QR Decoder"] --> CV["Box Pose & Cell Localization"]
        CV --> CORE["Dijkstra Planner & AUTO Sorting FSM"]
        HMI["WinForms HMI (AUTO / MANUAL / TEST)"] --> CORE
        CORE --> UART["16-Byte Framed UART + CRC-8/SMBUS"]
        HMI --> LOG["Thread-Safe Excel Telemetry Logger"]
    end

    subgraph MASTER["Tier 2: Central Coordinator (STM32F103C8T6)"]
        RX["USART1 RX Ring Buffer + Streaming Parser"] --> FSM["Non-Blocking Master FSM & Hex Corridor Planner"]
        FSM --> CANM["CAN1 500 kbps + ACK Timeout/Retry Queue"]
    end

    subgraph SLAVES["Tier 3: 10 x Hexagonal Cell Actuators (STM32F103C8T6)"]
        CANS["CAN1 Hardware ID Filter + Deferred ACK"] --> CTRL["3-Wheel Omni Kinematics & 3-Axis PID (100 Hz)"]
        CTRL --> PWM["TIM1 20 kHz PWM + 6 H-Bridge GPIOs"]
        PWM --> MOT["3 x DC Gearmotors (35:1) + 120° Omni-Wheels"]
        MOT --> ENC["TIM2 / TIM3 / TIM4 Quadrature Encoders (1540 CPR)"]
        ENC --> CTRL
    end

    UART -->|"115200 bps 8N1"| RX
    CANM <-->|"CAN 2.0A (IDs 0x501..0x505)"| CANS
```

---

## Key Engineering Highlights

- **Hardware-Decoupled Embedded C99 Architecture:** Application logic (`firmware/common/`, `firmware/master/App/`, `firmware/slave/App/`) is strictly separated from STM32 HAL bindings (`Core/`), enabling **100% host-compiled unit tests** under `-Wall -Wextra -Werror` alongside ARM Cortex-M3 cross-compilation.
- **Deterministic Non-Blocking Real-Time Firmware:**
  - **Master MCU (~10.1 KB Flash / 2.6 KB RAM):** Lock-free UART & CAN ISR ring buffers, CRC-8/SMBUS streaming frame parser with nested-SOF resynchronization, UART error auto-recovery (`ORE`/`FE`/`NE`), and an acknowledged CAN transaction queue with bounded timeout/retry and fault recovery.
  - **Slave MCU (~16.8 KB Flash / 2.5 KB RAM):** Deferred CAN ACK outside ISR context (zero ISR blocking), hardware CAN ID list filtering, silent **20 kHz TIM1 PWM**, wrap-safe 16-bit encoder delta polling (eliminating per-edge encoder IRQ storms), 3-wheel 120° inverse kinematics, and **independent 3-axis discrete PID** (feed-forward velocity + position with clamping anti-windup).
  - **Single-Source Multi-Node Builds:** Compile all 10 hexagonal cell binaries (`SLAVE_ID=1..10`) via one command (`make -C firmware/slave all-nodes`) with compile-time `_Static_assert` node ID validation.
- **Hexagonal Corridor Funneling:** In addition to commanding primary Dijkstra waypoints, the Master computes inward-pushing vectors on adjacent non-path cells so packages self-center during high-speed transitions.
- **Enterprise .NET 8 Clean Architecture (`software/`):**
  - `Celluveyor.Core` (`net8.0`): Zero-dependency domain models, Dijkstra path planner, bit-exact `UartFrameCodec`, and deterministic `AutoSortingEngine` verified by xUnit.
  - `Celluveyor.Infrastructure` (`net8.0-windows`): Leak-free computer vision pipeline (deterministic `IDisposable` GDI+/SkiaSharp lifecycle), universal USB-UART transport, external JSON calibration (`celluveyor.config.json`), and thread-safe EPPlus Excel logging.
  - `Celluveyor.Desktop` (`net8.0-windows`): Thin English WinForms HMI with live sorting counters, interactive 10-cell map, camera selection, and safe shutdown.

---

## Repository Structure

```text
CELLUVEYOR/
├── .github/workflows/ci.yml        # Automated CI: ARM-GCC builds, C tests, .NET build & xUnit
├── docs/                           # Engineering specifications & curated visuals
│   ├── architecture.md             # 3-tier architecture, state machines, and concurrency model
│   ├── protocol-spec.md            # Formal 16-byte UART (CRC-8) & CAN 2.0A binary protocol spec
│   ├── kinematics-and-control.md   # Hex grid math, 3-wheel omni kinematics, 3-axis discrete PID
│   └── hardware-pinout.md          # STM32F103C8T6 pinouts, clock tree, PWM & encoder budgets
├── firmware/
│   ├── common/                     # Shared UART & CAN protocol codecs (Master + Slave + Tests)
│   ├── master/                     # STM32F103C8T6 Master Coordinator + ARM-GCC Makefile
│   ├── slave/                      # STM32F103C8T6 Cell Controller (IDs 1..10) + ARM-GCC Makefile
│   └── tests/                      # Host-runnable C99 unit test suite (GCC)
├── software/
│   ├── Celluveyor.sln              # .NET 8 Solution
│   ├── src/Celluveyor.Core/        # Pure domain logic & protocol codec (net8.0)
│   ├── src/Celluveyor.Infrastructure/ # Vision, Serial, JSON Config, Excel Logger (net8.0-windows)
│   ├── src/Celluveyor.Desktop/     # WinForms Operator HMI (net8.0-windows)
│   └── tests/Celluveyor.Core.Tests/# xUnit automated tests (net8.0)
└── scripts/
    ├── build_firmware.ps1          # One-command build for Master, Slaves 1..10, and C tests
    └── flash_stm32.ps1             # ST-Link SWD flashing helper for Master or Slave #N
```

---

## Quickstart

### Prerequisites
- **Firmware:** `arm-none-eabi-gcc`, GNU `make`, host `gcc` (for C unit tests), and optionally `STM32_Programmer_CLI` for flashing via ST-Link.
- **Host Software:** [.NET 8 SDK](https://dotnet.microsoft.com/download/dotnet/8.0) (Windows required for WinForms/DirectShow desktop app; `Celluveyor.Core` and its tests build/run cross-platform on Linux/macOS/Windows).

### 1. Build STM32 Firmware & Run Host C Unit Tests
```bash
# Run host C unit test suite (UART CRC-8, CAN, Hex Grid, Omni Kinematics, PID, FSMs)
make -C firmware/tests test

# Cross-compile STM32 Master firmware
make -C firmware/master all

# Cross-compile a specific Slave node (ID 1..10) or all 10 nodes at once
make -C firmware/slave SLAVE_ID=1 all
make -C firmware/slave all-nodes
```
Or on Windows PowerShell:
```powershell
.\scripts\build_firmware.ps1 -AllSlaveNodes
.\scripts\flash_stm32.ps1 -Target master
.\scripts\flash_stm32.ps1 -Target slave -SlaveId 1
```

### 2. Build & Test the .NET 8 Host Software
```bash
# Build full solution (Windows)
dotnet build software/Celluveyor.sln -c Release

# Run xUnit core test suite (Windows / Linux / macOS)
dotnet test software/tests/Celluveyor.Core.Tests/Celluveyor.Core.Tests.csproj -c Release

# Launch the Desktop HMI (Windows)
dotnet run --project software/src/Celluveyor.Desktop/Celluveyor.Desktop.csproj -c Release
```

---

## Technical Documentation

- **[System Architecture & State Machines](docs/architecture.md)**
- **[UART & CAN Binary Protocol Specification](docs/protocol-spec.md)**
- **[Hexagonal Grid, Omni-Wheel Kinematics & PID Control](docs/kinematics-and-control.md)**
- **[STM32 Hardware Pinout & Timing Budget](docs/hardware-pinout.md)**

---

## License

Released under the [MIT License](LICENSE).
