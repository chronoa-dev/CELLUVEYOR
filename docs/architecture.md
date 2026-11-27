# System Architecture & State Machines

## 1. Layered Overview

CELLUVEYOR separates supervisory vision/planning, real-time fieldbus orchestration, and hard real-time motor control into three isolated compute tiers:

1. **Tier 1 — Supervisory Host (`software/`, C# .NET 8):**
   - `Celluveyor.Core`: Platform-independent domain models, Dijkstra shortest-path planner, CRC-8 UART frame codec, and the `AutoSortingEngine` state machine.
   - `Celluveyor.Infrastructure`: Hardware/IO adapters (`SerialPortTransport`, `CameraVisionPipeline`, `ExcelProductionLogger`, `JsonConfigRepository`).
   - `Celluveyor.Desktop`: Thin WinForms presentation layer displaying the interactive 10-cell map, camera preview, and live sorting telemetry.
2. **Tier 2 — Central Fieldbus Coordinator (`firmware/master/`, STM32F103C8T6):**
   - Decodes 16-byte UART commands from the PC through an ISR ring buffer and streaming `UartFrameParser`.
   - Expands compact 4-cell paths into full 10-cell motion plans (primary trajectory + inward funneling corridor) via `hex_grid.c`.
   - Dispatches acknowledged CAN 2.0A commands to all 10 Slave cells using a non-blocking TX queue with timeout/retry and fault recovery.
3. **Tier 3 — Cell Actuator Nodes (`firmware/slave/`, 10 × STM32F103C8T6):**
   - Each hexagonal cell runs identical firmware parameterized at build time with `-DSLAVE_NODE_ID=1..10`.
   - Converts planar heading/velocity commands into 3 omni-wheel speed setpoints and runs independent 100 Hz closed-loop PID controllers driving 20 kHz PWM H-bridges.

---

## 2. Master Coordinator Finite State Machine

```mermaid
stateDiagram-v2
    [*] --> REGISTERING : Boot / Init
    REGISTERING --> IDLE : All 10 Slaves ACK (0x502)
    REGISTERING --> FAULT : Node ACK retries exhausted
    IDLE --> EXECUTING_PATH : AUTO/MANUAL + valid Path[0..3]
    IDLE --> TEST : Mode == TEST & State == RUNNING
    EXECUTING_PATH --> IDLE : Box reaches dest_coord (Stop all 10 cells)
    EXECUTING_PATH --> IDLE : Host sends State == STOPPED
    TEST --> IDLE : Host sends State == STOPPED
    EXECUTING_PATH --> FAULT : CAN ACK timeout
    TEST --> FAULT : CAN ACK timeout
    FAULT --> REGISTERING : Auto-retry after 2000 ms
```

### Real-Time Concurrency Guarantees (Master & Slave)
- **Zero blocking calls inside ISRs:** `HAL_UART_RxCpltCallback` and `HAL_CAN_RxFifo0MsgPendingCallback` exclusively push incoming bytes/frames into power-of-two lock-free ring buffers.
- **Deferred CAN ACKs on Slaves:** Slaves queue outgoing `0x502` / `0x505` acknowledgements inside `slave_controller_on_can_rx()` and transmit them safely from `slave_controller_tick()` in main-loop context, preventing ISR priority-0 bus deadlocks.
- **Deterministic 100 Hz Control Tick:** Decoupled from the 20 kHz PWM carrier frequency via `HAL_GetTick()` scheduling (`SLAVE_CONTROL_PERIOD_MS = 10`).

---

## 3. Host Automated Sorting FSM (`AutoSortingEngine`)

```mermaid
stateDiagram-v2
    [*] --> WaitingForPackage
    WaitingForPackage --> RoutingPackage : Box in input cells [1..3] AND QR matches SortingRule
    RoutingPackage --> WaitingForPackage : DetectedCellId == ActiveDestinationCellId (Increment counter & clear QR)
    RoutingPackage --> WaitingForPackage : Operator clicks STOP (Reset session)
```

- Counters increment strictly upon arrival at `ActiveDestinationCellId`, preventing premature counts while the package is still in the intake zone or mid-transit.
- Consecutive packages of the same category are handled seamlessly because `Phase` returns to `WaitingForPackage` immediately after each delivery.
