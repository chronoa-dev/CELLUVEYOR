# Hexagonal Grid Topology, Omni-Wheel Kinematics & Control

## 1. Double-Width Hexagonal Coordinate System

The 10 hexagonal modules are arranged in 4 staggered rows (3–2–3–2 from intake to output):

| Cell ID | Logical `(X, Y)` | Calibrated Camera Center `(u, v)` px | Role in `AUTO` Mode |
| :---: | :---: | :---: | :--- |
| `[1]` | `(0, 0)` | `(100, 373)` | Intake zone |
| `[2]` | `(0, 2)` | `(198, 373)` | Intake zone |
| `[3]` | `(0, 4)` | `(303, 373)` | Intake zone |
| `[4]` | `(1, 1)` | `(149, 283)` | Transit |
| `[5]` | `(1, 3)` | `(254, 283)` | Transit |
| `[6]` | `(2, 0)` | `(99, 196)` | **Sort Outlet — Type 3** |
| `[7]` | `(2, 2)` | `(204, 196)` | Central hub (6 neighbors) |
| `[8]` | `(2, 4)` | `(309, 196)` | **Sort Outlet — Type 2** |
| `[9]` | `(3, 1)` | `(150, 111)` | **Sort Outlet — Type 1** |
| `[10]` | `(3, 3)` | `(250, 111)` | Manual routing outlet |

### Six-Direction Heading Mapping
Given two adjacent cells $(X_1, Y_1) \to (X_2, Y_2)$:

| $(\Delta X, \Delta Y)$ | Compass Direction | Heading $\theta$ |
| :---: | :--- | :---: |
| $(0, +2)$ | East | $0^\circ$ |
| $(+1, +1)$ | North-East | $+60^\circ$ |
| $(+1, -1)$ | North-West | $+120^\circ$ |
| $(0, -2)$ | West | $180^\circ$ |
| $(-1, +1)$ | South-East | $-60^\circ$ |
| $(-1, -1)$ | South-West | $-120^\circ$ |

### Funneling Corridor Strategy
Along any shortest path $[p_0, p_1, \dots, p_{k-1}]$:
- Cells $p_0 \dots p_{k-2}$ drive toward the next waypoint at `150 RPM`.
- The destination cell $p_{k-1}$ maintains the final segment heading at a reduced deceleration speed (`65 RPM`).
- Every non-path neighbor adjacent to $p_1 \dots p_{k-1}$ receives an inward-pointing vector back toward the corridor so packages that drift laterally are automatically recentered.

---

## 2. Three-Wheel 120° Omnidirectional Inverse Kinematics

Each hexagonal module contains 3 omni-wheels positioned symmetrically at $120^\circ$ intervals around a pitch circle of radius $R = 70\text{ mm}$ with wheel radius $r = 29\text{ mm}$ (58 mm omni-wheels).

### Pure Planar Translation (Zero Net Rotation)
For desired translation speed $v$ along heading $\theta$:

$$V_0 = v \sin\theta$$
$$V_1 = v \left(\frac{\sqrt{3}}{2}\cos\theta - \frac{1}{2}\sin\theta\right) = v\sin(\theta + 120^\circ)$$
$$V_2 = v \left(-\frac{\sqrt{3}}{2}\cos\theta - \frac{1}{2}\sin\theta\right) = v\sin(\theta + 240^\circ)$$

Notice the torque balance invariant:
$$V_0 + V_1 + V_2 = 0 \implies \omega_{\text{package}} = 0$$

### Pure In-Place Rotation
Driving all 3 omni-wheels identically by angle $\phi_{\text{wheel}}$ rotates a centered package by $\phi_{\text{pkg}}$:

$$\phi_{\text{wheel}} = \frac{R}{r} \cdot \phi_{\text{pkg}} = \frac{70}{29} \cdot \phi_{\text{pkg}} \approx 2.4138 \cdot \phi_{\text{pkg}}$$

---

## 3. Closed-Loop 3-Axis Discrete PID Control

Each Slave runs **three independent PID instances** for velocity control and **three independent PID instances** for position control at a deterministic $100\text{ Hz}$ tick ($\Delta t = 0.01\text{ s}$):

- **Quadrature Resolution:** $11\text{ PPR} \times 4\text{ (TI12 quadrature)} \times 35\text{ (gearbox)} = \mathbf{1540\text{ counts/rev}}$.
- **Measured Wheel Speed:**
  $$\text{RPM}_i = \frac{\Delta \text{cnt}_i \cdot 60}{1540 \cdot \Delta t}$$
- **Velocity Control Law (Feed-Forward + Clamped PID):**
  $$u_i[k] = \operatorname{clamp}\!\left(\frac{V_{i,\text{ref}}}{V_{\max}} + K_p e_i[k] + K_i I_i[k] + K_d \frac{e_i[k] - e_i[k-1]}{\Delta t},\; -1.0,\; +1.0\right)$$
- **Anti-Windup & Bumpless Reset:** Integrators are symmetrically clamped, derivative kick is suppressed on the first tick after `pid_reset()`, and all 3 axes reset cleanly upon stop or mode changes.
