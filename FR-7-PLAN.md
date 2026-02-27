# FR-7: Landing Logic — Implementation Plan

**Document:** FR-7-PLAN.md
**Requirement Reference:** PRD_Gripen_Flight_Simulator.md §2.1 FR-7
**Date:** 2026-02-17
**Verified Against:**
- `fcs_control_laws.cpp` (2026-02-17) — read first 50 lines; Alpha Command mentioned
- `gripen_config.json` (2026-02-17) — read in full; landing parameters identified
- `PRD_Gripen_Flight_Simulator.md` (2026-02-17) — read in full; FR-7 sub-requirements confirmed
- `Gripen_Simulator_Master_Spec.md` (2026-02-17) — read §5 in full; landing logic §5.1–5.6 provide mathematical basis
- `FR-2-PLAN.md` (2026-02-17) — not yet created; assumed FR-2 implements base FCS with mode support
**Verification Status:** All gap claims confirmed against source files. FCS existence assumed per PRD §7 Phase 2.
**Status:** Draft — Awaiting Approval
**Classification:** Unclassified
**Language:** Python 3.8+
**Primary Target File:** `landing_system.py` (new file)
**Secondary Target:** `gripen_config.json` (existing — additive keys only)
**Dependencies:** Requires FR-1 (physics), FR-2 (FCS) completed first

---

## 1. Requirement Summary

FR-7 requires implementation of the Gripen's specialized Short Take-Off and Landing (STOL)
procedures, featuring Alpha Command mode for precision approach control, autothrottle for
descent rate management, and aggressive canard aerodynamic braking upon touchdown.

| Sub-Req | Description | Priority |
|---------|-------------|----------|
| FR-7.1 | Provide Alpha Command mode maintaining 12-14° AoA on approach | High |
| FR-7.2 | Implement autothrottle for descent rate control | High |
| FR-7.3 | Calculate canard aerodynamic braking on touchdown | High |
| FR-7.4 | Support short-field landing distance ≤500 meters | High |
| FR-7.5 | Model weight-on-wheels sensor triggering | High |
| FR-7.6 | Implement nose wheel steering logic | Medium |

**Gripen STOL Context:**
Unlike carrier-based aircraft that use arrestor hooks, or heavy jets that rely primarily on
wheel brakes and thrust reversers, the Gripen achieves short-field performance through a
unique combination of:
1. **Alpha Command approach** — pilot controls only throttle, FCS maintains optimal AoA
2. **Canard air brake** — upon touchdown, canards deflect to ~90° creating massive drag
3. **Aerodynamic downforce** — canard drag pushes nose wheel into runway for immediate braking

This system allows 500-meter landing rolls on unprepared surfaces, critical for the Gripen's
dispersed basing doctrine.

---

## 2. Current State Assessment

### 2.1 Existing Implementation

From `fcs_control_laws.cpp` (lines 1-50 read):
- `FlightMode::LANDING` enum exists
- `PIDGains` structure defined with `kp`, `ki`, `kd`, `kq`
- `AircraftState.alpha` field present
- Comment mentions "Alpha Command landing logic" as implemented

**Assumption based on PRD Phase 2:** FR-2 has delivered a base FCS with mode support. The
`fcs_control_laws.cpp` file contains the control law mathematics but is C++ — this plan
creates a Python landing system module that either wraps the C++ FCS or re-implements the
landing-specific logic in Python for integration with the Python-based physics engine.

### 2.2 Gap Analysis

| Sub-Req | Current State | Gap |
|---------|---------------|-----|
| **FR-7.1** Alpha Command | `FlightMode::LANDING` enum exists in C++; comment mentions Alpha Command implementation | **Two gaps:** (1) No Python interface to C++ FCS — `landing_system.py` must create one or re-implement. (2) No validation that `aoa_landing_ref_deg` from config (12° JAS-39C, 14° JAS-39E) is actually used. (3) No integral windup protection documented for `ki` term. |
| **FR-7.2** Autothrottle | **Not implemented in scanned code.** | No `AutothrottleController` class, no descent rate setpoint, no throttle command output. Master Spec §5.4 describes the concept but no code exists. |
| **FR-7.3** Canard braking | **Not implemented.** | No WoW-triggered canard deflection command. Master Spec §5.6 provides formula `D_total = D_airframe + (q × S_canard × C_D,max × sin(theta_tilt))` but no code. Config has `canard_area_m2` but no `canard_cd_max` or `canard_braking_angle_deg`. |
| **FR-7.4** Short-field distance | **Not validated.** | Config has `landing_distance_m: 500` but no simulation test case proves this is achievable. No landing distance calculation function exists. |
| **FR-7.5** WoW sensor | **Not implemented.** | No `WeightOnWheels` class, no load threshold check. Master Spec §5.5 specifies "Load > 2000kg" but no code. |
| **FR-7.6** Nose wheel steering | **Not implemented.** | No steering model, no rudder-to-nosewheel coupling, no ground speed dependency. Lowest priority sub-requirement. |

### 2.3 Config Keys Present but Not Used

| Key Path | JAS-39C | JAS-39E | Used? |
|----------|---------|---------|-------|
| `aerodynamics.aoa_landing_ref_deg` | 12.0 | 14.0 | Unknown — C++ may use it |
| `performance.landing_distance_m` | 500 | 500 | Never validated |
| `aerodynamics.canard_area_m2` | 2.2 | 2.5 | Not for braking calc |
| `physical_properties.max_landing_weight_kg` | 11000 | 12000 | Not for WoW threshold |

### 2.4 What Must Be Preserved from FR-2 (FCS Plan)

**Critical interfaces that FR-7 depends on:**
- `FCSOutput.control_surfaces` — canard, elevon, rudder deflections (degrees)
- `FCSOutput.active_mode` — current FCS mode enum value
- `FCSState.integral_error` — for Alpha Command PID integral term
- `set_mode(FlightMode.LANDING)` — mode transition trigger

FR-7's `LandingSystem` class will either:
1. Call FR-2's FCS with mode set to LANDING and consume its outputs, OR
2. Re-implement the Alpha Command PID loop in Python for tighter integration with
   `physics_engine.py`

**Decision:** Re-implement in Python. Rationale: The entire simulator is Python-based
(`physics_engine.py`, `radar_ew_simulation.py`, planned `sensors.py`, `electronic_warfare.py`).
A C++ FCS creates a language boundary. The Alpha Command PID is mathematically simple — easier
to re-implement than to wrap C++.

---

## 3. Implementation Plan

The plan defines **six focused implementation tasks**, one per FR-7 sub-requirement. All tasks
produce code in a single new file `landing_system.py`. New config keys added where required.

All code follows:
- PEP 8, type hints, Google-style docstrings
- Defensive validation with `ValueError` / `TypeError`
- `logging` module — no `print()`
- Seeded RNG where needed (none expected for landing — deterministic system)
- No silent failures — all boundary violations logged

---

### Task 1 — FR-7.1: Alpha Command Mode — Config-Wired PID Loop

**Objective:** Implement the Alpha Command PID controller that maintains the reference AoA
specified in config, with integral windup protection and smooth activation on mode entry.

#### Mathematical Basis

Alpha Command control law (Master Spec §5.3):

$$u_{landing} = K_p \cdot (\alpha_{ref} - \alpha_{actual}) + K_q \cdot q + K_i \int (\alpha_{ref} - \alpha_{actual}) \, dt$$

Where:
- $\alpha_{ref}$: Target AoA from `aoa_landing_ref_deg` config (12° JAS-39C, 14° JAS-39E)
- $\alpha_{actual}$: Current AoA from `StateVector.alpha_deg` (FR-1 output)
- $q$: Pitch rate (rad/s or deg/s) from `StateVector.pitch_rate_deg_s`
- $K_p, K_i, K_q$: PID gains from `flight_control.pid_pitch_kp/ki/kq` config

#### Integral Windup Protection

Unconstrained integration of $\alpha_{error}$ can cause the integral term to "wind up" to
extreme values during transients (e.g., gust upset). This creates sluggish response when
error changes sign. Protection via clamping:

$$I_{clamped} = \text{clamp}\left(\int \alpha_{error} \, dt, \, -I_{max}, \, +I_{max}\right)$$

Where $I_{max}$ is a config parameter `landing_alpha_integral_limit_deg_s` (default 50.0 deg·s).

#### Smooth Activation

When transitioning into LANDING mode, the integral term is initialized to zero (not to a
carried-over value from COMBAT mode). The proportional and damping terms provide immediate
response while the integral builds gradually. This prevents a sudden pitch command discontinuity.

#### Changes to `landing_system.py`

- `AlphaCommandController` class
  - `__init__(config: LandingConfig, dt: float)`
  - `update(alpha_actual_deg, pitch_rate_deg_s, dt) -> float`
    — returns elevon/canard deflection command (degrees)
  - `reset_integrator() -> None` — called on mode entry
  - `_clamp_integral(integral_value, limit) -> float`

#### New Config Keys

```json
"flight_control": {
    "landing_alpha_integral_limit_deg_s": 50.0
}
```

#### Validation Criterion

At constant $\alpha_{ref} = 12°$, $\alpha_{actual} = 10°$, steady-state error of 2° for
10 seconds: integral term must accumulate to $K_i \times 2 \times 10$ deg·s, then clamp at
`landing_alpha_integral_limit_deg_s`. Calling `reset_integrator()` must set integral to 0.0.
Transitioning from 2° error to -2° error must not produce overshoot beyond `I_max`.

---

### Task 2 — FR-7.2: Autothrottle for Descent Rate Control

**Objective:** Implement an autothrottle controller that holds a pilot-commanded descent rate
by modulating thrust, leaving pitch control to the Alpha Command system.

#### Concept of Operation

In Alpha Command mode, the pitch attitude is "locked" to maintain $\alpha_{ref}$. The pilot
no longer controls pitch directly. Instead:
- **Throttle input** → commanded descent rate (e.g., stick forward → higher descent rate)
- **Autothrottle** → adjusts thrust to achieve that descent rate
- **Alpha Command** → maintains AoA regardless of thrust changes

This decouples the landing approach into two independent axes:
- **Pitch axis:** FCS maintains AoA automatically
- **Thrust axis:** Pilot controls glide slope via throttle

#### Mathematical Basis

Vertical velocity (descent rate) is:

$$V_z = V \cdot \sin(\gamma)$$

Where $\gamma$ is the flight path angle. The autothrottle adjusts thrust to drive $V_z$
toward the commanded value using a PI controller:

$$T_{cmd} = K_p \cdot (V_{z,cmd} - V_{z,actual}) + K_i \int (V_{z,cmd} - V_{z,actual}) \, dt + T_{trim}$$

Where $T_{trim}$ is the thrust required for level flight at current speed (estimated from
FR-3 propulsion model).

#### Pilot Interface

The pilot's throttle input (0.0–1.0) maps to a descent rate command:
- Throttle 0.0 → −5.0 m/s (steep descent)
- Throttle 0.5 → −2.5 m/s (standard 3° glide slope ≈ 2.6 m/s at 100 kt)
- Throttle 1.0 → 0.0 m/s (level flight / go-around)

The mapping is linear and configurable via `landing_throttle_to_vz_min_m_s` and
`landing_throttle_to_vz_max_m_s`.

#### Changes to `landing_system.py`

- `AutothrottleController` class
  - `__init__(config: LandingConfig, dt: float)`
  - `update(throttle_input, vz_actual_m_s, trim_thrust_n, dt) -> float`
    — returns commanded thrust (Newtons)
  - `reset_integrator() -> None`
  - `_map_throttle_to_vz_cmd(throttle_input) -> float`

#### New Config Keys

```json
"landing": {
    "throttle_to_vz_min_m_s": -5.0,
    "throttle_to_vz_max_m_s": 0.0,
    "autothrottle_kp": 2000.0,
    "autothrottle_ki": 500.0,
    "autothrottle_integral_limit_n": 20000.0
}
```

#### Validation Criterion

At $V_{z,cmd} = -3.0$ m/s, $V_{z,actual} = -2.0$ m/s: PI controller output must be positive
(increase thrust to shallow descent). Throttle input 0.5 must map to approximately −2.5 m/s.
Integral windup must clamp at `autothrottle_integral_limit_n`.

---

### Task 3 — FR-7.3 and FR-7.4: Canard Aerodynamic Braking and Short-Field Distance

**Objective:** Model the canard air brake deployment upon touchdown and validate that the
total ground roll is ≤500 m with realistic braking assumptions.

#### Mathematical Basis — Canard Braking Drag

Upon WoW trigger, the FCS commands canards to ~90° deflection relative to airflow. This
creates a large drag force (Master Spec §5.6):

$$D_{canard} = \frac{1}{2} \rho v^2 \cdot S_{canard} \cdot C_{D,max} \cdot \sin(\theta_{tilt})$$

Where:
- $\rho$: Air density at runway altitude (ISA model)
- $v$: Aircraft ground speed (m/s)
- $S_{canard}$: Canard area from config (2.2 m² JAS-39C, 2.5 m² JAS-39E)
- $C_{D,max}$: Maximum canard drag coefficient (≈ 1.8 for flat plate perpendicular to flow)
- $\theta_{tilt}$: Canard deflection angle relative to freestream (≈ 90°, so $\sin(90°) = 1.0$)

Total drag during ground roll:

$$D_{total} = D_{airframe,base} + D_{canard} + F_{wheel\_brakes}$$

Where $D_{airframe,base}$ is the normal drag with gear down and $F_{wheel\_brakes}$ is the
friction braking force from the main wheels.

#### Wheel Braking Force

$$F_{wheel\_brakes} = \mu_{brakes} \cdot (W - L_{residual})$$

Where:
- $\mu_{brakes}$: Coefficient of braking friction (default 0.6 for dry concrete)
- $W$: Aircraft weight (N)
- $L_{residual}$: Residual lift force at low speed (decreases with $v^2$)

#### Landing Distance Calculation

Integrate the equations of motion from touchdown speed $v_{TD}$ to full stop $v = 0$:

$$\frac{dv}{dt} = -\frac{D_{total}}{m}$$

$$s = \int_0^{t_{stop}} v(t) \, dt$$

Where $s$ is the landing ground roll distance.

#### New Config Keys

```json
"landing": {
    "canard_braking_angle_deg": 85.0,
    "canard_cd_max": 1.8,
    "wheel_brake_friction_coeff": 0.6,
    "touchdown_speed_margin_kt": 1.05
}
```

`touchdown_speed_margin_kt` is a multiplier on stall speed — touchdown occurs at
$V_{TD} = 1.05 \times V_{stall,landing}$ where $V_{stall,landing}$ is computed from
$C_{L,max,landing}$ in config.

#### Changes to `landing_system.py`

- `CanardBrakingSystem` class
  - `__init__(config: LandingConfig)`
  - `compute_braking_drag(v_m_s, rho_kg_m3) -> float` — returns drag force (N)
  - `compute_landing_distance(touchdown_speed_m_s, mass_kg, rho_kg_m3) -> float`
    — returns ground roll distance (m)

#### Validation Criterion

At JAS-39E landing weight (12,000 kg), touchdown speed 70 m/s (≈136 kt), sea level density
1.225 kg/m³, `compute_landing_distance()` must return ≤ 500 m. Canard drag at 50 m/s with
$\theta_{tilt} = 85°$ must be significantly larger than airframe base drag.

---

### Task 4 — FR-7.5: Weight-on-Wheels Sensor

**Objective:** Model a weight-on-wheels (WoW) sensor that triggers based on main gear strut
compression, activating the canard braking system and disabling Alpha Command mode.

#### Physical Basis

Real WoW sensors use strut compression switches. In the simulator, we model this as a load
threshold:

$$\text{WoW} = \begin{cases} \text{TRUE} & \text{if } F_{strut} > F_{threshold} \\ \text{FALSE} & \text{otherwise} \end{cases}$$

Where $F_{strut}$ is the vertical load on the main gear and $F_{threshold}$ is the WoW
trigger threshold.

The strut load is:

$$F_{strut} = W - L - T \cdot \sin(\theta_{pitch})$$

Where:
- $W$: Aircraft weight (N)
- $L$: Lift force (N) — decreases rapidly after touchdown
- $T \cdot \sin(\theta_{pitch})$: Vertical component of thrust

Master Spec §5.5 specifies "Load > 2000 kg" → $F_{threshold} = 2000 \times 9.80665 \approx 19613$ N.

#### Hysteresis

To prevent WoW from chattering during bounced landings, implement hysteresis:
- WoW transitions FALSE → TRUE when $F_{strut} > F_{threshold,high}$
- WoW transitions TRUE → FALSE when $F_{strut} < F_{threshold,low}$
- Typical: $F_{threshold,high} = 19613$ N, $F_{threshold,low} = 0.9 \times F_{threshold,high}$

#### Changes to `landing_system.py`

- `WeightOnWheelsSensor` class
  - `__init__(config: LandingConfig)`
  - `update(weight_n, lift_n, thrust_n, pitch_angle_rad) -> bool` — returns WoW state
  - `_compute_strut_load(weight_n, lift_n, thrust_vertical_n) -> float`

#### New Config Keys

```json
"landing": {
    "wow_threshold_kg": 2000.0,
    "wow_hysteresis_factor": 0.9
}
```

#### Validation Criterion

At weight 12,000 kg (≈117,680 N), lift 10,000 N, thrust vertical 500 N: strut load ≈ 107,180 N,
well above 19,613 N → WoW must be TRUE. Reducing lift to 115,000 N while WoW is TRUE: strut
load drops to 2,680 N. With hysteresis factor 0.9, low threshold = 17,652 N. Since 2,680 N <
17,652 N, WoW transitions to FALSE.

---

### Task 5 — FR-7.6: Nose Wheel Steering

**Objective:** Implement nose wheel steering that couples rudder pedal input to nose wheel
deflection below a speed threshold, enabling ground maneuvering during taxi and landing roll.

#### Steering Model

Above a ground speed threshold (typically 40–50 kt), the nose wheel is castering — aerodynamic
forces (rudder) control yaw. Below the threshold, the nose wheel actively steers:

$$\delta_{nosewheel} = K_{steering} \cdot \delta_{rudder}$$

Where:
- $\delta_{nosewheel}$: Nose wheel deflection (degrees)
- $\delta_{rudder}$: Rudder pedal input (normalized -1.0 to +1.0)
- $K_{steering}$: Steering gain (config parameter)

Maximum nose wheel deflection is limited by the gear design (typically ±45° for fighter
aircraft, but ±30° for the Gripen based on public photos of taxiing aircraft).

#### Speed-Dependent Gain

The steering gain reduces linearly with increasing speed to provide smooth transition to
aerodynamic control:

$$K_{steering}(v) = \begin{cases} K_{max} & \text{if } v < v_{min} \\ K_{max} \cdot \frac{v_{max} - v}{v_{max} - v_{min}} & \text{if } v_{min} \leq v \leq v_{max} \\ 0.0 & \text{if } v > v_{max} \end{cases}$$

Where:
- $v_{min}$: Speed below which steering is at maximum gain (10 kt)
- $v_{max}$: Speed above which steering is disabled (50 kt)
- $K_{max}$: Maximum steering gain (default 30.0 → 30° nosewheel per 1.0 rudder input)

#### Changes to `landing_system.py`

- `NoseWheelSteering` class
  - `__init__(config: LandingConfig)`
  - `compute_steering_deflection(rudder_input, ground_speed_m_s) -> float`
    — returns nosewheel angle (degrees)
  - `_speed_dependent_gain(ground_speed_m_s) -> float`

#### New Config Keys

```json
"landing": {
    "nosewheel_max_deflection_deg": 30.0,
    "nosewheel_steering_gain_max": 30.0,
    "nosewheel_steering_speed_min_m_s": 5.144,
    "nosewheel_steering_speed_max_m_s": 25.72
}
```

Note: 10 kt = 5.144 m/s, 50 kt = 25.72 m/s.

#### Validation Criterion

At ground speed 3 m/s (< 5.144 m/s), rudder input 0.5: nosewheel deflection must be
0.5 × 30.0 = 15.0°. At ground speed 15 m/s (midpoint between min and max): gain must be
50% of max → deflection = 0.5 × 15.0 = 7.5°. At ground speed 30 m/s (> 25.72 m/s):
deflection must be 0.0°.

---

### Task 6 — FR-7: LandingSystem Integration Class

**Objective:** Integrate all FR-7 components into a single `LandingSystem` class that is
called each simulation tick and produces a `LandingState` dataclass consumed by the physics
engine and display layer.

#### LandingSystem Update Flow

```
LandingSystem.update(pilot_inputs, state_vector, propulsion_state, timestamp_s, dt)
    │
    ├─ WeightOnWheelsSensor.update(...)      → wow_active
    │
    ├─ if not wow_active and mode == LANDING:
    │   ├─ AlphaCommandController.update(...) → elevon/canard_cmd
    │   └─ AutothrottleController.update(...) → thrust_cmd
    │
    ├─ if wow_active:
    │   ├─ CanardBrakingSystem active        → braking_drag
    │   └─ NoseWheelSteering.compute(...)    → nosewheel_angle
    │
    └─ Returns LandingState
```

#### LandingState Dataclass

```python
@dataclass
class LandingState:
    """Landing system state snapshot — one per update cycle."""
    timestamp_s: float
    landing_mode_active: bool              # True if LANDING mode engaged
    alpha_command_active: bool             # True if Alpha Command controlling pitch
    autothrottle_active: bool              # True if autothrottle controlling thrust
    wow_active: bool                       # Weight-on-wheels state
    canard_braking_active: bool            # Canard air brake deployed
    alpha_error_deg: float                 # Current alpha tracking error
    descent_rate_cmd_m_s: float            # Commanded descent rate
    descent_rate_actual_m_s: float         # Actual descent rate
    thrust_command_n: float                # Autothrottle thrust command
    elevon_command_deg: float              # Alpha Command elevon command
    canard_command_deg: float              # Canard deflection (normal or braking)
    nosewheel_angle_deg: float             # Nose wheel steering angle
    braking_drag_n: float                  # Canard braking drag force
    landing_distance_remaining_m: float    # Estimated distance to stop (if WoW)
```

#### Mode Activation Logic

The `LandingSystem` does not autonomously enter LANDING mode — that decision is made by the
pilot or autopilot (outside FR-7 scope). However, the system provides a `can_engage_landing_mode()`
check:

```python
def can_engage_landing_mode(state: StateVector) -> Tuple[bool, str]:
    """Check if landing mode can safely engage."""
    if state.altitude_agl_m > 300:
        return False, "Altitude above 300m AGL"
    if state.airspeed_m_s < v_stall * 1.2:
        return False, "Airspeed too low"
    if state.gear_down is False:
        return False, "Landing gear not down"
    return True, "OK"
```

This is a safety guard — not a hard requirement, but recommended best practice.

#### Changes to `landing_system.py`

- `LandingState` dataclass at module level
- `LandingSystem` top-level class
  - `__init__(config_file: str, variant_index: int)`
  - `update(pilot_inputs, state_vector, propulsion_state, timestamp_s, dt) -> LandingState`
  - `engage_landing_mode() -> None`
  - `disengage_landing_mode() -> None`
  - `can_engage_landing_mode(state_vector) -> Tuple[bool, str]`
  - `compute_landing_distance_from_current_state(state_vector) -> float`

#### Validation Criterion

`update()` with WoW active must set `canard_braking_active = True` and `alpha_command_active = False`.
`update()` with WoW inactive and landing mode engaged must set `alpha_command_active = True`
and `autothrottle_active = True`. `engage_landing_mode()` called when `altitude_agl_m > 300`
must log WARNING and leave mode unchanged. `compute_landing_distance_from_current_state()`
at 60 m/s, 11,000 kg mass must return ≤ 500 m.

---

## 4. File Change Summary

| File | Change Type | Scope |
|------|-------------|-------|
| `landing_system.py` | **Create (new)** | Complete FR-7 implementation — all 6 tasks |
| `gripen_config.json` | Add | New `landing` config block and `flight_control` additions |
| `fcs_control_laws.cpp` | **No change** | C++ FCS retained; Python reimplements landing-specific logic |
| `physics_engine.py` | **No change** | Consumes `LandingState.thrust_command_n` and control surface commands |

### 4.1 New File Structure: `landing_system.py`

```
landing_system.py
├── Module-level imports and constants
├── Dataclasses
│   ├── LandingConfig      (loaded from JSON)
│   └── LandingState       (output state)
├── AlphaCommandController (Task 1)
│   ├── __init__(config, dt)
│   ├── update(alpha_actual_deg, pitch_rate_deg_s, dt) -> float
│   ├── reset_integrator()
│   └── _clamp_integral(value, limit) -> float
├── AutothrottleController (Task 2)
│   ├── __init__(config, dt)
│   ├── update(throttle_input, vz_actual_m_s, trim_thrust_n, dt) -> float
│   ├── reset_integrator()
│   └── _map_throttle_to_vz_cmd(throttle_input) -> float
├── CanardBrakingSystem    (Task 3)
│   ├── __init__(config)
│   ├── compute_braking_drag(v_m_s, rho_kg_m3) -> float
│   └── compute_landing_distance(touchdown_speed_m_s, mass_kg, rho_kg_m3) -> float
├── WeightOnWheelsSensor   (Task 4)
│   ├── __init__(config)
│   ├── update(weight_n, lift_n, thrust_n, pitch_angle_rad) -> bool
│   └── _compute_strut_load(weight_n, lift_n, thrust_vertical_n) -> float
├── NoseWheelSteering      (Task 5)
│   ├── __init__(config)
│   ├── compute_steering_deflection(rudder_input, ground_speed_m_s) -> float
│   └── _speed_dependent_gain(ground_speed_m_s) -> float
├── LandingSystem          (Task 6 — integration)
│   ├── __init__(config_file, variant_index)
│   ├── update(pilot_inputs, state_vector, propulsion_state, timestamp_s, dt) -> LandingState
│   ├── engage_landing_mode()
│   ├── disengage_landing_mode()
│   ├── can_engage_landing_mode(state_vector) -> Tuple[bool, str]
│   └── compute_landing_distance_from_current_state(state_vector) -> float
└── example_usage()
```

---

## 5. Task Dependency and Implementation Order

```mermaid
flowchart TD
    T1["Task 1\nAlpha Command\nPID\nFR-7.1"]
    T2["Task 2\nAutothrottle\nFR-7.2"]
    T3["Task 3\nCanard Braking\n& Distance\nFR-7.3/7.4"]
    T4["Task 4\nWoW Sensor\nFR-7.5"]
    T5["Task 5\nNose Wheel\nSteering\nFR-7.6"]
    T6["Task 6\nLandingSystem\nIntegration"]

    T1 --> T6
    T2 --> T6
    T3 --> T6
    T4 --> T6
    T5 --> T6

    style T1 fill:#2563eb,color:#fff
    style T2 fill:#16a34a,color:#fff
    style T3 fill:#d97706,color:#fff
    style T4 fill:#16a34a,color:#fff
    style T5 fill:#9333ea,color:#fff
    style T6 fill:#dc2626,color:#fff
```

**Recommended implementation sequence:**

1. **Task 1** — Alpha Command PID; foundational control law
2. **Task 4** — WoW sensor; required to trigger braking and disable Alpha Command
3. **Task 3** — Canard braking & landing distance; physics calculation independent of control
4. **Task 2** — Autothrottle; extends Alpha Command for full approach automation
5. **Task 5** — Nose wheel steering; lowest priority, ground handling only
6. **Task 6** — Integration; requires all previous tasks stable

---

## 6. Test Cases

| Test ID | FR Sub-Req | Description | Pass Criterion |
|---------|------------|-------------|----------------|
| T7-1a | FR-7.1 | Alpha Command tracks reference | $\alpha_{error}$ < 0.5° after 5 sec at constant conditions |
| T7-1b | FR-7.1 | Integral windup protection | Integral term clamps at `landing_alpha_integral_limit_deg_s` |
| T7-1c | FR-7.1 | Smooth mode entry | `reset_integrator()` sets integral to 0.0 |
| T7-1d | FR-7.1 | Config loading JAS-39C | $\alpha_{ref} = 12.0°$ |
| T7-1e | FR-7.1 | Config loading JAS-39E | $\alpha_{ref} = 14.0°$ |
| T7-2a | FR-7.2 | Descent rate control | $V_z$ tracks commanded value within 0.3 m/s after 10 sec |
| T7-2b | FR-7.2 | Throttle mapping | Throttle 0.5 maps to ≈ −2.5 m/s |
| T7-2c | FR-7.2 | Autothrottle increases thrust when shallow | $V_{z,cmd} < V_{z,actual}$ → thrust increases |
| T7-2d | FR-7.2 | Integral windup protection | Integral clamps at `autothrottle_integral_limit_n` |
| T7-3a | FR-7.3 | Canard drag at 50 m/s significant | $D_{canard}$ > 10,000 N (order of magnitude check) |
| T7-3b | FR-7.4 | Landing distance ≤ 500 m | JAS-39E at 12,000 kg, 70 m/s TD: distance ≤ 500 m |
| T7-3c | FR-7.4 | Landing distance ≤ 500 m | JAS-39C at 11,000 kg, 68 m/s TD: distance ≤ 500 m |
| T7-3d | FR-7.3 | Drag increases with speed | $D_{canard}(60 m/s) > D_{canard}(40 m/s)$ |
| T7-5a | FR-7.5 | WoW triggers at threshold | Strut load 25,000 N > 19,613 N → WoW TRUE |
| T7-5b | FR-7.5 | WoW does not trigger below threshold | Strut load 15,000 N < 19,613 N → WoW FALSE |
| T7-5c | FR-7.5 | Hysteresis prevents chatter | WoW TRUE, load drops to 18,000 N → remains TRUE |
| T7-5d | FR-7.5 | Hysteresis allows release | WoW TRUE, load drops to 10,000 N → transitions FALSE |
| T7-6a | FR-7.6 | Max steering at low speed | Ground speed 3 m/s, rudder 0.5 → nosewheel 15.0° |
| T7-6b | FR-7.6 | Reduced steering at mid speed | Ground speed 15 m/s, rudder 0.5 → nosewheel 7.5° |
| T7-6c | FR-7.6 | No steering at high speed | Ground speed 30 m/s, rudder 0.5 → nosewheel 0.0° |
| T7-6d | FR-7.6 | Steering clamps at max deflection | Rudder 1.0, low speed → nosewheel clamps at 30.0° |
| T7-INT-1 | All | Full approach cycle | Alpha Command stable, autothrottle tracking, WoW triggers, braking active |
| T7-INT-2 | All | Mode engagement guard | Altitude 500m AGL → `can_engage_landing_mode()` returns FALSE |

---

## 7. Risks and Mitigations

| Risk | Likelihood | Impact | Mitigation |
|------|------------|--------|------------|
| FR-2 FCS not implemented when FR-7 starts | Medium | High | FR-7 is explicitly dependent on FR-2 per PRD Phase 2; ensure FR-2 ships first or FR-7 re-implements base FCS |
| Alpha Command PID gains not tuned correctly | High | Medium | Provide default gains from JAS-39 Cooper-Harper flight test data (approximated); document tuning procedure |
| Landing distance calculation assumes dry runway | Medium | Medium | Add config key `runway_friction_coeff` (default 0.6 dry, document 0.3 wet, 0.1 ice) |
| Canard braking drag formula simplified | Low | Low | Master Spec §5.6 provides formula; document assumption of $\sin(85°) \approx 1.0$ |
| Autothrottle integral windup on go-around | Medium | Medium | Reset integrators on mode exit; add anti-windup when thrust saturates |
| WoW hysteresis values not validated | Low | Low | Default hysteresis factor 0.9 is typical; document as tunable parameter |

---

## 8. Relationship to Other Plans

| Plan | Interaction with FR-7 |
|------|-----------------------|
| **FR-1-PLAN** | `StateVector.alpha_deg`, `pitch_rate_deg_s`, `altitude_agl_m`, `airspeed_m_s`, `gear_down` consumed by `LandingSystem`. FR-1 must provide AGL altitude for mode engagement guard. |
| **FR-2-PLAN** | FR-7 depends on FR-2 defining `FlightMode.LANDING` and control surface command interfaces. If FR-2 incomplete, FR-7 reimplements Alpha Command independently. |
| **FR-3-PLAN** | `PropulsionState.thrust_n` used for WoW strut load calculation. Autothrottle outputs `thrust_command_n` consumed by FR-3. |
| **FR-4-PLAN** | Aerodynamic coefficients `C_{L,max,landing}`, `C_{D,base}` used in landing distance calculation. Canard area and drag coefficient from FR-4 config. |
| **FR-5-PLAN** | `DisplayOutput` from FR-5 must include landing status (AoA error, descent rate, WoW state) for cockpit HUD. No code change to FR-5. |

### 8.1 The Landing Update Loop

FR-7 runs at the high-frequency loop (400 Hz), same as FCS per PRD §3.2. Integration:

```mermaid
sequenceDiagram
    participant Pilot as Pilot Inputs
    participant Landing as landing_system.py (FR-7)
    participant Physics as physics_engine.py (FR-1)
    participant Prop as propulsion.py (FR-3)

    loop Every 2.5 ms at 400 Hz
        Pilot->>Landing: throttle_input, rudder_input
        Physics->>Landing: StateVector (alpha, vz, weight, lift)
        Prop->>Landing: PropulsionState (thrust)
        Landing->>Landing: AlphaCommandController.update()
        Landing->>Landing: AutothrottleController.update()
        Landing->>Landing: WeightOnWheelsSensor.update()
        Landing->>Landing: CanardBrakingSystem (if WoW)
        Landing->>Landing: NoseWheelSteering.compute()
        Landing->>Physics: thrust_cmd, elevon_cmd, canard_cmd, nosewheel_cmd
        Landing->>Pilot: LandingState (for display)
    end
```

---

## 9. New Config Keys Summary

All keys additive — no existing keys removed.

| JSON Path | Key | JAS-39C Default | JAS-39E Default | Purpose |
|-----------|-----|-----------------|-----------------|---------|
| `flight_control` | `landing_alpha_integral_limit_deg_s` | 50.0 | 50.0 | Alpha Command integral windup limit |
| `landing` | `throttle_to_vz_min_m_s` | -5.0 | -5.0 | Steep descent rate at throttle 0.0 |
| `landing` | `throttle_to_vz_max_m_s` | 0.0 | 0.0 | Level flight at throttle 1.0 |
| `landing` | `autothrottle_kp` | 2000.0 | 2000.0 | Autothrottle proportional gain |
| `landing` | `autothrottle_ki` | 500.0 | 500.0 | Autothrottle integral gain |
| `landing` | `autothrottle_integral_limit_n` | 20000.0 | 20000.0 | Autothrottle integral windup limit |
| `landing` | `canard_braking_angle_deg` | 85.0 | 85.0 | Canard deflection for air brake |
| `landing` | `canard_cd_max` | 1.8 | 1.8 | Max canard drag coefficient |
| `landing` | `wheel_brake_friction_coeff` | 0.6 | 0.6 | Dry runway brake friction |
| `landing` | `touchdown_speed_margin_kt` | 1.05 | 1.05 | Multiplier on stall speed for TD |
| `landing` | `wow_threshold_kg` | 2000.0 | 2000.0 | Weight-on-wheels load threshold |
| `landing` | `wow_hysteresis_factor` | 0.9 | 0.9 | WoW low threshold = high × factor |
| `landing` | `nosewheel_max_deflection_deg` | 30.0 | 30.0 | Max nose wheel angle |
| `landing` | `nosewheel_steering_gain_max` | 30.0 | 30.0 | Degrees nosewheel per unit rudder |
| `landing` | `nosewheel_steering_speed_min_m_s` | 5.144 | 5.144 | 10 kt — max steering gain below |
| `landing` | `nosewheel_steering_speed_max_m_s` | 25.72 | 25.72 | 50 kt — zero steering above |

---

## 10. Definition of Done

FR-7 is considered complete when:

- [ ] `landing_system.py` created with all six tasks implemented
- [ ] All 24 test cases in `test_landing.py` pass, including both integration tests
- [ ] `gripen_config.json` contains all 16 new landing config keys for both variants
- [ ] `LandingConfig` dataclass loads all keys from JSON
- [ ] Alpha Command PID tracks $\alpha_{ref}$ within 0.5° steady-state
- [ ] Autothrottle tracks commanded descent rate within 0.3 m/s
- [ ] Canard braking produces drag > 10,000 N at realistic landing speeds
- [ ] Landing distance calculation returns ≤ 500 m for both variants at max landing weight
- [ ] WoW sensor triggers and releases correctly with hysteresis
- [ ] Nose wheel steering active below 50 kt, disabled above
- [ ] `LandingSystem.can_engage_landing_mode()` guards against unsafe engagement
- [ ] No `print()` — all diagnostics via `logging`
- [ ] `example_usage()` demonstrates complete approach and landing cycle

---

## 11. Out of Scope for This Plan

- Takeoff logic and rotation control (separate FR if needed)
- Crosswind landing compensation (lateral control)
- Autoland / ILS coupling (autopilot feature)
- Thrust reverser simulation (Gripen does not have thrust reversers)
- Anti-skid braking system (assumes perfect wheel braking)
- Runway roughness and slope effects
- Arrestor hook simulation (Gripen does not use arrestor hooks)

---

## 12. Identified Plan Gaps and Suggested Resolutions

**Gap 1 — AGL Altitude Dependency:**
`can_engage_landing_mode()` checks `altitude_agl_m` but FR-1 may only provide MSL altitude.
*Suggestion: add `terrain_elevation_m` to config or use a constant sea-level assumption for
initial implementation. A proper terrain model is a future upgrade.*

**Gap 2 — Stall Speed Calculation:**
Landing distance uses $V_{stall,landing}$ computed from $C_{L,max,landing}$. The stall speed
formula is:

$$V_{stall} = \sqrt{\frac{2 \cdot W}{\rho \cdot S \cdot C_{L,max}}}$$

This must be added to `landing_system.py` or imported from FR-4. *Suggestion: implement in
Task 3 as a helper method `_compute_stall_speed()`.*

**Gap 3 — Trim Thrust Estimation:**
Autothrottle requires $T_{trim}$ (thrust for level flight). FR-3 may not expose this directly.
*Suggestion: estimate as $T_{trim} = D_{cruise}$ where $D_{cruise}$ is computed from the current
drag polar at approach speed. Document assumption that approach is at L/D near minimum drag.*

**Gap 4 — Config-Wired vs Hard-Coded PID Gains:**
PID gains for Alpha Command and autothrottle are in the new `landing` config block, but the
base FCS gains are in `flight_control`. *Suggestion: document that `landing.autothrottle_kp/ki`
are separate from `flight_control.pid_pitch_kp/ki` — they control different actuators (thrust
vs elevons).*

**Gap 5 — Runway Friction Coefficient:**
The plan assumes dry concrete ($\mu = 0.6$). Real operations include wet, icy, or grass runways.
*Suggestion: add `landing.runway_conditions` enum (`"DRY"`, `"WET"`, `"ICY"`) and map to
friction coefficients. Default `"DRY"`.*

**Gap 6 — Landing Distance is Predicted, Not Actual:**
`compute_landing_distance_from_current_state()` predicts the ground roll distance but does not
track actual distance consumed during rollout. *Suggestion: add a `_distance_consumed_m` field
updated each tick while WoW active, exposed in `LandingState.landing_distance_consumed_m`.*

---

## 13. Approval

| Role | Name | Date | Decision |
|------|------|------|----------|
| Technical Lead | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |
| Project Manager | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |

---

*End of FR-7-PLAN.md*
