# FR-2: Flight Control System (FCS) — Implementation Plan

**Document:** FR-2-PLAN.md  
**Requirement Reference:** PRD_Gripen_Flight_Simulator.md §2.1 FR-2  
**Date:** 2026-02-17  
**Status:** Draft — Awaiting Approval  
**Classification:** Unclassified  
**Language:** Python 3.8+  
**Primary Target File:** `fcs.py` (new file)

---

## 1. Requirement Summary

FR-2 requires the simulator to implement a digital fly-by-wire Flight Control System that manages the Gripen's inherent aerodynamic instability, interprets pilot commands, and produces validated control surface deflections at ≥400 Hz.

| Sub-Req | Description | Priority |
|---------|-------------|----------|
| FR-2.1 | Convert pilot input to commanded G-loads and roll rates (not direct surface commands) | Critical |
| FR-2.2 | Implement triple-redundant PID feedback loops with configurable gains | Critical |
| FR-2.3 | Execute control law calculations at ≥400 Hz update rate | Critical |
| FR-2.4 | Support mode transitions: Combat Mode, Cruise Mode, Landing Mode | Critical |
| FR-2.5 | Provide Alpha (α) Command logic for landing operations | Critical |
| FR-2.6 | Implement automatic stability augmentation | Critical |
| FR-2.7 | Support manual override with appropriate warnings | High |

---

## 2. Current State Assessment

The repository contains `fcs_control_laws.cpp`, a C++ FCS reference implementation. A full read of this file was performed. The following gap analysis is grounded entirely in what that code contains.

**Critical language note:** All other simulation code is Python (`physics_engine.py`, `radar_ew_simulation.py`). The C++ file is a reference design only. FR-2 will be implemented as a new Python module `fcs.py` that interfaces directly with `physics_engine.py`'s `StateVector`, `ControlInputs`, and `FlightEnvelopeState` types. The C++ file is **not modified**.

### 2.1 Gap Analysis

| Sub-Req | Current State in C++ Reference | Gap |
|---------|-------------------------------|-----|
| FR-2.1 | Combat mode converts stick input to G-load command. G-actual calculated as `(pitch_rate × velocity) / g`. Roll rate command present. | G-actual formula is incorrect for banked turns — it omits the centripetal term. Valid only for wings-level pitch manoeuvres. The correct load factor is `n = L / W`, derived from lift force, not pitch rate. |
| FR-2.2 | `ComputePID()` runs once per axis. Gains loaded via `LoadGains()`. `INTEGRAL_LIMIT` is a hard-coded constant. | **No redundancy architecture.** Triple redundancy requires three independent channel computations with a voting/median-select scheme. Gains are not loaded from `gripen_config.json` — only hard-coded defaults are used in the constructor. |
| FR-2.3 | Update rate is caller-controlled — no enforcement inside the FCS. | No rate guard or warning. The FCS has no knowledge of elapsed time between calls or whether the 400 Hz minimum is being met. |
| FR-2.4 | Four modes defined: `COMBAT`, `CRUISE`, `LANDING`, `GROUND`. `CheckModeTransitions()` only detects WoW. | **Cruise mode is a stub** — it calls `ComputeCombatMode()` unchanged. No Combat→Landing or Landing→Combat transition logic. No transition guards (e.g., speed/altitude thresholds) for the Landing mode entry. |
| FR-2.5 | Alpha-command loop present with Kp, Kq, Ki terms. Canard braking triggered on WoW. | **Integral accumulator bug**: `pitch_integral_` is shared between combat and landing path. `ResetIntegrators()` clears it on mode switch, but landing alpha-command immediately begins accumulating into the same variable used by combat PID. Roll integral similarly shared. Canard braking deflection is set to `MAX_CANARD_DEFLECTION` (45°) — the spec requires ≈90° to airflow, not the mechanical limit. |
| FR-2.6 | No dedicated stability augmentation system (SAS) exists. | The Gripen is aerodynamically unstable — without active SAS, the physics engine will diverge. The C++ code blends pilot commands with pitch/roll damping terms but does **not** implement a dedicated SAS channel that operates independently of pilot input to maintain stability at zero stick. |
| FR-2.7 | No override mechanism and no warning system exist in the code. | Neither a manual override path nor any warning flag output is implemented. |
| All | Derivative term computed as raw `(error - prev_error) / dt`. | **No derivative filter.** Raw finite-difference derivatives amplify high-frequency noise. A first-order low-pass filter (washout) is standard practice for all flight control derivative terms. |
| All | `ComputeCoordinatedYaw()` contains a comment: "Simplified". | Coordinated turn yaw is `coordinated_yaw = -state.roll_rate * 0.1` — a placeholder, not a physically derived sideslip-feedback law. |
| All | No interface contract between FCS and physics engine. | The C++ `ControlSurfaces` struct has no Python equivalent and no defined mapping to `physics_engine.py`'s `ControlInputs` dataclass. |

### 2.2 What the C++ Reference Gets Right (Design Intent to Preserve)

- The four-mode architecture (`COMBAT`, `CRUISE`, `LANDING`, `GROUND`) is correct and must be preserved.
- The Alpha-command landing law structure (`Kp·α_error + Kq·q + Ki·∫α_error`) matches the Master Spec exactly and must be implemented faithfully in Python.
- The G-command combat law intent (interpret stick as load-factor command, not surface deflection) is correct — only the G-actual calculation needs fixing.
- The anti-windup integral clamping pattern is correct — it must be carried forward.
- The control surface mixing matrix (canard + elevon for pitch/roll, rudder for yaw) is architecturally sound.
- The `SetLandingAlpha()` / `LoadGains()` configuration interface pattern is good — equivalent Python methods will be defined.
- Integrator reset on mode transition is correct behaviour.

---

## 3. Implementation Plan

The plan defines **seven focused implementation tasks**, one per sub-requirement. All tasks produce code in a single new file `fcs.py`. Where gains or limits are configurable, they are read from `gripen_config.json`. The C++ file is used as a design reference only.

All code will follow:
- PEP 8 style guide
- Type hints on all function signatures
- Google-style docstrings on every class and method
- Defensive input validation with `ValueError` for out-of-contract inputs
- `logging` module for all diagnostic output — no `print()`
- No silent failures — limit violations and mode conflicts surface as logged warnings

---

### Task 1 — FR-2.1: Correct G-Load Command Law

**Objective:** Implement the combat mode control law with a physically correct load-factor calculation that is valid for all bank angles, not just wings-level flight.

**Mathematical Basis:**

The C++ reference computes G-actual as:

```
g_actual = (pitch_rate × velocity) / g
```

This is only valid for wings-level pull-ups. The correct generalised load factor accounts for the actual lift produced relative to aircraft weight:

$$n = \frac{L}{W} = \frac{q_{bar} \cdot S \cdot C_L}{m \cdot g}$$

Where $L$ is the lift force from the physics engine's last aerodynamic calculation and $W = m \cdot g$ is the current weight. This requires the FCS to receive the aerodynamic lift force from the physics engine each update cycle.

**Pilot command mapping:**

Stick input maps to commanded load factor symmetrically with the G-limits from config:

$$n_{cmd} = \begin{cases} \text{stick\_pitch} \times n_{max,pos} & \text{stick\_pitch} \geq 0 \\ \text{stick\_pitch} \times |n_{max,neg}| & \text{stick\_pitch} < 0 \end{cases}$$

Where `n_max_positive = 9.0` and `n_max_negative = 3.0` from `gripen_config.json` (`max_g_positive` / `max_g_negative`).

**Interface change required:**

The `update()` method of the FCS must receive the current lift force (or load factor) from the physics engine. A new `FCSInput` dataclass is defined (see Task 3).

**Integration Note — Load Factor from FR-1:**

FR-1's `FlightEnvelopeState` now includes `lift_force_n` (added per PLAN-CORRECTIONS-APPLIED.md). The FCS computes load_factor from this:

```python
# In main simulation loop (integrates FR-1 and FR-2):
flight_envelope = physics_engine.update_frame(...)[1]  # FlightEnvelopeState
load_factor = flight_envelope.lift_force_n / (mass_kg * 9.80665)

fcs_input = FCSInput(
    ...state vector fields...,
    load_factor=load_factor,  # Computed from FR-1's lift_force_n
    ...
)
```

**Config keys used:** `max_g_positive`, `max_g_negative` (already in both variants).

**Validation criterion:** At wings level, trimmed at 200 m/s, full aft stick must command 9.0 G. At 60° bank angle with the same stick input, n_actual must still be computed correctly from lift rather than pitch rate alone.

---

### Task 2 — FR-2.2: Triple-Redundant PID with Config-Loaded Gains

**Objective:** Implement a triple-channel PID architecture with median-select voting, derivative filtering, and all gains loaded from `gripen_config.json`.

**Mathematical Basis:**

**Triple redundancy architecture:**  
Three independent PID channels (`CH_A`, `CH_B`, `CH_C`) compute the same control law independently. Their outputs are combined by median-select — the middle value of the three is taken, discarding the highest and lowest. This masks a single channel failure without requiring an explicit fault detection mechanism.

$$u_{out} = \text{median}(u_{CH\_A},\ u_{CH\_B},\ u_{CH\_C})$$

In the Python implementation, the three channels share identical gain parameters (loaded from config) and differ only in their independent state (integral accumulators, previous errors, filter states). This matches the Gripen's actual triplex FBW architecture.

**Derivative filter:**  
The raw finite-difference derivative is replaced with a first-order low-pass (washout) filter to suppress high-frequency noise:

$$\dot{e}_{filtered}(k) = \alpha \cdot \dot{e}_{filtered}(k-1) + (1 - \alpha) \cdot \frac{e(k) - e(k-1)}{dt}$$

Where $\alpha = \frac{\tau}{\tau + dt}$ and $\tau$ is the derivative filter time constant (configurable, default 0.02 s for a 400 Hz loop).

**Full PID with filter:**

$$u = K_p \cdot e + K_i \cdot \int e \, dt + K_d \cdot \dot{e}_{filtered} + K_q \cdot \text{rate\_feedback}$$

**Gain loading:**

All gains come from `gripen_config.json` `flight_control` block. The following keys already exist and will be loaded:

```
pid_pitch_kp, pid_pitch_ki, pid_pitch_kd, pid_pitch_kq
pid_roll_kp,  pid_roll_ki,  pid_roll_kd
pid_yaw_kp,   pid_yaw_ki,   pid_yaw_kd
max_elevon_deflection_deg, max_canard_deflection_deg, max_rudder_deflection_deg
control_surface_rate_deg_s
```

**New config keys required:**

```json
"flight_control": {
    "pid_derivative_filter_tau_s": 0.02,
    "pid_integral_limit": 10.0,
    "control_surface_rate_limit_deg_s": 80.0
}
```

Note: `control_surface_rate_deg_s` already exists — this is the same parameter, renamed for clarity. Both names will be accepted by the loader.

**New Python classes:**

```python
@dataclass
class PIDGains:
    kp: float
    ki: float
    kd: float
    kq: float = 0.0
    filter_tau: float = 0.02

class PIDChannel:
    """Single PID channel with derivative filter and anti-windup."""
    def __init__(self, gains: PIDGains) -> None: ...
    def compute(self, error: float, rate_fb: float, dt: float) -> float: ...
    def reset(self) -> None: ...

class TripledPID:
    """Triple-redundant PID with median-select voting."""
    def __init__(self, gains: PIDGains) -> None: ...
    def compute(self, error: float, rate_fb: float, dt: float) -> float: ...
    def reset(self) -> None: ...
```

**Validation criterion:** Three channels with identical gains and identical inputs must produce identical outputs. Artificially inject a fault (bias one channel by +5.0) — median-select must return a value equal to one of the two unfaulted channels, not the faulted one. Derivative filter output must be smoother than raw finite-difference across a step input.

---

### Task 3 — FR-2.3: Update Rate Enforcement and FCS Interface Contract

**Objective:** Define the Python FCS public interface, enforce the ≥400 Hz minimum update rate with a logged warning, and establish the data contract with `physics_engine.py`.

**FCS interface dataclasses:**

```python
@dataclass
class FCSInput:
    """All data the FCS needs from the physics engine each cycle."""
    # Aircraft state (from physics_engine.StateVector)
    alpha_rad: float          # Angle of attack (rad)
    beta_rad: float           # Sideslip (rad)
    pitch_rate_rad_s: float   # Body pitch rate q (rad/s)
    roll_rate_rad_s: float    # Body roll rate p (rad/s)
    yaw_rate_rad_s: float     # Body yaw rate r (rad/s)
    airspeed_m_s: float       # True airspeed (m/s)
    altitude_m: float         # Altitude AGL (m)
    mass_kg: float            # Current aircraft mass (kg)
    load_factor: float        # Current n = L/W (computed from FlightEnvelopeState.lift_force_n)
    weight_on_wheels: bool    # WoW sensor state
    # Envelope flags (from physics_engine.FlightEnvelopeState)
    stall_onset: bool
    mach_exceeded: bool
    # Engine state (from PropulsionState)
    engine_n1: float = 0.55         # From PropulsionState.n1_fraction
    engine_tit_limit: bool = False  # From PropulsionState.at_tit_limit

@dataclass
class FCSOutput:
    """Control surface commands produced by the FCS."""
    canard_left_rad: float
    canard_right_rad: float
    elevon_left_rad: float
    elevon_right_rad: float
    rudder_rad: float
    # Status outputs
    active_mode: str          # "COMBAT", "CRUISE", "LANDING", "GROUND"
    override_active: bool
    warnings: List[str]       # Active warning strings

@dataclass
class PilotInput:
    """Normalised pilot stick and throttle inputs."""
    stick_pitch: float    # [-1.0, 1.0]
    stick_roll: float     # [-1.0, 1.0]
    rudder_pedal: float   # [-1.0, 1.0]
    throttle: float       # [0.0, 1.0]
    override_active: bool # Manual override button
```

**Rate enforcement:**

The `FlightControlSystem.update()` method accepts the current simulation timestamp and enforces the minimum update interval:

```python
MIN_UPDATE_INTERVAL_S = 1.0 / 400.0  # 2.5 ms

def update(
    self,
    fcs_input: FCSInput,
    pilot: PilotInput,
    timestamp_s: float
) -> FCSOutput:
    dt = timestamp_s - self._last_timestamp
    if dt > MIN_UPDATE_INTERVAL_S * 2.0:
        self._log.warning(
            "FCS update interval %.1f ms exceeds 2× minimum (%.1f ms). "
            "Numerical stability may be compromised.",
            dt * 1000.0, MIN_UPDATE_INTERVAL_S * 1000.0
        )
    ...
```

The `dt` is computed internally from successive timestamps — the caller does not pass `dt` directly, preventing drift accumulation from caller rounding errors.

**Files changed:** `fcs.py` (new file only). `physics_engine.py` is not modified by this task — the interface is an adapter layer.

**Validation criterion:** Call `update()` twice with a gap of 10 ms (4× the minimum interval) — a `WARNING` log must be emitted. Call at 2.5 ms intervals — no warning. Call with `dt = 0` — `ValueError` raised.

---

### Task 4 — FR-2.4: Mode Architecture with Correct Transition Logic

**Objective:** Implement all four flight modes with correct transition guard conditions and integrator management.

**Mode definitions:**

```python
from enum import Enum, auto

class FlightMode(Enum):
    """Flight control modes - exported for use by FR-7 Landing System."""
    COMBAT  = auto()   # G-command, full envelope
    CRUISE  = auto()   # Reduced authority autopilot assist
    LANDING = auto()   # Alpha-command approach (used by FR-7)
    GROUND  = auto()   # Nosewheel steering, canard neutral
```

**Public API Note:** `FlightMode` is exported from `fcs.py` for use by FR-7 (Landing System). FR-7 imports and references `FlightMode.LANDING` to detect alpha-command mode engagement.

**Automatic transition logic:**

The FCS checks these transitions in priority order each update cycle:

| From | To | Condition | Guard |
|------|----|-----------|-------|
| Any | GROUND | `weight_on_wheels == True` | Always overrides |
| COMBAT / CRUISE | LANDING | Pilot selects landing mode AND airspeed ≤ 350 km/h (97 m/s) | Speed guard prevents inadvertent mode select at high speed |
| LANDING | COMBAT | Pilot selects combat mode AND airspeed ≥ 200 km/h (56 m/s) AND altitude > 15 m | Altitude/speed guard prevents mode flip on short final |
| GROUND | COMBAT | `weight_on_wheels == False` AND airspeed > 30 m/s | Takeoff detection |

**Cruise mode (FR-2.4 — stub replacement):**

Cruise mode implements pitch attitude hold with reduced authority. A pitch attitude reference `theta_ref` is captured at the moment of mode entry. The pitch channel then commands zero pitch rate error relative to `theta_ref`, with roll rate damping only (no roll attitude hold). This replaces the placeholder `ComputeCombatMode()` call.

**Integrator management on transitions:**

Each mode maintains its own set of integrator states. On transition, the **outgoing mode's integrators are saved** and the **incoming mode's integrators are initialised** from the current error state (bumpless transfer):

$$I_{new,0} = \frac{u_{current} - K_p \cdot e_{current}}{K_i}$$

This prevents the integrator step that causes the "bump" felt when modes switch in naive implementations.

**New config keys required:**

```json
"flight_control": {
    "landing_mode_max_entry_airspeed_m_s": 97.0,
    "combat_mode_min_exit_airspeed_m_s": 56.0,
    "combat_mode_min_exit_altitude_m": 15.0
}
```

**Validation criterion:** At 150 m/s, pilot selects Landing mode — mode must not change (`speed guard` active, warning logged). At 90 m/s, pilot selects Landing mode — mode changes to LANDING. On WoW signal, mode must transition to GROUND regardless of current mode. Bumpless transfer: record FCSOutput one step before and one step after a COMBAT→CRUISE transition — the control surface commands must not jump by more than 0.5°.

---

### Task 5 — FR-2.5: Alpha-Command Landing Mode with Fixed Integrals

**Objective:** Implement the correct Alpha-command control law with per-mode integrator isolation, correct canard braking deflection, and autothrottle coupling interface.

**Mathematical Basis (from Master Spec §5.3):**

$$u_{landing} = K_p \cdot (\alpha_{ref} - \alpha_{actual}) + K_q \cdot q + K_i \int (\alpha_{ref} - \alpha_{actual}) \, dt$$

The reference alpha is loaded from config: `aoa_landing_ref_deg` = 12° for JAS-39C, 14° for JAS-39E.

**Defect corrections from C++ reference:**

1. **Integral isolation:** Landing mode uses its own `_landing_pitch_integral` — completely separate from `_combat_pitch_integral`. Both are `PIDChannel`-backed (from Task 2), each with independent state.

2. **Canard braking deflection:** The C++ code sets canards to `MAX_CANARD_DEFLECTION` (45°) on WoW. The Master Spec §5.5 states the FCS commands canards to `≈90° to the relative wind` — meaning the canard is deflected to maximise drag, not to the mechanical limit of the actuator. In the model, this is represented by commanding both canards to 90° (π/2 rad) in the braking direction, which is then passed to the physics engine as a high-drag configuration. The physics engine's FR-4 ground effect and drag model will produce the correct braking force. The FCS command value is therefore `np.pi / 2` rad, not `MAX_CANARD_DEFLECTION`.

3. **Autothrottle coupling interface:** The spec (§5.4) states descent rate is controlled by thrust in landing mode. The FCS does not control the throttle directly (the pilot does), but it exposes a `recommended_throttle_delta` in `FCSOutput` — a signed suggestion for an autothrottle system (FR-7) to apply. This is computed from the vertical speed error relative to a nominal descent rate of -3 m/s (configurable).

**Landing roll mode (post-WoW):**

After WoW, the FCS transitions to GROUND (Task 4). However, the landing alpha-command **does not immediately disengage** — it holds for one configurable dwell period (`landing_alpha_dwell_s`, default 0.5 s) to allow the nose to settle before full ground mode takes over. This prevents the nose from pitching down sharply immediately at touchdown.

**New config keys required:**

```json
"flight_control": {
    "landing_descent_rate_ref_m_s": -3.0,
    "landing_alpha_dwell_s": 0.5,
    "canard_braking_deflection_rad": 1.5708
}
```

**Validation criterion:** In landing mode at α = 10° with ref = 12°, the pitch command must be positive (nose-up). At α = 14° with ref = 12°, pitch command must be negative (nose-down). WoW with speed > 30 m/s must set both canards to π/2 rad (±0.001 rad tolerance). After WoW + 0.5 s dwell, mode transitions fully to GROUND.

---

### Task 6 — FR-2.6: Stability Augmentation System (SAS)

**Objective:** Implement a dedicated SAS that actively stabilises the inherently unstable Gripen airframe independently of pilot input.

**Background:**

The Gripen is aerodynamically unstable in pitch (negative static margin). Without FCS intervention, a positive pitch perturbation generates a positive pitching moment that amplifies itself — the aircraft departs. The SAS must continuously generate corrective surface commands that oppose divergent motions, even when the pilot is not moving the stick.

**SAS channels:**

Three independent SAS channels operate continuously alongside the command-tracking laws:

| Channel | Sensor | Response | Effect |
|---------|--------|----------|--------|
| Pitch SAS | Pitch rate `q` | Pitch damper: `u_sas_pitch = -K_sas_q × q` | Suppresses pitch divergence |
| Roll SAS | Roll rate `p` | Roll damper: `u_sas_roll = -K_sas_p × p` | Suppresses roll divergence |
| Yaw SAS | Yaw rate `r` + sideslip `β` | Yaw damper + sideslip restorer: `u_sas_yaw = -K_sas_r × r - K_sas_beta × β` | Maintains directional stability |

The SAS outputs are summed with the pilot command tracking outputs **before** the control surface limiter:

$$u_{total} = u_{command} + u_{SAS}$$

**SAS gains are distinct from command gains** and loaded from separate config keys.

**SAS disable in GROUND mode:**

The SAS is active in COMBAT, CRUISE, and LANDING modes. It is disabled in GROUND mode to prevent interaction with nosewheel steering.

**New config keys required:**

```json
"flight_control": {
    "sas_pitch_kq": 1.5,
    "sas_roll_kp": 0.8,
    "sas_yaw_kr": 1.2,
    "sas_yaw_kbeta": 0.6
}
```

**Validation criterion:** With zero pilot stick input and a simulated +0.5 rad/s pitch rate perturbation injected into `fcs_input.pitch_rate_rad_s`, the FCS output must produce a negative pitch command (nose-down correction). At zero angular rates, SAS contribution must be exactly zero. SAS must be inactive in GROUND mode.

---

### Task 7 — FR-2.7: Manual Override with Warning System

**Objective:** Implement a manual override mode that bypasses the FCS command law, and a structured warning output system.

**Override behaviour:**

When `pilot.override_active == True`, the FCS bypasses all PID command tracking and SAS, mapping pilot stick inputs directly to control surface deflections with a fixed gain (1:1 normalised stick to maximum surface deflection). The SAS **remains active during override** (the pilot overrides command tracking, not stability augmentation — this is physically correct and safety-critical).

The override path uses a separate direct-mix function:

```python
def _compute_override(self, pilot: PilotInput) -> FCSOutput:
    """Direct stick-to-surface mapping, bypassing PID command laws."""
```

**Warning system:**

`FCSOutput.warnings` is a `List[str]` populated each cycle. Warnings are non-blocking — they describe conditions without preventing operation. Warning strings are standardised constants:

```python
class FCSWarning:
    OVERRIDE_ACTIVE    = "FCS_OVERRIDE_ACTIVE"
    STALL_ONSET        = "STALL_ONSET"
    MACH_EXCEEDED      = "MACH_EXCEEDED"
    SURFACE_SATURATED  = "SURFACE_LIMIT_REACHED"
    LOW_SPEED          = "LOW_SPEED_WARNING"
    UPDATE_RATE_SLOW   = "UPDATE_RATE_BELOW_MINIMUM"
    MODE_LOCKED        = "MODE_TRANSITION_BLOCKED"
```

Warnings are also emitted to the Python `logging` system at `WARNING` level, but the `FCSOutput.warnings` list allows the calling application to display them in a cockpit HUD without parsing log files.

**Control surface saturation detection:**

All surface commands pass through a saturation check after limiting. If any surface is at its limit, `SURFACE_LIMIT_REACHED` is added to warnings. This gives the pilot feedback that authority is exhausted.

**Validation criterion:** With `override_active=True`, moving stick to full aft must produce `canard = MAX_CANARD_DEFLECTION` and `elevon = MAX_ELEVON_DEFLECTION`. `FCSOutput.warnings` must contain `FCS_OVERRIDE_ACTIVE`. SAS must still be active: injecting a pitch rate perturbation during override must produce a corrective SAS term in the surface command.

---

## 4. File Change Summary

| File | Change Type | Scope |
|------|-------------|-------|
| `fcs.py` | **Create (new)** | Complete Python FCS implementation — all 7 tasks |
| `gripen_config.json` | Add | New `flight_control` keys for both variants (all backward-compatible) |
| `physics_engine.py` | No change | FCS reads from `StateVector` and `FlightEnvelopeState` — no physics engine modification needed |
| `fcs_control_laws.cpp` | No change | Retained as design reference document |

**Files not touched:** `radar_ew_simulation.py`, `FR-1-PLAN.md`, `FR-4-PLAN.md`, `README.md`, `PRD_Gripen_Flight_Simulator.md`, `Gripen_Simulator_Master_Spec.md`

### 4.1 New File Structure: `fcs.py`

```
fcs.py
├── Module-level imports and constants
├── Enumerations
│   ├── FlightMode
│   └── FCSWarning
├── Dataclasses
│   ├── PIDGains
│   ├── PilotInput
│   ├── FCSInput
│   └── FCSOutput
├── PIDChannel (single PID with filter + anti-windup)
├── TripledPID (three PIDChannels + median-select)
├── StabilityAugmentationSystem
├── FlightControlSystem (main class)
│   ├── __init__(config_file: str, variant_index: int)
│   ├── update(fcs_input, pilot, timestamp_s) -> FCSOutput
│   ├── set_mode(mode: FlightMode) -> None
│   ├── set_landing_alpha(alpha_deg: float) -> None
│   ├── _check_transitions(fcs_input) -> None
│   ├── _compute_combat(fcs_input, pilot, dt) -> FCSOutput
│   ├── _compute_cruise(fcs_input, pilot, dt) -> FCSOutput
│   ├── _compute_landing(fcs_input, pilot, dt) -> FCSOutput
│   ├── _compute_ground(fcs_input, pilot, dt) -> FCSOutput
│   ├── _compute_override(pilot) -> FCSOutput
│   ├── _mix_controls(pitch, roll, yaw) -> dict
│   ├── _limit_surfaces(surfaces) -> tuple[dict, bool]
│   └── _bumpless_transfer(new_mode) -> None
└── example_usage()
```

---

## 5. Task Dependency and Implementation Order

```mermaid
flowchart TD
    T3["Task 3\nFCS Interface Contract\nFR-2.3"] --> T1["Task 1\nG-Load Command Law\nFR-2.1"]
    T3 --> T2["Task 2\nTriple-Redundant PID\nFR-2.2"]
    T3 --> T4["Task 4\nMode Architecture\nFR-2.4"]
    T2 --> T5["Task 5\nAlpha-Command Landing\nFR-2.5"]
    T4 --> T5
    T1 --> T4
    T2 --> T6["Task 6\nStability Augmentation\nFR-2.6"]
    T5 --> T7["Task 7\nOverride & Warnings\nFR-2.7"]
    T6 --> T7

    style T3 fill:#2563eb,color:#fff
    style T1 fill:#16a34a,color:#fff
    style T2 fill:#16a34a,color:#fff
    style T4 fill:#9333ea,color:#fff
    style T5 fill:#9333ea,color:#fff
    style T6 fill:#9333ea,color:#fff
    style T7 fill:#dc2626,color:#fff
```

**Recommended implementation sequence:**

1. **Task 3** (Interface contract) — defines all dataclasses; everything else depends on them
2. **Task 2** (Tripled PID) — the PID infrastructure is used by Tasks 1, 5, and 6
3. **Task 1** (G-load command) — correct combat law; feeds into mode architecture
4. **Task 6** (SAS) — independent of modes, needed before Task 7
5. **Task 4** (Mode architecture) — requires Tasks 1, 2, 3; implement all four modes
6. **Task 5** (Alpha-command landing) — requires Task 4 mode framework and Task 2 PID
7. **Task 7** (Override + warnings) — final layer; requires all prior tasks complete

---

## 6. Test Cases

Tests will be written as Python `unittest` test cases in a new file `test_fcs.py`.

| Test ID | FR Sub-Req | Description | Pass Criterion |
|---------|------------|-------------|----------------|
| T2-1a | FR-2.1 | G-command — full aft stick, level flight | Output n_cmd = 9.0 G |
| T2-1b | FR-2.1 | G-command — full forward stick | Output n_cmd = -3.0 G |
| T2-1c | FR-2.1 | Load factor from lift, not pitch rate | n_actual differs from `(q×V)/g` at 60° bank |
| T2-2a | FR-2.2 | Median-select with one faulted channel | Output equals unfaulted median, not faulted value |
| T2-2b | FR-2.2 | Derivative filter smoothing | Filtered output smoother than raw step over 10 cycles |
| T2-2c | FR-2.2 | Gains loaded from config | `kp` in PIDGains matches `pid_pitch_kp` from JSON |
| T2-3a | FR-2.3 | Rate warning at slow update | Warning logged when dt > 5 ms |
| T2-3b | FR-2.3 | No warning at nominal rate | No warning when dt = 2.5 ms |
| T2-3c | FR-2.3 | Zero dt raises ValueError | `ValueError` on `dt == 0` |
| T2-4a | FR-2.4 | Landing mode blocked at high speed | Mode stays COMBAT at 150 m/s with landing request |
| T2-4b | FR-2.4 | Landing mode enters at low speed | Mode changes to LANDING at 90 m/s |
| T2-4c | FR-2.4 | WoW forces GROUND from any mode | Mode = GROUND when `weight_on_wheels = True` |
| T2-4d | FR-2.4 | Bumpless transfer COMBAT→CRUISE | Surface commands differ by < 0.5° at transition |
| T2-4e | FR-2.4 | Cruise mode is not a stub | CRUISE and COMBAT produce different surface commands at same input |
| T2-5a | FR-2.5 | Alpha below ref → positive pitch command | Positive pitch command at α = 10°, ref = 12° |
| T2-5b | FR-2.5 | Alpha above ref → negative pitch command | Negative pitch command at α = 14°, ref = 12° |
| T2-5c | FR-2.5 | Canard braking deflection on WoW | Both canards = π/2 rad (≈90°) on WoW at V > 30 m/s |
| T2-5d | FR-2.5 | Landing integral isolated from combat | Combat integral state does not affect landing integral |
| T2-6a | FR-2.6 | Pitch SAS corrects positive pitch rate | Negative pitch command at zero stick, q = +0.5 rad/s |
| T2-6b | FR-2.6 | SAS zero at zero angular rates | SAS contribution = 0.0 at p=q=r=β=0 |
| T2-6c | FR-2.6 | SAS inactive in GROUND mode | SAS produces zero output in GROUND mode |
| T2-7a | FR-2.7 | Override maps stick directly to surfaces | Full aft stick → max elevon deflection in override |
| T2-7b | FR-2.7 | SAS active during override | Pitch rate perturbation produces SAS correction during override |
| T2-7c | FR-2.7 | Warning list populated | `FCS_OVERRIDE_ACTIVE` in `FCSOutput.warnings` when override on |
| T2-7d | FR-2.7 | Surface saturation warning | `SURFACE_LIMIT_REACHED` in warnings when surface at limit |
| T2-INT-1 | All | 30-second combat manoeuvre | No NaN, no mode oscillation, G within ±9G/−3G limits |
| T2-INT-2 | All | Full landing sequence | COMBAT → LANDING → GROUND transition; canard braking fires at WoW |

---

## 7. Risks and Mitigations

| Risk | Likelihood | Impact | Mitigation |
|------|------------|--------|------------|
| SAS gains interact with command tracking, causing oscillation | Medium | High | Tune SAS and command gains separately in test; verify stability with T2-INT-1 integration test |
| Bumpless transfer produces incorrect initial integral estimate | Medium | Medium | Validate with T2-4d; if imperfect, add a configurable 0.1 s blend ramp as fallback |
| Triple-channel PID increases CPU cost by 3× | Low | Low | At 400 Hz, three simple PID evaluations per axis consume negligible CPU; profile only if needed |
| `FCSInput.load_factor` requires physics engine to expose lift force | Medium | Medium | FR-1-PLAN already ensures `PhysicsEngine.update_frame()` returns full state; add load_factor to `FlightEnvelopeState` in FR-1 implementation |
| Mode guard conditions based on airspeed may conflict with edge cases (e.g., crosswind landing) | Low | Low | All transition conditions are configurable via JSON; operators can tune thresholds |
| `canard_braking_deflection_rad = π/2` may exceed physics engine's canard model range | Medium | High | FR-4-PLAN Task 6 models control effectiveness degradation — at 90°, effectiveness is zero which is physically correct for braking (surface is a drag device, not a lift device). Verify FR-4 and FR-2 are consistent in integration test T2-INT-2 |
| Derivative filter `tau` at 0.02 s may be too slow for 400 Hz loop or too fast for noise rejection | Low | Medium | Add `pid_derivative_filter_tau_s` to config; default 0.02 s is a reasonable starting point; re-tune from integration test data |

---

## 8. Relationship to Other Plans

| Plan | Interaction with FR-2 |
|------|----------------------|
| FR-1-PLAN | FR-1's `update_frame()` provides the `StateVector` that populates `FCSInput`. FR-2 calls `update_frame()` at 400 Hz and passes the resulting `FCSOutput` back as `ControlInputs` to the physics engine. FR-1's `FlightEnvelopeState.stall_onset` and `mach_exceeded` flags feed directly into `FCSInput`. |
| FR-4-PLAN | FR-4 computes the lift force needed for FR-2.1's load-factor calculation. FR-4's control surface effectiveness model (Task 6) affects the authority available to the FCS. FR-2 must be aware that surface effectiveness may degrade — surface saturation warnings (FR-2.7) account for this. |
| FR-7 (Landing Logic) | FR-7 is responsible for autothrottle and landing distance. FR-2's `FCSOutput.recommended_throttle_delta` is the interface point. FR-2 does not implement autothrottle logic — that belongs to FR-7. |

### 8.1 The FCS-Physics Integration Loop

The correct operational loop, once FR-1 and FR-2 are both implemented, is:

```mermaid
sequenceDiagram
    participant Pilot
    participant FCS as fcs.py (FR-2)
    participant Physics as physics_engine.py (FR-1/FR-4)

    loop Every 2.5 ms (400 Hz)
        Pilot->>FCS: PilotInput (stick, throttle)
        Physics->>FCS: StateVector + FlightEnvelopeState → FCSInput
        FCS->>FCS: Compute control laws (SAS + command tracking)
        FCS->>Physics: FCSOutput → ControlInputs
        Physics->>Physics: rk4_step(state, controls, dt)
        Physics->>FCS: Updated StateVector
    end
```

---

## 9. New Config Keys Summary

All keys below are additive — no existing keys are changed or removed.

| JSON Path | Key | Default (JAS-39C) | Default (JAS-39E) | Purpose |
|-----------|-----|-------------------|-------------------|---------|
| `flight_control` | `pid_derivative_filter_tau_s` | 0.02 | 0.02 | Derivative filter time constant |
| `flight_control` | `pid_integral_limit` | 10.0 | 10.0 | Anti-windup clamp |
| `flight_control` | `landing_mode_max_entry_airspeed_m_s` | 97.0 | 97.0 | Speed gate for LANDING entry |
| `flight_control` | `combat_mode_min_exit_airspeed_m_s` | 56.0 | 56.0 | Speed gate for LANDING→COMBAT |
| `flight_control` | `combat_mode_min_exit_altitude_m` | 15.0 | 15.0 | Altitude gate for LANDING→COMBAT |
| `flight_control` | `landing_descent_rate_ref_m_s` | -3.0 | -3.0 | Autothrottle reference descent rate |
| `flight_control` | `landing_alpha_dwell_s` | 0.5 | 0.5 | Post-WoW alpha-hold dwell time |
| `flight_control` | `canard_braking_deflection_rad` | 1.5708 | 1.5708 | π/2 — full braking deflection |
| `flight_control` | `sas_pitch_kq` | 1.5 | 1.6 | SAS pitch damper gain |
| `flight_control` | `sas_roll_kp` | 0.8 | 0.9 | SAS roll damper gain |
| `flight_control` | `sas_yaw_kr` | 1.2 | 1.3 | SAS yaw damper gain |
| `flight_control` | `sas_yaw_kbeta` | 0.6 | 0.7 | SAS sideslip restorer gain |

---

## 10. Definition of Done

FR-2 is considered complete when:

- [ ] `fcs.py` created with all seven tasks implemented
- [ ] All 27 test cases in `test_fcs.py` pass, including both integration tests
- [ ] `gripen_config.json` contains all 12 new `flight_control` keys for both variants
- [ ] `FlightControlSystem` loads all gains from JSON — no hard-coded gain values remain in `fcs.py`
- [ ] Triple-redundant PID with median-select is implemented and tested
- [ ] Derivative filter applied to all three PID axes
- [ ] Cruise mode is fully implemented (not a stub)
- [ ] Canard braking deflection is π/2 rad, not MAX_CANARD_DEFLECTION
- [ ] Per-mode integrator isolation confirmed by test T2-5d
- [ ] SAS active in COMBAT, CRUISE, LANDING; inactive in GROUND
- [ ] Override bypasses command tracking but not SAS
- [ ] `FCSOutput.warnings` populated correctly and verified by T2-7c, T2-7d
- [ ] No `print()` — all diagnostics via `logging`
- [ ] `fcs_control_laws.cpp` is unchanged
- [ ] `physics_engine.py` is unchanged
- [ ] Code passes review against PEP 8, type hints, docstrings, and defensive coding criteria

---

## 11. Out of Scope for This Plan

- Propulsion / throttle control (FR-3) — FCS exposes `recommended_throttle_delta` as an interface only
- Autothrottle implementation (FR-7) — consumes FR-2's throttle delta recommendation
- Structural load-factor limiting (related to FR-2.1 but a separate airframe integrity system)
- Hardware-in-the-loop (HIL) testing interfaces
- Visual cockpit display of FCS mode and warnings (UI layer)
- Head-up display (HUD) rendering

---

## 12. Identified Plan Gaps and Suggested Resolutions

**Gap 1 — Load Factor Requires Physics Engine Change:** ✅ **RESOLVED**  
FR-2.1's corrected G-load calculation requires `FCSInput.load_factor = L/W`. ~~The lift force `L` is not currently exposed by `physics_engine.py`'s public interface~~ **UPDATE:** FR-1-PLAN now includes `lift_force_n: float` in `FlightEnvelopeState` (see FR-1 Task 3). The FCS computes `load_factor = lift_force_n / (mass * g)` as shown in Task 1's integration note above.

**Gap 2 — PID Gains for Cruise Mode Not in Config:**  
The Cruise mode pitch-attitude-hold law needs its own gain set (`pid_cruise_kp`, `pid_cruise_ki`, `pid_cruise_kd`). These are not currently in `gripen_config.json`. *Suggestion: add three cruise-specific gain keys to the config. Default values can be 60% of combat pitch gains as a conservative starting point.*

**Gap 3 — No Structural G-Limit Enforcement:**  
FR-2.1 accepts a commanded G of ±9/3 G from pilot input, but the FCS does not prevent the aircraft from actually exceeding these limits due to trim or SAS contributions. A structural limit monitor should compare `fcs_input.load_factor` against config limits and generate a `G_LIMIT_APPROACHED` warning at 90% of limit and a hard surface command reduction at 100%. *Suggestion: add a post-computation structural limit clamp in `FlightControlSystem.update()` after all control law outputs are summed but before surface limiting.*

**Gap 4 — No Degraded Mode for Sensor Failure:**  
Triple redundancy implies the ability to operate with two of three channels healthy. The current plan covers healthy operation only — there is no degraded mode for when one or two channels fail. *Suggestion: add a `channel_health: Tuple[bool, bool, bool]` field to `FCSOutput` to expose channel status. Implement a fallback to single-channel (no voting) if two channels fail. Document this as a post-FR-2 enhancement.*

**Gap 5 — Coordinated Yaw Law is Not Fully Specified:**  
The C++ reference acknowledges the coordinated yaw is simplified. The correct coordinated-turn yaw law uses the sideslip angle β to drive yaw commands that zero sideslip. *Suggestion: implement the basic sideslip feedback law `u_yaw = K_coord × β + K_manual × rudder_pedal`, which is physically correct and uses the `beta_rad` already present in `FCSInput`. This replaces the roll-rate-based placeholder.*

**Gap 6 — `fcs_control_laws.cpp` Not Formally Deprecated:**  
The C++ file remains in the repository after FR-2 is complete. It may cause confusion as to which is the authoritative implementation. *Suggestion: add a comment header to `fcs_control_laws.cpp` immediately after FR-2 is approved, marking it as a superseded design reference, with a pointer to `fcs.py`.*

---

## 13. Approval

| Role | Name | Date | Decision |
|------|------|------|----------|
| Technical Lead | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |
| Project Manager | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |

---

*End of FR-2-PLAN.md*
