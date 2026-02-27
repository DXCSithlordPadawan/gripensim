# FR-1: Flight Dynamics Engine — Implementation Plan

**Document:** FR-1-PLAN.md  
**Requirement Reference:** PRD_Gripen_Flight_Simulator.md §2.1 FR-1  
**Date:** 2026-02-17  
**Status:** Draft — Awaiting Approval  
**Classification:** Unclassified  
**Language:** Python 3.8+ (primary implementation target)

---

## 1. Requirement Summary

FR-1 requires the simulator to implement a Six Degrees of Freedom (6-DoF) rigid body physics model as the foundation upon which all other subsystems (FCS, propulsion, aerodynamics) operate.

| Sub-Req | Description | Priority |
|---------|-------------|----------|
| FR-1.1 | Calculate aircraft motion using Newton's Second Law: $\sum \vec{F} = m \dot{\vec{v}} + \vec{\omega} \times (m \vec{v})$ | Critical |
| FR-1.2 | Support non-linear aerodynamic coefficients ($C_L$, $C_D$, $C_m$) sensitive to Mach number and AoA | Critical |
| FR-1.3 | Model vortex lift interaction between canards and delta wing | Critical |
| FR-1.4 | Implement International Standard Atmosphere (ISA) for dynamic air density calculations | Critical |
| FR-1.5 | Support flight envelope from 0 to Mach 2.0 | Critical |
| FR-1.6 | Handle Angle of Attack range from -10° to +80° | Critical |

**Relationship to FR-4:** FR-1.2, FR-1.3 share subject matter with FR-4 (Aerodynamic Modeling). The FR-4-PLAN.md addresses those in detail as dedicated aerodynamic tasks. This plan treats them from the **integration and engine correctness** perspective — specifically how the 6-DoF engine consumes and validates aero outputs. There is no duplication of effort; each plan owns distinct code sections.

---

## 2. Current State Assessment

A full read of `physics_engine.py` was performed. The following gap analysis is grounded entirely in what the code currently contains.

### 2.1 Gap Analysis

| Sub-Req | Current State | Gap |
|---------|---------------|-----|
| FR-1.1 | `PhysicsEngine.derivatives()` computes linear accelerations correctly. RK4 integrator exists in `rk4_step()`. | **Angular momentum equations are incomplete.** The cross-coupling inertia terms `(Iyy - Izz)*q*r` etc. from the full Euler rigid-body equations are absent — only `p_dot = L/Ixx` etc. are computed. Additionally, the inertia tensor is **hard-coded** (`Ixx=12000, Iyy=45000, Izz=50000`) and not loaded from config, and it **does not vary with fuel burn** as required by the spec. |
| FR-1.2 | `AerodynamicsModel.calculate_forces_moments()` computes CL, CD linearly from alpha only. | **No Mach number dependency on any aerodynamic coefficient.** The coefficient model is entirely linear in alpha with no breakpoints, lookup tables, or non-linear behaviour. Addressed in FR-4-PLAN Tasks 1 and 3; this plan ensures the engine correctly passes Mach to the aero model and validates the flight envelope at the engine level. |
| FR-1.3 | A `vortex_factor` multiplier exists but is empirical. | Addressed in FR-4-PLAN Task 2. This plan ensures the engine's AoA range (FR-1.6) permits the high-alpha vortex regime to function. |
| FR-1.4 | `ISAAtmosphere.get_conditions()` is implemented for troposphere (0–11,000 m) and uses an isothermal stratosphere. | Two defects: (1) The troposphere pressure formula uses the hardcoded exponent `5.255` instead of the spec-exact value `g·M/(R·L)`. (2) Stratosphere is fully isothermal and uses a correct exponential decay, but the **stratopause and above** (above ~32,000 m) is out of the Gripen's service ceiling (16,000 m) so this is acceptable — but the code has no guard that rejects altitudes above the modelled range. A negative altitude (underground) also produces an unphysical result with no error. |
| FR-1.5 | No flight envelope boundary enforcement exists. | **No Mach clamping or warning at any level.** At V=0, `arctan2(w, u)` for alpha still works, but `arcsin(v/V)` for beta **divides by zero** — partially guarded (`if V > 0.1`) but the guard value is arbitrary and the behaviour is not documented. No structural limits (max-G, max-q, Vne) are checked. |
| FR-1.6 | `alpha = np.arctan2(state.w, state.u)` produces mathematically valid values across the full range. | **No AoA clamping, stall onset flagging, or post-stall model boundary.** The PRD requires support from -10° to +80°; values outside this range should be clamped or raise a warning flag. The aero model has no stall break behaviour (sudden lift loss) at or beyond the stall AoA defined in config (`aoa_stall_clean_deg = 28°`). |
| Engine-wide | `_add_states()` used in RK4 intermediate steps has no validation. | **Intermediate RK4 states can produce negative mass, zero velocity, or extreme AoA without detection**, causing `NaN` propagation that silently corrupts subsequent steps. |
| Engine-wide | No sub-stepping loop exists. | The spec (Master Spec §12.2) requires a 400Hz physics sub-loop within each visual frame (60Hz). `PhysicsEngine` only exposes `rk4_step()` for a single dt step. No frame-rate management method exists. |
| Engine-wide | `psi_dot` is computed as `(...) / np.cos(state.theta)`. | **Gimbal lock singularity**: when `theta = ±90°` (vertical climb or dive), `cos(theta) = 0` and `psi_dot` becomes `inf` or `NaN`. The Gripen can exceed ±90° pitch in a cobra or vertical climb manoeuvre. |

### 2.2 What Is Already Correct and Must Be Preserved

- The `StateVector` and `ControlInputs` dataclasses are well-structured and correct.
- The `Forces` and `Moments` dataclasses are correct.
- The gravity-to-body-frame transformation in `derivatives()` is mathematically correct.
- The linear acceleration equations (translational equations of motion) are correct.
- The position derivative equations (DCM transform from body to Earth/NED frame) are correct.
- The `ISAAtmosphere.speed_of_sound()` formula is correct.
- The `_add_states()` helper function logic is correct; it only needs input validation added.
- The `rk4_step()` structure is correct; sub-stepping wraps around it.
- The `example_usage()` function and its structure are fine; it will need updating once the engine signature changes.

---

## 3. Implementation Plan

The plan is divided into **six focused implementation tasks**, mapped to the sub-requirements. The tasks are ordered by dependency.

All code will follow:
- PEP 8 style guide
- Type hints on all function signatures
- Google-style docstrings on every new or modified function
- Defensive input validation with explicit `ValueError` for out-of-contract inputs
- No silent failures — boundary violations surface as logged warnings or exceptions
- No changes to any file other than `physics_engine.py` and `gripen_config.json`

---

### Task 1 — FR-1.4: ISA Atmosphere Corrections and Hardening

**Objective:** Fix the pressure exponent precision, add altitude range validation, and add a guard for sub-zero altitude.

**Defect 1 — Pressure Exponent:**

The current code uses `** 5.255` (a rounded approximation). The Master Spec (§10.2) gives the exact formula:

$$P = P_0 \left(1 - \frac{L \cdot h}{T_0}\right)^{\frac{g \cdot M_{air}}{R_{universal} \cdot L}}$$

With values from `gripen_config.json`:
- $g$ = 9.80665, $M_{air}$ = 0.0289644, $R_{universal}$ = 8.31447, $L$ = 0.0065

The exact exponent is: `9.80665 × 0.0289644 / (8.31447 × 0.0065) = 5.2561` — not 5.255. This will be corrected to use the calculated value from the config constants rather than a hard-coded literal.

**Defect 2 — Altitude Guards:**

Two guard clauses will be added to `get_conditions()`:

```python
if altitude < 0.0:
    raise ValueError(f"Altitude {altitude:.1f} m is below ground level.")
if altitude > 50000.0:
    raise ValueError(f"Altitude {altitude:.1f} m exceeds modelled ISA range.")
```

The 50,000 m upper bound is well above the Gripen's 16,000 m service ceiling and leaves headroom for edge cases.

**Changes to `physics_engine.py`:** `ISAAtmosphere.get_conditions()` only. The exponent literal `5.255` is replaced with `(G_ACCEL * M_AIR) / (R_UNIVERSAL * L_RATE)` computed from named constants drawn from the config at engine initialisation.

**Config changes:** The `constants` block already contains `air_molar_mass_kg_mol` and `universal_gas_constant_j_mol_k`. These are not currently loaded — they will be loaded into `ISAAtmosphere` class constants at engine init time.

**Validation criterion:** At sea level, `get_conditions(0)` must return exactly `(288.15 K, 101325 Pa, 1.225 kg/m³)`. At 11,000 m tropopause, density must be ≈ 0.3639 kg/m³ (within 0.1% of ISA tables). Negative altitude input must raise `ValueError`.

---

### Task 2 — FR-1.1: Full Euler Rigid-Body Angular Equations

**Objective:** Replace the simplified `p_dot = L/Ixx` angular acceleration equations with the correct coupled Euler rigid-body equations, and load the inertia tensor from config rather than hard-coding it.

**Mathematical Basis:**

The complete Euler equations for a rigid body with a general inertia tensor are:

$$\dot{p} = \frac{L + (I_{yy} - I_{zz}) \cdot q \cdot r}{I_{xx}}$$

$$\dot{q} = \frac{M + (I_{zz} - I_{xx}) \cdot p \cdot r}{I_{yy}}$$

$$\dot{r} = \frac{N + (I_{xx} - I_{yy}) \cdot p \cdot q}{I_{zz}}$$

Where $L$, $M$, $N$ are the rolling, pitching, and yawing moments from the aerodynamic model. The cross-product coupling terms `(Iyy - Izz)*q*r` etc. are the gyroscopic coupling that the current implementation is missing. At high angular rates (combat manoeuvres), these terms are significant and their absence produces incorrect dynamics.

**Inertia Tensor Variation with Fuel:**

The spec (Master Spec §3) states the inertia tensor must update as fuel burns. A simple model: the fuel mass is treated as a point mass at the fuel CG offset from the aircraft CG. The contribution to each moment of inertia is $\Delta I = m_{fuel} \cdot d^2$ where $d$ is the relevant moment arm. A linear interpolation between full-fuel and empty-fuel inertia values (stored in config) will be used.

**New config keys required:**

```json
"physical_properties": {
    "ixx_empty_kg_m2": 11500,
    "iyy_empty_kg_m2": 44000,
    "izz_empty_kg_m2": 49000,
    "ixx_full_kg_m2": 12500,
    "iyy_full_kg_m2": 46000,
    "izz_full_kg_m2": 51500,
    "fuel_cg_offset_x_m": -0.5,
    "fuel_cg_offset_z_m": 0.1
}
```

**New private method in `PhysicsEngine`:**

```python
def _inertia_tensor(self, mass: float) -> Tuple[float, float, float]:
    """Return (Ixx, Iyy, Izz) interpolated by current fuel fraction."""
```

**Changes to `physics_engine.py`:** The three hard-coded inertia lines in `derivatives()` are replaced by a call to `_inertia_tensor()`. The three `p_dot`, `q_dot`, `r_dot` lines gain the coupling terms.

**Validation criterion:** In a steady roll manoeuvre (high `p`, zero `q` and `r`), `q_dot` and `r_dot` should remain zero when moments `M` and `N` are zero — confirming the coupling terms cancel correctly. At zero angular rates, the equations must reduce to `p_dot = L/Ixx` etc.

---

### Task 3 — FR-1.5 / FR-1.6: Flight Envelope Boundaries and Gimbal Lock

**Objective:** Enforce the Mach 0–2.0 and AoA -10°/+80° flight envelope; replace the Euler angle kinematic equations with a singularity-safe formulation.

**Part A — Gimbal Lock Fix:**

The current `psi_dot` computation divides by `cos(theta)`, which is zero at `theta = ±π/2`. The fix is to use a **singularity detection guard** with a small epsilon threshold:

```python
THETA_SINGULARITY_EPS = 1e-6  # rad

cos_theta = np.cos(state.theta)
if abs(cos_theta) < THETA_SINGULARITY_EPS:
    # Near-vertical: psi_dot undefined, hold current psi
    psi_dot = 0.0
else:
    psi_dot = (state.q * np.sin(state.phi) + state.r * np.cos(state.phi)) / cos_theta
```

This is a pragmatic fix appropriate for the current Euler-angle formulation. The long-term recommendation (documented as a future gap) is to migrate to a **quaternion-based attitude representation** which has no singularity, but that is a larger structural change deferred beyond FR-1 scope.

**Part B — AoA Clamping and Stall Flag (FR-1.6):**

A new `FlightEnvelopeState` dataclass will be added to carry out-of-envelope flags alongside the physics state:

```python
@dataclass
class FlightEnvelopeState:
    aoa_clamped: bool        # True if alpha was clamped to [-10°, +80°]
    stall_onset: bool        # True if alpha exceeds stall AoA from config
    mach_exceeded: bool      # True if Mach > 2.0
    low_speed_warning: bool  # True if V < minimum controllable speed
    lift_force_n: float      # Lift force (N) for FR-2 load-factor calculation
```

Alpha will be clamped inside `derivatives()` after computation:

```python
alpha_min = np.radians(-10.0)
alpha_max = np.radians(80.0)
alpha_clamped = np.clip(alpha, alpha_min, alpha_max)
```

The stall flag is raised when `alpha_clamped` exceeds `aoa_stall_clean_deg` (from config). The clamped alpha — not the raw value — is used for all subsequent aero calculations.

**Part C — Mach Envelope Guard (FR-1.5):**

After computing `mach` in `derivatives()`, a guard is applied:

```python
if mach > 2.0:
    envelope_state.mach_exceeded = True
    # Physics still run — the aero model will produce high drag naturally
    # No hard clamp: allow the model to self-limit via drag
```

**Changes to `physics_engine.py`:** New `FlightEnvelopeState` dataclass added. `derivatives()` updated to return `(StateVector, FlightEnvelopeState)` as a named tuple. All callers (`rk4_step`, `_add_states` path) updated accordingly. The gimbal lock guard is added to the Euler rate section.

**Implementation Note for lift_force_n (FR-2 Integration):**

```python
# In PhysicsEngine.derivatives(), after aerodynamic calculation:
aero_forces, aero_moments = self.aero_model.calculate_forces_moments(...)
lift_force_n = aero_forces.fz  # Body-z axis lift component

# Populate FlightEnvelopeState
envelope_state = FlightEnvelopeState(
    aoa_clamped=aoa_was_clamped,
    stall_onset=stall_flag,
    mach_exceeded=mach > 2.0,
    low_speed_warning=airspeed < v_min_control,
    lift_force_n=lift_force_n  # Required by FR-2 for load_factor calculation
)
```

**Config changes:** None. `aoa_stall_clean_deg` already exists in both variants.

**Validation criterion:** Alpha input of 90° (vertical climb body) must be clamped to 80° with `aoa_clamped = True`. Theta = 89.9999° must produce a finite `psi_dot`. Mach = 2.5 must set `mach_exceeded = True` without crashing.

---

### Task 4 — FR-1.2: Non-Linear Coefficient Framework (Engine-Level Integration)

**Objective:** Establish the framework within `PhysicsEngine.derivatives()` that correctly passes Mach and clamped alpha to `AerodynamicsModel`, ensuring FR-4's non-linear coefficient implementations (FR-4-PLAN Tasks 1–4) have the correct inputs from the engine layer.

**Note:** This task does not implement the non-linear coefficients themselves — that is FR-4's scope. This task ensures `derivatives()` is the correct integration point.

**Current problem:** `derivatives()` computes `mach` but does **not pass it to `calculate_forces_moments()`**. The aero model receives only `state`, `controls`, and `rho`. When FR-4-PLAN Task 1 adds the Mach parameter to `calculate_forces_moments()`, the engine must be ready to supply it.

**Changes to `physics_engine.py`:**

In `derivatives()`, the call to `calculate_forces_moments()` is updated to include both `mach` and the clamped `alpha` (computed in Task 3):

```python
aero_forces, aero_moments = self.aero_model.calculate_forces_moments(
    state, controls, rho, mach  # mach added here per FR-4 plan
)
```

This is the only change in this task — the single-line update that connects the engine to the FR-4 aero improvements.

**Validation criterion:** A unit test confirms that `mach` received inside `calculate_forces_moments()` matches the value computed in `derivatives()` for the same state, to within floating-point precision.

---

### Task 5 — FR-1.1 (continued): State Validation and Mass Protection

**Objective:** Add defensive validation to `_add_states()` and `rk4_step()` to prevent NaN propagation and unphysical intermediate states.

**Current problem:** During RK4 integration, intermediate states `state_k2`, `state_k3`, `state_k4` are constructed by `_add_states()` with no validation. If a derivative produces a very large value (e.g., during a high-G transient), intermediate mass could go negative, altitude could go underground, or velocity could flip sign within a single step — all propagating silently.

**Changes to `physics_engine.py`:**

A new private static method `_validate_state(state: StateVector) -> StateVector` is added. It applies physical bounds without throwing — it clamps and logs warnings:

```python
@staticmethod
def _validate_state(state: StateVector) -> StateVector:
    """Clamp state variables to physically valid ranges.
    
    Returns a new StateVector with clamped values.
    Logs a warning if any clamping was required.
    """
    # Mass cannot go below structural empty weight
    # (Config minimum; prevents division by zero in accelerations)
    # Altitude (z negative = up in NED) cannot go below ground
    ...
```

The minimum mass clamp value is `config.empty_weight_kg` — the aircraft cannot be lighter than its empty weight. The altitude floor is `z <= 0` (ground level in NED).

`_validate_state()` is called inside `_add_states()` on the returned state, and once more at the end of `rk4_step()` on the final integrated state.

**Logging:** Python's `logging` module (not `print`) is used for warnings. The engine acquires a logger at `__init__` time:

```python
import logging
self._log = logging.getLogger(__name__)
```

**Changes to `physics_engine.py`:** `_add_states()` updated to call `_validate_state()`. `rk4_step()` calls `_validate_state()` on the final output. `import logging` added at the top of the file.

**Config changes:** `empty_weight_kg` is already present in both variants and already loaded — no new keys needed.

**Validation criterion:** A test that drives mass below zero via a large negative `mass_dot` in `_add_states()` must produce a state with `mass == config.empty_weight_kg` and a logged warning. A test with `z = +100.0` (underground) must clamp to `z = 0.0`.

---

### Task 6 — FR-1.5 (NFR-1.1): Physics Sub-Stepping Loop

**Objective:** Add a frame-rate management method to `PhysicsEngine` that runs the physics at 400 Hz within each visual frame, as specified in Master Spec §12.2 and NFR-1.1.

**Current problem:** `PhysicsEngine` only exposes `rk4_step()` for a single fixed `dt`. The caller must manage the loop. There is no built-in sub-stepping, which means a game engine calling at 60 Hz would step the physics at 60 Hz — 6.7× too slow for the FCS stability requirement.

**New method in `PhysicsEngine`:**

```python
def update_frame(
    self,
    state: StateVector,
    controls: ControlInputs,
    visual_dt: float,
    physics_hz: int = 400
) -> Tuple[StateVector, FlightEnvelopeState]:
    """
    Advance the simulation by one visual frame using physics sub-stepping.

    Args:
        state: Current aircraft state.
        controls: Control inputs (held constant across sub-steps).
        visual_dt: Visual frame duration in seconds (e.g., 1/60).
        physics_hz: Physics update rate in Hz (default 400).

    Returns:
        Tuple of (updated StateVector, final FlightEnvelopeState).
    """
    physics_dt = 1.0 / physics_hz
    sub_steps = max(1, round(visual_dt / physics_dt))
    actual_dt = visual_dt / sub_steps  # Avoid rounding error accumulation

    last_envelope = FlightEnvelopeState(...)
    for _ in range(sub_steps):
        state, last_envelope = self.rk4_step(state, controls, actual_dt)

    return state, last_envelope
```

This method is the primary integration point for a game engine. `rk4_step()` is retained for direct use by unit tests and low-level callers.

**Changes to `physics_engine.py`:** New `update_frame()` method added to `PhysicsEngine`. The existing `example_usage()` function is updated to use `update_frame()` to demonstrate correct usage.

**Config changes:** None. The physics rate (400 Hz) is already in `aircraft_metadata.fcs_update_rate_hz`. This value will be read in `PhysicsEngine.__init__()` and stored as `self._physics_hz` for use as the default in `update_frame()`.

**Validation criterion:** Calling `update_frame(state, controls, 1/60)` must produce a state identical (within floating-point tolerance) to calling `rk4_step()` 7 times manually with `dt = 1/400` × 7 (noting the rounding to integer sub-steps). A timing test should confirm 400 physics evaluations per simulated second.

---

## 4. File Change Summary

| File | Change Type | Location | Scope |
|------|-------------|----------|-------|
| `physics_engine.py` | Modify | `ISAAtmosphere.get_conditions()` | Fix pressure exponent, add altitude guards |
| `physics_engine.py` | Add | `ISAAtmosphere` class constants | Load `M_AIR` and `R_UNIVERSAL` from config |
| `physics_engine.py` | Modify | `PhysicsEngine.derivatives()` | Full Euler angular equations, inertia tensor call, gimbal lock guard, AoA clamp, mach pass-through |
| `physics_engine.py` | Add | `PhysicsEngine._inertia_tensor()` | Fuel-interpolated inertia computation |
| `physics_engine.py` | Add | `FlightEnvelopeState` dataclass | New top-level dataclass |
| `physics_engine.py` | Modify | `PhysicsEngine.rk4_step()` | Return `(StateVector, FlightEnvelopeState)` |
| `physics_engine.py` | Modify | `PhysicsEngine._add_states()` | Call `_validate_state()` |
| `physics_engine.py` | Add | `PhysicsEngine._validate_state()` | Physical bounds enforcement |
| `physics_engine.py` | Add | `PhysicsEngine.update_frame()` | Sub-stepping loop |
| `physics_engine.py` | Modify | `PhysicsEngine.__init__()` | Load inertia tensor config keys, `physics_hz` from metadata |
| `physics_engine.py` | Modify | `AircraftConfig` dataclass | Add 8 inertia tensor fields |
| `physics_engine.py` | Modify | `import` block | Add `import logging`, `from typing import NamedTuple` |
| `physics_engine.py` | Modify | `example_usage()` | Demonstrate `update_frame()` |
| `gripen_config.json` | Add | `physical_properties` (both variants) | 8 inertia tensor keys |
| `gripen_config.json` | No change | All existing keys | Fully backward-compatible |

**Files not touched:** `fcs_control_laws.cpp`, `radar_ew_simulation.py`, `FR-4-PLAN.md`, `README.md`, `PRD_Gripen_Flight_Simulator.md`, `Gripen_Simulator_Master_Spec.md`

---

## 5. Task Dependency and Implementation Order

```mermaid
flowchart TD
    T1["Task 1\nISA Atmosphere Fix\nFR-1.4"] --> T4["Task 4\nMach Pass-Through\nFR-1.2 Integration"]
    T2["Task 2\nFull Euler Equations\nFR-1.1"] --> T5["Task 5\nState Validation\nFR-1.1 continued"]
    T3["Task 3\nEnvelope Bounds &\nGimbal Lock\nFR-1.5 / FR-1.6"] --> T4
    T3 --> T5
    T5 --> T6["Task 6\nSub-Stepping Loop\nFR-1.5 / NFR-1.1"]
    T4 --> T6
```

**Recommended implementation sequence:**

1. **Task 1** (ISA fix) — self-contained, no dependencies, simplest change, validates quickly
2. **Task 2** (Euler equations) — touches `derivatives()` and config, must precede state validation
3. **Task 3** (Envelope bounds + gimbal lock) — also touches `derivatives()` and adds `FlightEnvelopeState`; do in same session as Task 2 to minimise merge conflicts
4. **Task 4** (Mach pass-through) — one-line change in `derivatives()`, confirms FR-4 integration point is ready
5. **Task 5** (State validation) — requires Task 2 (for empty weight in config) and Task 3 (for `FlightEnvelopeState`)
6. **Task 6** (Sub-stepping) — requires all prior tasks; integrates everything into the public API

---

## 6. Test Cases

Tests will be written as Python `unittest` test cases in a new file `test_flight_dynamics.py`.

| Test ID | FR Sub-Req | Description | Pass Criterion |
|---------|------------|-------------|----------------|
| T1-1a | FR-1.4 | ISA sea level conditions | T=288.15 K, P=101325 Pa, ρ=1.225 kg/m³ (±0.01%) |
| T1-1b | FR-1.4 | ISA tropopause (11,000 m) | ρ ≈ 0.3639 kg/m³ (±0.1%) |
| T1-1c | FR-1.4 | Negative altitude guard | `ValueError` raised |
| T1-1d | FR-1.4 | Altitude above 50,000 m | `ValueError` raised |
| T1-2a | FR-1.1 | Euler coupling — steady roll | Non-zero `q_dot` when `p>0, r>0, q=0` and moments are zero |
| T1-2b | FR-1.1 | Inertia loaded from config | `_inertia_tensor()` returns different values at full vs empty fuel |
| T1-2c | FR-1.1 | Inertia decreases with fuel burn | `Ixx` at empty < `Ixx` at full fuel |
| T1-3a | FR-1.5 / FR-1.6 | AoA clamp — high alpha | Input 90° → clamped to 80°, `aoa_clamped=True` |
| T1-3b | FR-1.5 / FR-1.6 | AoA clamp — negative alpha | Input -20° → clamped to -10°, `aoa_clamped=True` |
| T1-3c | FR-1.5 | Mach > 2.0 flag | `mach_exceeded=True` at V=700 m/s, sea level |
| T1-3d | FR-1.5 | Gimbal lock guard | `theta=89.9999°` → finite `psi_dot`, no NaN |
| T1-3e | FR-1.6 | Stall onset flag | `stall_onset=True` when alpha > `aoa_stall_clean_deg` |
| T1-4a | FR-1.2 | Mach passed correctly | `mach` in `calculate_forces_moments()` matches `derivatives()` value |
| T1-5a | FR-1.1 | Mass floor guard | Negative mass step → clamped to `empty_weight_kg`, warning logged |
| T1-5b | FR-1.1 | Altitude floor guard | Underground state → `z` clamped to 0.0, warning logged |
| T1-6a | NFR-1.1 | Sub-step count at 60 Hz | `update_frame(dt=1/60)` performs exactly `round(400/60)=7` RK4 steps |
| T1-6b | NFR-1.1 | Sub-step state matches manual | `update_frame` result matches 7× `rk4_step` result (within 1e-9) |
| T1-INT-1 | FR-1.1 to 1.6 | 10-second level flight | No NaN, mass decreasing, altitude stable ±5 m, forces balanced |

---

## 7. Risks and Mitigations

| Risk | Likelihood | Impact | Mitigation |
|------|------------|--------|------------|
| Euler coupling terms cause oscillation in existing test cases | Medium | Medium | Validate against FR-4-PLAN test T4-4a (pitch trim) — both must pass simultaneously |
| Inertia interpolation model is oversimplified for off-axis fuel tanks | Low | Low | Document as known limitation; the interpolation is between two config-defined boundary values — any future refinement adds more breakpoints without changing the interface |
| `rk4_step()` return type change (adding `FlightEnvelopeState`) breaks existing callers | Medium | High | `example_usage()` is the only external caller in the file — update it in the same commit. Add a migration note to `README.md`. |
| Gimbal lock epsilon may clip valid near-vertical flight | Low | Medium | The guard only suppresses `psi_dot`, not flight motion — the aircraft can still climb vertically; only heading rate is suppressed during the singularity frame |
| `_validate_state()` clamping masks a genuine physics bug | Low | High | Clamping always logs a `WARNING` — if tests pass but logs show repeated clamping, that indicates a model defect that must be investigated |
| Sub-step rounding (`round()` vs `int()`) produces one extra or missing step | Low | Low | Use `round()` not `int()` for the sub-step count; document the exact formula; test T1-6a confirms this explicitly |

---

## 8. Relationship to FR-4-PLAN

FR-1 and FR-4 share `physics_engine.py` as their implementation file. The following table clarifies ownership to prevent overlap.

| Code Location | FR-1-PLAN Owns | FR-4-PLAN Owns |
|---------------|---------------|----------------|
| `ISAAtmosphere.get_conditions()` | Yes — altitude guards, exponent fix | No |
| `AerodynamicsModel.calculate_forces_moments()` | No (signature only — Task 4) | Yes — all aero logic |
| `PhysicsEngine.derivatives()` — linear accelerations | Yes — gravity transform, mass protection | No |
| `PhysicsEngine.derivatives()` — angular accelerations | Yes — full Euler equations | No |
| `PhysicsEngine.derivatives()` — alpha/Mach computation | Yes — clamping, envelope flags | No |
| `PhysicsEngine.derivatives()` — call to aero model | Yes — pass mach (Task 4) | No |
| `PhysicsEngine.rk4_step()` | Yes — return type, validation | No |
| `PhysicsEngine.update_frame()` | Yes — new method | No |
| `AircraftConfig` dataclass | Shared — FR-1 adds inertia fields; FR-4 adds aero fields | Shared |

**Merge recommendation:** Implement FR-1 tasks first (Tasks 1–3 especially), then FR-4 tasks against the updated engine. This avoids merge conflicts on `derivatives()`.

---

## 9. Definition of Done

FR-1 is considered complete when:

- [ ] All six sub-requirements (FR-1.1 through FR-1.6) are implemented in `physics_engine.py`
- [ ] All 18 test cases in `test_flight_dynamics.py` pass, including the integration test T1-INT-1
- [ ] `gripen_config.json` contains inertia tensor keys for both the JAS-39C and JAS-39E variants
- [ ] `AircraftConfig` dataclass loads all new inertia fields from JSON
- [ ] `rk4_step()` returns `(StateVector, FlightEnvelopeState)` — no NaN can propagate silently
- [ ] `update_frame()` is the documented primary API for game-engine integration
- [ ] `example_usage()` runs without errors and uses `update_frame()`
- [ ] PRD NFR-1.1 is satisfied: physics loop operates at ≥400 Hz
- [ ] PRD NFR-2.1 is satisfied: level flight forces balance within 0.1% (test T1-INT-1)
- [ ] No `print()` used for diagnostics — `logging` module used throughout
- [ ] Code passes review against PEP 8, type hints, docstrings, and defensive coding criteria

---

## 10. Out of Scope for This Plan

The following are **not** part of FR-1 and will not be addressed here:

- Aerodynamic coefficient non-linearity implementation (FR-4 owns this)
- FCS control law implementation (FR-2)
- Propulsion model corrections (FR-3)
- Quaternion attitude representation (documented as a future upgrade gap in Section 11)
- GPU acceleration of the physics loop
- Visual rendering or game engine integration beyond the `update_frame()` API boundary
- Structural G-load enforcement (related to FR-1.5 structurally but belongs in FCS layer — FR-2)

---

## 11. Identified Plan Gaps and Suggested Resolutions

The following gaps were identified during plan review.

**Gap 1 — Quaternion Attitude (Long-Term):**  
The Euler angle formulation has a fundamental gimbal lock singularity at θ = ±90°. Task 3 provides a pragmatic guard, but the correct long-term solution is to replace the three Euler angles (`phi`, `theta`, `psi`) in `StateVector` with a quaternion `(w, x, y, z)`, using the quaternion kinematic equations which have no singularity. This is a significant structural change that affects all callers and coordinate transforms. *Suggestion: document this as a post-FR-1 upgrade (FR-1-UPGRADE-Q) and add a TODO comment in `derivatives()` flagging the known limitation.*

**Gap 2 — Cross-Product Inertia Terms ($I_{xy}$, $I_{xz}$, $I_{yz}$):**  
The full Euler equations for an asymmetric rigid body include off-diagonal inertia tensor terms. For an aircraft with bilateral symmetry (like the Gripen), $I_{xy}$ and $I_{yz}$ are approximately zero, but $I_{xz}$ (the product of inertia in the x-z plane) can be non-negligible for a swept-wing/canard configuration. Task 2 uses a diagonal tensor only. *Suggestion: add `ixz_kg_m2` to the config (defaulting to 0) and document that the full tensor will be used in a future revision, with a code comment marking where $I_{xz}$ would be applied.*

**Gap 3 — Controls Held Constant Across Sub-Steps:**  
`update_frame()` holds `controls` constant across all sub-steps within a visual frame. In reality, the FCS updates at 400 Hz and could change control surface commands within a frame. For FR-1 scope this is acceptable, but it means the FCS (FR-2) and physics (FR-1) loops must be interleaved when FR-2 is implemented. *Suggestion: document this limitation in `update_frame()` docstring, and add a note that FR-2 integration will require a callback-based design.*

**Gap 4 — No Trim Computation Utility:**  
The PRD test case TC-1 (Steady Level Flight) requires forces to sum to zero within 0.1% error. Finding the trim state (correct throttle and pitch for level flight at a given speed and altitude) requires an iterative solver. No trim utility exists. *Suggestion: add `PhysicsEngine.find_trim_state(altitude, airspeed)` as a separate task, using `scipy.optimize.fsolve` or a simple bisection, as part of the validation support tooling. This is needed to run test T1-INT-1 correctly.*

**Gap 5 — No AoA Rate-of-Change Limit:**  
The Gripen's FCS enforces limits on how fast alpha can change (to prevent structural overload). The current model allows instantaneous alpha changes limited only by the physics step size. *Suggestion: this is more correctly an FCS (FR-2) concern, but the physics engine should flag when `d(alpha)/dt` exceeds a threshold. Add an `alpha_rate_exceeded` field to `FlightEnvelopeState` as a placeholder, populated when the difference between successive alpha values exceeds a configurable limit.*

---

## 12. Approval

| Role | Name | Date | Decision |
|------|------|------|----------|
| Technical Lead | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |
| Project Manager | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |

---

*End of FR-1-PLAN.md*
