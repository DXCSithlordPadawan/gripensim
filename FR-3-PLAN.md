# FR-3: Propulsion System — Implementation Plan

**Document:** FR-3-PLAN.md
**Requirement Reference:** PRD_Gripen_Flight_Simulator.md §2.1 FR-3
**Date:** 2026-02-17
**Verified Against:** `physics_engine.py` (2026-02-17), `gripen_config.json` (2026-02-17)
**Status:** Draft — Awaiting Approval
**Classification:** Unclassified
**Language:** Python 3.8+
**Primary Target File:** `physics_engine.py` (existing), `gripen_config.json` (existing)

---

## 1. Requirement Summary

FR-3 requires the simulator to model turbofan engine behaviour with thermodynamic accuracy across the full flight envelope, including both the Volvo RM12 (JAS-39C) and GE F414-GE-39E (JAS-39E) engine variants.

| Sub-Req | Description | Priority |
|---------|-------------|----------|
| FR-3.1 | Calculate net thrust as function of altitude, Mach number, and throttle position | Critical |
| FR-3.2 | Implement fuel consumption using TSFC (Thrust Specific Fuel Consumption) | Critical |
| FR-3.3 | Update aircraft centre of gravity dynamically based on fuel burn | High |
| FR-3.4 | Support engine variants: Volvo RM12 and GE F414-GE-39E | Critical |
| FR-3.5 | Model engine spool-up and spool-down dynamics | High |
| FR-3.6 | Implement temperature and pressure limits | High |

---

## 2. Current State Assessment

A full read of `physics_engine.py` (the complete `PropulsionModel` class and its caller `PhysicsEngine.derivatives()`) and both variant blocks in `gripen_config.json` was performed. The following gap analysis is grounded entirely in what the code and config currently contain.

### 2.1 Gap Analysis

| Sub-Req | Current State | Gap |
|---------|---------------|-----|
| FR-3.1 | `calculate_thrust()` applies `alt_factor = exp(-altitude / 10000.0)` and `mach_factor = 1.0 - 0.2*(M - 0.8) if M > 0.8 else 1.0`. Dry power computed as `0.6 x max_thrust_afterburner_kn`. | Three defects: (1) Exponential altitude decay with hard-coded 10,000 m scale height is physically wrong — correct model uses density ratio `(rho/rho_0)` raised to a thrust-lapse exponent. (2) The 60% hard-coded dry ratio ignores the actual `max_thrust_dry_kn` from config, which **exists in the JSON but is never mapped to `AircraftConfig`**. (3) Mach correction only activates above M = 0.8 and is monotonically decreasing — misses the ram recovery effect at low Mach and the correct supersonic inlet efficiency curve. |
| FR-3.2 | `fuel_flow = tsfc * thrust` is correctly structured. TSFC values for dry and afterburner are loaded from config. | Two defects: (1) TSFC is a fixed scalar — no variation with altitude or Mach. Real turbofan TSFC decreases at altitude (lower temperature gives better Brayton cycle efficiency). (2) At `throttle = 0`, both thrust and fuel flow become zero. This is physically impossible — a running engine always has idle thrust and idle fuel flow. `idle_thrust_kn` and `idle_fuel_flow_kg_s` are present in both variant configs but **never loaded into `AircraftConfig` or used**. |
| FR-3.3 | `mass_dot = -fuel_flow` correctly decrements total aircraft mass. | CG shift from fuel burn is **not modelled at all**. The Master Spec section 3 states the physics engine must recalculate moment of inertia as fuel levels fluctuate. FR-1-PLAN addresses the inertia tensor variation; this plan addresses the distinct propulsion responsibility: the **longitudinal CG shift** as internal fuel burns, which changes the pitching moment arm. No fuel tank CG positions exist in the config. |
| FR-3.4 | Both variants exist in config with distinct `engine_model` fields (`Volvo RM12`, `GE F414-GE-39E`) and different thrust, TSFC, spool, and TIT values. | `PhysicsEngine.__init__()` hard-codes `variant = data['variants'][0]` — always loading JAS-39C. `AircraftConfig` has no engine identity field. There is **no variant switching** mechanism and no way to select or verify which engine is active at runtime. |
| FR-3.5 | `spool_up_time_s` (4.0 s / 3.5 s) and `spool_down_time_s` (3.0 s / 2.5 s) are in both variant configs. | **Never loaded into `AircraftConfig` and never used.** Thrust responds instantaneously to throttle — there is no `N1` compressor speed state variable. `PropulsionModel` is a stateless class: it has no mutable instance variables, making it structurally incapable of tracking spool state across time steps. |
| FR-3.6 | `turbine_inlet_temp_max_k` (1650 K JAS-39C, 1850 K JAS-39E) is in both variant configs. | **Never loaded into `AircraftConfig` and never enforced.** No TIT calculation, no thermal limit check, no afterburner engagement guard, and no overheat warning of any kind. |

### 2.2 Config Keys Present but Not Loaded

The following keys exist in `gripen_config.json` for both variants under `propulsion` but are absent from `AircraftConfig` and therefore never used:

| Key | JAS-39C | JAS-39E | Used in code? |
|-----|---------|---------|---------------|
| `max_thrust_dry_kn` | 54.0 | 57.8 | Never loaded |
| `turbine_inlet_temp_max_k` | 1650 | 1850 | Never loaded |
| `spool_up_time_s` | 4.0 | 3.5 | Never loaded |
| `spool_down_time_s` | 3.0 | 2.5 | Never loaded |
| `idle_thrust_kn` | 4.5 | 5.0 | Never loaded |
| `idle_fuel_flow_kg_s` | 0.15 | 0.18 | Never loaded |

### 2.3 What Is Already Correct and Must Be Preserved

- The method signature `calculate_thrust(throttle, afterburner, altitude, mach)` is clean as a starting point. The return type will be extended, not replaced.
- The `fuel_flow = tsfc * thrust` pattern is the correct TSFC formula — the defect is in the inputs, not the formula structure.
- `mass_dot = -fuel_flow` in `derivatives()` is the correct integration of mass. The sign convention is correct.
- `Fx = aero_forces.fx + thrust` is correct — the Gripen has no thrust vectoring, so thrust is always along the body x-axis.
- The `afterburner: bool` in `ControlInputs` is sufficient for the Gripen's binary AB engagement model.
- Both variant propulsion blocks in `gripen_config.json` are correct and complete — no new top-level config structure is needed, only loading the existing unread keys.

---

## 3. Implementation Plan

The plan defines **six focused implementation tasks**, one per sub-requirement. All tasks modify only `physics_engine.py` and `gripen_config.json`. No other file is changed.

All code will follow:
- PEP 8 style guide
- Type hints on all function signatures
- Google-style docstrings on every new or modified method
- Defensive input validation with `ValueError` for out-of-contract inputs
- `logging` module for all diagnostic output — no `print()`
- No silent failures — limit violations surface as logged warnings or flags in the output dataclass

---

### Task 1 — FR-3.1: Thrust Model — Density-Ratio Altitude Lapse and Mach Correction

**Objective:** Replace the physically wrong exponential altitude decay and incomplete Mach correction with a thermodynamically grounded thrust lapse model.

**Mathematical Basis — Altitude Lapse:**

Turbofan net thrust variation with altitude is governed by the density ratio lapse:

```
F_n(h) = F_n,SL * (rho(h) / rho_0) ^ n_thrust
```

Where `rho(h)` is the ISA density at altitude from `ISAAtmosphere.get_conditions()`, `rho_0 = 1.225 kg/m3` (sea level), and `n_thrust` is the thrust-lapse exponent (approx 0.7-0.9 for turbofans). This replaces `exp(-h/10000)`. The density is already computable from the existing `ISAAtmosphere` class — no new dependency is needed.

**Mathematical Basis — Mach Correction (three-regime):**

```
f_Mach(M):
  Subsonic  (M <= 0.9):   1.0 + k_ram * M^2       (ram recovery increases thrust)
  Transonic (0.9-1.1):    linear blend
  Supersonic (M > 1.1):   k_super * (1.0 - k_inlet * (M - M_trans))
```

Result clamped to [0.3, 1.15] — floor prevents unrealistic thrust extinction; ceiling caps ram recovery.

**Dry thrust from config:**

Replace the hard-coded `0.6 x max_afterburner` ratio with the actual loaded `max_thrust_dry_kn`:

```python
if afterburner:
    thrust_sl = self.config.max_thrust_afterburner_kn * 1000.0
    tsfc = self.config.tsfc_afterburner
else:
    thrust_sl = self.config.max_thrust_dry_kn * 1000.0
    tsfc = self.config.tsfc_dry
```

**New `AircraftConfig` fields:**

```python
max_thrust_dry_kn: float
thrust_lapse_exponent: float
mach_ram_recovery_k: float
mach_subsonic_peak: float
mach_supersonic_transition: float
mach_supersonic_inlet_k: float
```

**New config keys required (both variants):**

```json
"propulsion": {
    "thrust_lapse_exponent": 0.75,
    "mach_ram_recovery_k": 0.04,
    "mach_subsonic_peak": 0.9,
    "mach_supersonic_transition": 1.1,
    "mach_supersonic_inlet_k": 0.15
}
```

**Changes to `physics_engine.py`:**
- `AircraftConfig` dataclass: add six new fields listed above
- `PhysicsEngine.__init__()`: load all six from config JSON
- `PropulsionModel.calculate_thrust()`: replace `alt_factor` and `mach_factor`
- Add private static method `PropulsionModel._mach_correction(mach, config) -> float`
- Add private static method `PropulsionModel._altitude_thrust_factor(rho, config) -> float`

**Validation criterion:** At sea level M = 0, thrust must equal `max_thrust_dry_kn x 1000` N (+-0.1%). At 10,000 m with `n_thrust = 0.75`, altitude factor approximately 0.483. At M = 0.5, Mach factor > 1.0. At M = 1.5, Mach factor < 1.0.

---

### Task 2 — FR-3.2: TSFC Altitude Correction and Idle Floor

**Objective:** Make TSFC altitude-dependent (higher altitude gives lower TSFC), and enforce an idle thrust and fuel flow floor so the engine never produces zero output while running.

**Mathematical Basis — TSFC Temperature Correction:**

TSFC improves at altitude due to lower inlet temperature, following the standard square-root-of-theta correction:

```
TSFC(h) = TSFC_SL * sqrt(T(h) / T_0)
```

Where `T(h)` is ISA temperature at altitude and `T_0 = 288.15 K`. At altitude `T(h) < T_0`, so TSFC decreases — the engine becomes more fuel-efficient. This is the standard turbofan performance correction used in aircraft performance analysis.

**Idle floor enforcement:**

```python
min_thrust    = self.config.idle_thrust_kn * 1000.0
min_fuel_flow = self.config.idle_fuel_flow_kg_s

thrust    = max(thrust_computed, min_thrust)
fuel_flow = max(tsfc_corrected * thrust, min_fuel_flow)
```

**New `AircraftConfig` fields** (keys already exist in JSON — loader update only):

```python
idle_thrust_kn: float
idle_fuel_flow_kg_s: float
```

**Signature change to `calculate_thrust()`:**

```python
def calculate_thrust(
    self,
    throttle: float,
    afterburner: bool,
    altitude: float,
    mach: float,
    temperature_k: float    # new: ISA temperature at current altitude
) -> Tuple[float, float]:
```

The temperature is already computed in `derivatives()` as `temp` at the very top of that method via `temp, press, rho = self.atmosphere.get_conditions(altitude)`. It is already in scope and only needs to be passed through — adding it to `calculate_thrust()` is a one-line change at the call site, no new computation required.

**Validation criterion:** `idle_thrust_kn x 1000` N must be the minimum returned thrust at `throttle = 0`. At 10,000 m (T approx 223 K), TSFC must be approximately `TSFC_SL * sqrt(223/288.15)` (approx 0.881 x TSFC_SL).

---

### Task 3 — FR-3.3: Dynamic CG Shift and PropulsionState Output

**Objective:** Track the longitudinal CG position as internal fuel burns, and introduce a structured `PropulsionState` dataclass as the propulsion model output.

**Mathematical Basis — CG Interpolation:**

```
x_CG(m_f) = x_CG_empty + (x_CG_full - x_CG_empty) * (m_f / m_f_max)
```

Where `m_f` is current internal fuel mass (`state.mass - config.empty_weight_kg`), `m_f_max` is `fuel_capacity_internal_kg`, and CG offsets are longitudinal distances in metres from the aircraft reference datum.

**Ownership boundary:**
- FR-3 owns: computing `cg_offset_m` from current fuel mass each step
- FR-1 owns: consuming `cg_offset_m` to adjust inertia tensor interpolation
- FR-4 owns: consuming `cg_offset_m` to adjust the pitching moment arm

**New `PropulsionState` dataclass:**

```python
@dataclass
class PropulsionState:
    """All outputs from the propulsion model each time step."""
    thrust_n: float              # Net thrust (N)
    fuel_flow_kg_s: float        # Fuel mass flow rate (kg/s)
    n1_fraction: float           # Normalised compressor speed [0.0, 1.0]
    tit_k: float                 # Estimated turbine inlet temperature (K)
    cg_offset_m: float           # Longitudinal CG offset from datum (m)
    afterburner_active: bool     # Whether AB is currently engaged
    at_tit_limit: bool           # True if TIT limit is approached
    at_idle: bool                # True if thrust is at idle floor
```

`calculate_thrust()` is renamed to `calculate_propulsion()` and returns `PropulsionState`. The caller in `derivatives()` is updated to unpack the dataclass fields.

**New config keys required (both variants):**

```json
"propulsion": {
    "cg_full_fuel_offset_m": 0.15,
    "cg_empty_fuel_offset_m": -0.08
}
```

Note: `fuel_capacity_internal_kg` is already in both variant `physical_properties` blocks but not loaded into `AircraftConfig`. It must be added to the dataclass and loader as part of this task.

**New `AircraftConfig` fields:**

```python
fuel_capacity_internal_kg: float
cg_full_fuel_offset_m: float
cg_empty_fuel_offset_m: float
```

**Changes to `physics_engine.py`:**
- New `PropulsionState` dataclass added at module level
- `PropulsionModel.calculate_thrust()` renamed to `calculate_propulsion()` and returns `PropulsionState`
- Add private method `PropulsionModel._cg_offset(mass_kg: float) -> float`
- `PhysicsEngine.derivatives()`: unpack `PropulsionState` instead of `(thrust, fuel_flow)` tuple

**Validation criterion:** CG offset equals `cg_full_fuel_offset_m` at full fuel, `cg_empty_fuel_offset_m` at empty, and moves monotonically between them as mass decreases.

---

### Task 4 — FR-3.4: Engine Variant Selection and Identity

**Objective:** Enable runtime selection of the JAS-39C (Volvo RM12) or JAS-39E (GE F414-GE-39E) engine variant.

**Current problem:**

`PhysicsEngine.__init__()` hard-codes `variant = data['variants'][0]`, always loading the JAS-39C. `AircraftConfig` carries no engine identity information.

**Solution:**

`PhysicsEngine.__init__()` accepts an optional `variant_index: int = 0` parameter. A new `engine_model: str` field is added to `AircraftConfig`. A self-consistency validation is run at load time: `max_thrust_dry_kn` must be strictly less than `max_thrust_afterburner_kn` — if violated, a `ValueError` is raised at construction, not at runtime.

**New `AircraftConfig` field:**

```python
engine_model: str    # e.g. "Volvo RM12" or "GE F414-GE-39E"
```

**No new config keys required** — all necessary data already exists in both variant blocks.

**Changes to `physics_engine.py`:**
- `AircraftConfig` dataclass: add `engine_model: str`
- `PhysicsEngine.__init__()`: add `variant_index: int = 0` parameter; load `engine_model`; add dry < AB thrust assertion
- `PropulsionModel.__init__()`: log the engine model name at `INFO` level on construction
- `example_usage()`: demonstrate both variants

**Validation criterion:** `PhysicsEngine('gripen_config.json', variant_index=0).config.engine_model` returns `"Volvo RM12"`. `variant_index=1` returns `"GE F414-GE-39E"`. Invalid thrust config raises `ValueError` at construction.

---

### Task 5 — FR-3.5: Engine Spool Dynamics (N1 State)

**Objective:** Model the engine's spool-up and spool-down lag so that thrust responds to throttle commands with realistic time constants.

**Mathematical Basis:**

The engine is modelled as a first-order lag on normalised compressor speed `N1` in [0.0, 1.0]:

```
dN1/dt = (N1_cmd - N1) / tau_spool

tau_spool = spool_up_time_s / ln(10)    if N1_cmd > N1
tau_spool = spool_down_time_s / ln(10)  if N1_cmd <= N1
```

Division by `ln(10) approx 2.303` converts "time to reach 90% of target" to the first-order time constant.

`N1_cmd = N1_idle + throttle * (1.0 - N1_idle)`

Actual thrust is then computed from N1 current, not directly from throttle:

```
F_n = F_n_max(h, M) * N1 ^ n_N1
```

**Critical note on N1 and RK4 integration:**

N1 must be integrated **once per physics step**, not four times across the four RK4 sub-evaluations. The correct implementation pre-integrates N1 at the top of `rk4_step()` before the four `derivatives()` calls, then holds `self._n1` fixed during all four evaluations. This avoids 4x over-integration. Validated by test T3-5e.

**Structural change — `PropulsionModel` becomes stateful:**

A `_n1: float` instance variable is added, initialised to `n1_idle_fraction` at construction.

**Signature change to `derivatives()`:**

```python
def derivatives(
    self,
    state: StateVector,
    controls: ControlInputs,
    dt: float               # new: time step for spool integration
) -> StateVector:
```

This change propagates to all four `derivatives()` calls inside `rk4_step()`.

**New `AircraftConfig` fields** (spool times already in JSON — loader update plus two new keys):

```python
spool_up_time_s: float
spool_down_time_s: float
n1_idle_fraction: float      # New config key
n1_thrust_exponent: float    # New config key
```

**New config keys required (both variants):**

```json
"propulsion": {
    "n1_idle_fraction": 0.55,
    "n1_thrust_exponent": 2.5
}
```

**Changes to `physics_engine.py`:**
- `PropulsionModel.__init__()`: add `self._n1: float` initialised from `config.n1_idle_fraction`
- `PropulsionModel.calculate_propulsion()`: integrate N1 via spool time constant; use N1 current to scale thrust
- Add private method `PropulsionModel._spool_step(n1_cmd: float, dt: float) -> float`
- `PhysicsEngine.rk4_step()`: pre-integrate N1 before the four `derivatives()` calls
- `PhysicsEngine.derivatives()`: add `dt` parameter; pass to `calculate_propulsion()`

**Validation criterion:** Starting at N1 = 0.55 (idle), commanding `throttle = 1.0` must produce `N1 >= 0.90` after `spool_up_time_s` seconds. Thrust must be strictly lower during spool-up than at steady-state for the same throttle position.

---

### Task 6 — FR-3.6: Turbine Inlet Temperature Limit and Afterburner Guard

**Objective:** Estimate turbine inlet temperature, enforce the TIT maximum limit, and add an afterburner engagement guard.

**Mathematical Basis — TIT Estimation:**

A practical linear approximation calibrated to the known TIT limits:

```
T_IT = T_IT_max * f_military * N1  +  T_IT_max * delta_f_AB * [1 if AB else 0]
```

Where `f_military` (`tit_military_fraction`) is TIT at 100% N1 without AB as fraction of max, and `delta_f_AB` (`tit_ab_delta_fraction`) is the fractional TIT rise from afterburner.

**Limit enforcement:**

When estimated TIT approaches `turbine_inlet_temp_max_k`:
- A `WARNING` is logged
- `PropulsionState.at_tit_limit = True`
- If TIT would exceed limit, N1 target is reduced to keep TIT at the limit

**Afterburner engagement guard:**

```python
if afterburner and tit_without_ab >= 0.95 * self.config.turbine_inlet_temp_max_k:
    afterburner = False  # Inhibit AB
    self._log.warning("Afterburner inhibited: TIT at limit")
```

**New `AircraftConfig` fields** (`turbine_inlet_temp_max_k` already in JSON — loader plus two new keys):

```python
turbine_inlet_temp_max_k: float
tit_military_fraction: float    # New config key
tit_ab_delta_fraction: float    # New config key
```

**New config keys required (both variants):**

```json
"propulsion": {
    "tit_military_fraction": 0.88,
    "tit_ab_delta_fraction": 0.14
}
```

**Changes to `physics_engine.py`:**
- `AircraftConfig` dataclass: add `turbine_inlet_temp_max_k`, `tit_military_fraction`, `tit_ab_delta_fraction`
- `PhysicsEngine.__init__()`: load all three fields; ensure `import logging` present
- `PropulsionModel.calculate_propulsion()`: compute `tit_k`, apply TIT limit and AB guard
- `PropulsionState.tit_k` and `at_tit_limit`: populated each step

**Validation criterion:** `tit_k` must be <= `tit_military_fraction x turbine_inlet_temp_max_k x 1.01` at mil power. Requesting AB when TIT at 96% of limit must return `afterburner_active = False` and log a warning. `tit_k` must be higher with AB than without at same N1.

---

## 4. File Change Summary

| File | Change Type | Location | Scope |
|------|-------------|----------|-------|
| `physics_engine.py` | Add | `PropulsionState` dataclass | New top-level dataclass (Task 3) |
| `physics_engine.py` | Modify | `AircraftConfig` dataclass | Add 19 new propulsion fields across Tasks 1-6 |
| `physics_engine.py` | Modify | `PropulsionModel.__init__()` | Add `self._n1`, `self._log`; log engine model (Tasks 4-6) |
| `physics_engine.py` | Modify | `PropulsionModel.calculate_thrust()` | Rename to `calculate_propulsion()`; full rewrite (all tasks) |
| `physics_engine.py` | Add | `PropulsionModel._altitude_thrust_factor()` | Private static method (Task 1) |
| `physics_engine.py` | Add | `PropulsionModel._mach_correction()` | Private static method (Task 1) |
| `physics_engine.py` | Add | `PropulsionModel._cg_offset()` | Private instance method (Task 3) |
| `physics_engine.py` | Add | `PropulsionModel._spool_step()` | Private instance method (Task 5) |
| `physics_engine.py` | Modify | `PhysicsEngine.__init__()` | Add `variant_index` param; load 19 new fields; variant validation (Task 4) |
| `physics_engine.py` | Modify | `PhysicsEngine.derivatives()` | Add `dt` param; unpack `PropulsionState`; pass `temperature_k` and `dt` (Tasks 2, 3, 5) |
| `physics_engine.py` | Modify | `PhysicsEngine.rk4_step()` | Pre-integrate N1; pass `dt` to all four `derivatives()` calls (Task 5) |
| `physics_engine.py` | Modify | `import` block | Add `import logging` (Task 6, also required by FR-1) |
| `physics_engine.py` | Modify | `example_usage()` | Demonstrate variant selection; inspect `PropulsionState` fields |
| `gripen_config.json` | Add | `propulsion` block (both variants) | 11 new keys (Tasks 1, 3, 5, 6); all additive |
| `gripen_config.json` | No change | All existing keys | Fully backward-compatible |

**Files not touched:** `fcs_control_laws.cpp`, `radar_ew_simulation.py`, `FR-1-PLAN.md`, `FR-2-PLAN.md`, `FR-4-PLAN.md`, `README.md`, `PRD_Gripen_Flight_Simulator.md`, `Gripen_Simulator_Master_Spec.md`

### 4.1 New `AircraftConfig` Fields Summary

| Field | Type | Source in JSON | Task | Pre-existing in JSON? |
|-------|------|----------------|------|-----------------------|
| `engine_model` | `str` | `propulsion.engine_model` | 4 | Yes |
| `max_thrust_dry_kn` | `float` | `propulsion.max_thrust_dry_kn` | 1 | Yes |
| `thrust_lapse_exponent` | `float` | `propulsion.thrust_lapse_exponent` | 1 | New |
| `mach_ram_recovery_k` | `float` | `propulsion.mach_ram_recovery_k` | 1 | New |
| `mach_subsonic_peak` | `float` | `propulsion.mach_subsonic_peak` | 1 | New |
| `mach_supersonic_transition` | `float` | `propulsion.mach_supersonic_transition` | 1 | New |
| `mach_supersonic_inlet_k` | `float` | `propulsion.mach_supersonic_inlet_k` | 1 | New |
| `idle_thrust_kn` | `float` | `propulsion.idle_thrust_kn` | 2 | Yes |
| `idle_fuel_flow_kg_s` | `float` | `propulsion.idle_fuel_flow_kg_s` | 2 | Yes |
| `fuel_capacity_internal_kg` | `float` | `physical_properties.fuel_capacity_internal_kg` | 3 | Yes |
| `cg_full_fuel_offset_m` | `float` | `propulsion.cg_full_fuel_offset_m` | 3 | New |
| `cg_empty_fuel_offset_m` | `float` | `propulsion.cg_empty_fuel_offset_m` | 3 | New |
| `spool_up_time_s` | `float` | `propulsion.spool_up_time_s` | 5 | Yes |
| `spool_down_time_s` | `float` | `propulsion.spool_down_time_s` | 5 | Yes |
| `n1_idle_fraction` | `float` | `propulsion.n1_idle_fraction` | 5 | New |
| `n1_thrust_exponent` | `float` | `propulsion.n1_thrust_exponent` | 5 | New |
| `turbine_inlet_temp_max_k` | `float` | `propulsion.turbine_inlet_temp_max_k` | 6 | Yes |
| `tit_military_fraction` | `float` | `propulsion.tit_military_fraction` | 6 | New |
| `tit_ab_delta_fraction` | `float` | `propulsion.tit_ab_delta_fraction` | 6 | New |

---

## 5. Task Dependency and Implementation Order

```mermaid
flowchart TD
    T4["Task 4\nVariant Selection\nFR-3.4"] --> T1["Task 1\nThrust Model\nFR-3.1"]
    T4 --> T2["Task 2\nTSFC & Idle Floor\nFR-3.2"]
    T4 --> T3["Task 3\nCG Shift & PropulsionState\nFR-3.3"]
    T1 --> T5["Task 5\nSpool Dynamics\nFR-3.5"]
    T2 --> T5
    T3 --> T5
    T5 --> T6["Task 6\nTIT Limits\nFR-3.6"]

    style T4 fill:#2563eb,color:#fff
    style T1 fill:#16a34a,color:#fff
    style T2 fill:#16a34a,color:#fff
    style T3 fill:#16a34a,color:#fff
    style T5 fill:#9333ea,color:#fff
    style T6 fill:#dc2626,color:#fff
```

**Recommended implementation sequence:**

1. **Task 4** (Variant selection) — smallest change; fixes hard-coded `variants[0]`; must be first so all other tasks load the correct variant
2. **Task 3** (PropulsionState + CG) — introduces the `PropulsionState` dataclass all later tasks populate; rename `calculate_thrust()` to `calculate_propulsion()` now to avoid a second rename later
3. **Task 1** (Thrust model) — replaces altitude and Mach correction formulas; uses `PropulsionState` from Task 3
4. **Task 2** (TSFC + idle floor) — adds `temperature_k` parameter to `calculate_propulsion()` and applies idle enforcement
5. **Task 5** (Spool dynamics) — makes `PropulsionModel` stateful; adds `dt` parameter; must follow all prior model changes being stable
6. **Task 6** (TIT limits) — final layer; depends on N1 state from Task 5 to estimate TIT

---

## 6. Test Cases

Tests will be written as Python `unittest` test cases in a new file `test_propulsion.py`.

| Test ID | FR Sub-Req | Description | Pass Criterion |
|---------|------------|-------------|----------------|
| T3-1a | FR-3.1 | Sea-level thrust at full throttle, no AB | Returns `max_thrust_dry_kn x 1000` N (+-0.1%) |
| T3-1b | FR-3.1 | Afterburner thrust at sea level | Returns `max_thrust_afterburner_kn x 1000` N (+-0.1%) |
| T3-1c | FR-3.1 | Altitude lapse factor at 10,000 m | Factor approx 0.483 with `n_thrust = 0.75` (+-1%) |
| T3-1d | FR-3.1 | Ram recovery at M = 0.5 | Mach factor > 1.0 |
| T3-1e | FR-3.1 | Thrust decrease at M = 1.5 | Mach factor < 1.0 |
| T3-1f | FR-3.1 | Dry thrust uses loaded value not 60% | Thrust at throttle=1, no AB != `0.6 x max_thrust_ab x 1000` |
| T3-2a | FR-3.2 | Idle thrust floor at throttle zero | Thrust = `idle_thrust_kn x 1000` N |
| T3-2b | FR-3.2 | Idle fuel flow floor | Fuel flow >= `idle_fuel_flow_kg_s` at throttle = 0 |
| T3-2c | FR-3.2 | TSFC improves at altitude | `tsfc_eff(10000 m)` < `tsfc_eff(0 m)` for same throttle |
| T3-3a | FR-3.3 | CG at full fuel | `cg_offset_m == cg_full_fuel_offset_m` at max internal fuel |
| T3-3b | FR-3.3 | CG at zero fuel | `cg_offset_m == cg_empty_fuel_offset_m` at empty weight |
| T3-3c | FR-3.3 | CG moves monotonically | CG offset moves monotonically from full to empty |
| T3-4a | FR-3.4 | JAS-39C loads RM12 | `config.engine_model == "Volvo RM12"` at `variant_index=0` |
| T3-4b | FR-3.4 | JAS-39E loads F414 | `config.engine_model == "GE F414-GE-39E"` at `variant_index=1` |
| T3-4c | FR-3.4 | Variants have different thrust | JAS-39E `max_thrust_dry_kn` > JAS-39C |
| T3-4d | FR-3.4 | Invalid thrust config rejected | `ValueError` if `max_thrust_dry_kn >= max_thrust_afterburner_kn` |
| T3-5a | FR-3.5 | Spool-up reaches 90% in spool_up_time | N1 >= 0.90 after `spool_up_time_s` seconds from idle |
| T3-5b | FR-3.5 | Spool-down reaches idle in spool_down_time | N1 <= 0.60 after `spool_down_time_s` seconds from full power |
| T3-5c | FR-3.5 | Thrust lags throttle step | Thrust at t = 0.5 s after step < steady-state thrust |
| T3-5d | FR-3.5 | N1 bounded | `n1_fraction` in [0.0, 1.0] at all times |
| T3-5e | FR-3.5 | N1 integrated once per step | N1 advance per `rk4_step()` equals one spool step, not four |
| T3-6a | FR-3.6 | TIT within limit at mil power | `tit_k <= tit_military_fraction x turbine_inlet_temp_max_k x 1.01` |
| T3-6b | FR-3.6 | TIT higher with AB | `tit_k(AB=True) > tit_k(AB=False)` at same N1 |
| T3-6c | FR-3.6 | AB inhibited at TIT limit | `afterburner_active = False` when TIT at 96% of limit |
| T3-6d | FR-3.6 | TIT limit flag and warning | `at_tit_limit = True` and WARNING logged when limit approached |
| T3-INT-1 | All | 60-second full-power climb | Mass decreasing monotonically; N1 stable at 1.0; TIT below limit throughout |
| T3-INT-2 | All | Throttle chop from AB to idle | Spool-down visible; thrust never zero; fuel flow at idle floor |

---

## 7. Risks and Mitigations

| Risk | Likelihood | Impact | Mitigation |
|------|------------|--------|------------|
| `derivatives()` signature change (`dt` param) breaks `rk4_step()` internal calls | Medium | Medium | All four `derivatives()` calls are within `rk4_step()` in the same file — single search-replace. Update `example_usage()` in the same commit. |
| `calculate_thrust()` rename to `calculate_propulsion()` conflicts with FR-1-PLAN Task 4 | Medium | Low | FR-1-PLAN Task 4 adds the `mach` param to the same call — plan both changes in the same implementation session. |
| N1 over-integrated across four RK4 sub-evaluations | High | Medium | Pre-integrate N1 once in `rk4_step()` before the four `derivatives()` calls; hold N1 constant during evaluations. Validated by test T3-5e. |
| CG offset model is linear — real fuel sequencing is non-linear | Low | Medium | Documented as a known simplification. Values are tunable via config without code changes. |
| TIT estimation model is linear — may not match real engine accurately | Medium | Medium | Model is tunable via `tit_military_fraction` and `tit_ab_delta_fraction`. Log TIT estimate for validation. |
| Thrust lapse exponent sensitivity — wrong value significantly affects performance | Medium | High | Default 0.75 is mid-range for turbofans. Test T3-1c has an explicit tolerance. Flag as a calibration parameter in config comments. |

---

## 8. Relationship to Other Plans

| Plan | Interaction with FR-3 |
|------|----------------------|
| FR-1-PLAN | FR-1 Task 2 consumes `PropulsionState.cg_offset_m` to interpolate the inertia tensor. FR-1 and FR-3 both require adding `dt` to `derivatives()` — implement together to avoid a double-edit conflict. Recommended joint implementation order: FR-3 Tasks 4, 3, 1, 2 then FR-1 Tasks 1, 2 then FR-3 Tasks 5, 6 then FR-1 Tasks 3-6. |
| FR-4-PLAN | FR-4 Task 4 (pitching moment coefficients) uses the pitching moment arm which depends on CG position. `PropulsionState.cg_offset_m` is the interface — FR-4 reads it as an additional field, no structural change to FR-4 required. |
| FR-2-PLAN | `PropulsionState.n1_fraction` and `at_tit_limit` are useful FCS inputs. The FR-2 `FCSInput` dataclass should include `engine_n1: float` and `engine_tit_limit: bool` populated from `PropulsionState`. This is a one-field addition to `FCSInput` in `fcs.py` — no structural change to the FCS architecture. |

### 8.2 FR-2 Back-Reference

FR-2-PLAN Section 8 notes that `FCSInput` in `fcs.py` should include `engine_n1: float` and `engine_tit_limit: bool` drawn from `PropulsionState`. The interface point is: after each `rk4_step()` completes, the calling loop extracts `prop_state.n1_fraction` and `prop_state.at_tit_limit` and populates them into the `FCSInput` structure for the next FCS update cycle. No change to `fcs.py` architecture is required — this is a data-wiring responsibility of the integration loop.

---

### 8.1 The `derivatives()` Co-Edit Problem

Both FR-1-PLAN (Task 5) and FR-3-PLAN (Task 5) require adding a `dt` parameter to `PhysicsEngine.derivatives()`. Both plans also add fields to `AircraftConfig`. These must be implemented together or in immediate sequence to avoid merge conflicts. Recommended order:

1. FR-3 Task 4 (variant selection — no signature changes)
2. FR-3 Task 3 (PropulsionState introduction)
3. FR-1 Task 2 (full Euler equations — touches `derivatives()`)
4. FR-3 Tasks 1, 2, 5, 6 (propulsion improvements, `dt` added to `derivatives()`)
5. FR-1 Tasks 3-6 (remaining FR-1 tasks)
6. FR-4 all tasks (aero improvements on the completed engine and physics baseline)

---

## 9. New Config Keys Summary

All keys below are additive. No existing keys changed or removed.

| JSON Path | Key | JAS-39C Default | JAS-39E Default | Purpose |
|-----------|-----|-----------------|-----------------|---------|
| `propulsion` | `thrust_lapse_exponent` | 0.75 | 0.77 | Density-ratio thrust lapse power |
| `propulsion` | `mach_ram_recovery_k` | 0.04 | 0.045 | Ram recovery coefficient (subsonic) |
| `propulsion` | `mach_subsonic_peak` | 0.9 | 0.9 | Mach at peak subsonic thrust |
| `propulsion` | `mach_supersonic_transition` | 1.1 | 1.1 | Mach at supersonic regime start |
| `propulsion` | `mach_supersonic_inlet_k` | 0.15 | 0.12 | Supersonic inlet loss gradient |
| `propulsion` | `cg_full_fuel_offset_m` | 0.15 | 0.18 | CG offset (m) at full internal fuel |
| `propulsion` | `cg_empty_fuel_offset_m` | -0.08 | -0.10 | CG offset (m) at empty tanks |
| `propulsion` | `n1_idle_fraction` | 0.55 | 0.55 | Normalised idle compressor speed |
| `propulsion` | `n1_thrust_exponent` | 2.5 | 2.4 | N1-to-thrust power law exponent |
| `propulsion` | `tit_military_fraction` | 0.88 | 0.87 | TIT at mil power as fraction of max |
| `propulsion` | `tit_ab_delta_fraction` | 0.14 | 0.15 | TIT rise from AB as fraction of max |

---

## 10. Definition of Done

FR-3 is considered complete when:

- [ ] All six sub-requirements (FR-3.1 through FR-3.6) are implemented in `physics_engine.py`
- [ ] All 27 test cases in `test_propulsion.py` pass, including both integration tests
- [ ] `gripen_config.json` contains all 11 new propulsion keys for both variants
- [ ] `AircraftConfig` dataclass loads all 19 new/upgraded propulsion fields from JSON
- [ ] `calculate_thrust()` renamed to `calculate_propulsion()` and returns `PropulsionState`
- [ ] `PropulsionState` exposes all 8 fields: `thrust_n`, `fuel_flow_kg_s`, `n1_fraction`, `tit_k`, `cg_offset_m`, `afterburner_active`, `at_tit_limit`, `at_idle`
- [ ] `PropulsionModel` is stateful — `self._n1` persists across calls
- [ ] N1 integrated exactly once per `rk4_step()` call, not four times
- [ ] `PhysicsEngine.__init__()` accepts `variant_index` parameter
- [ ] `derivatives()` accepts `dt` parameter
- [ ] Dry thrust uses `max_thrust_dry_kn` from config — hard-coded 60% ratio is removed
- [ ] Idle floor applied — zero thrust and zero fuel flow are impossible with a running engine
- [ ] TIT estimated and enforced — afterburner inhibited at limit
- [ ] `import logging` present; no `print()` calls in propulsion code
- [ ] `example_usage()` updated to demonstrate variant selection and inspect `PropulsionState`
- [ ] No modifications to any file other than `physics_engine.py` and `gripen_config.json`

---

## 11. Out of Scope for This Plan

- Autothrottle control logic (FR-7) — consumes thrust output, does not produce it
- Inlet geometry and variable intake modelling beyond the Mach correction factor
- Engine health monitoring / FADEC simulation beyond TIT limiting
- Three-stage afterburner zone modelling (RM12 has three AB zones; plan uses binary AB)
- Fuel tank sequencing logic (multi-tank draw-down order)
- External fuel tank modelling (`fuel_capacity_external_kg` is in config but out of scope)
- Weapons jettison effects on CG
- Engine restart procedures from flame-out

---

## 12. Identified Plan Gaps and Suggested Resolutions

**Gap 1 — Ram Drag (Inlet Momentum Drag) Not Modelled:**
At speed, the engine intake accelerates free-stream air, consuming momentum. This ram drag subtracts from gross thrust to give net thrust. At Mach 1.5, ram drag can be 5-10% of gross thrust. *Suggestion: add a ram drag term `F_ram = mdot_air x V_inf` subtracted from gross thrust, where `mdot_air` is estimated from inlet area and density. Requires only an `inlet_area_m2` config key added to `physical_properties`.*

**Gap 2 — N1 Over-Integration in RK4 (Structural Risk):**
Each `rk4_step()` calls `derivatives()` four times. If `_spool_step()` runs inside `derivatives()`, N1 advances 4x per physics step. The correct approach — pre-integrating N1 once per `rk4_step()` before the four derivative evaluations — is documented in Task 5 and validated by test T3-5e, but requires careful implementation discipline. This is the highest-priority structural risk in the plan.

**Gap 3 — No Specific Excess Power Validation Utility:**
The Master Spec section 7.2 requires propulsion upgrades to be validated via Specific Excess Power `P_s = (T - D) x V / W`. No utility method exists for this. *Suggestion: add `PhysicsEngine.specific_excess_power(state, controls) -> float` as a diagnostic utility method needed for test T3-4c.*

**Gap 4 — Afterburner Staging:**
The Volvo RM12 uses three afterburner zones. The `afterburner: bool` models only binary AB. *Suggestion: document `afterburner_stage: int` (0-3) as a future config extension. For FR-3 scope, binary `bool` remains as the interface.*

**Gap 5 — External Fuel Not Tracked in CG Model:**
`fuel_capacity_external_kg` (1700 kg JAS-39C, 2500 kg JAS-39E) is in config but the CG model only tracks internal fuel. *Suggestion: add `fuel_external_kg: float` as a future `PropulsionState` field. For FR-3 scope, only internal fuel is tracked.*

**Gap 6 — TSFC Mach Dependency Not Included:**
The plan adds altitude-based TSFC correction only. Real TSFC also varies with Mach (ram compression affects thermal efficiency). *Suggestion: add a Mach TSFC correction factor `tsfc_mach_k` as a config key; apply as `TSFC_eff = TSFC(h) x (1 + tsfc_mach_k x M^2)`. Deferred to keep Task 2 minimal.*

**Gap 7 — Specific Excess Power not cross-referenced to FR-4:**
The Master Spec §7.2 validation table defines Specific Excess Power as `P_s = (T - D) × V / W`. `T` comes from `PropulsionState.thrust_n`, `D` from the FR-4 aero drag model, `V` from `StateVector`, and `W` from `state.mass × G_ACCEL`. All inputs are available post-FR-3 and post-FR-4 implementation. *Suggestion: implement `PhysicsEngine.specific_excess_power(state, prop_state, aero_state) -> float` as a joint validation utility referencing both `PropulsionState` and the aero force outputs, created during or after the FR-4 implementation phase.*

---

## 13. Approval

| Role | Name | Date | Decision |
|------|------|------|----------|
| Technical Lead | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |
| Project Manager | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |

---

*End of FR-3-PLAN.md*
