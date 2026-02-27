# FR-4: Aerodynamic Modeling — Implementation Plan

**Document:** FR-4-PLAN.md  
**Requirement Reference:** PRD_Gripen_Flight_Simulator.md §2.1 FR-4  
**Date:** 2026-02-17  
**Status:** Draft — Awaiting Approval  
**Classification:** Unclassified  
**Language:** Python 3.8+ (primary implementation target)

---

## 1. Requirement Summary

FR-4 requires the simulator to accurately model the unique aerodynamic characteristics of the Saab JAS 39 Gripen canard-delta configuration.

| Sub-Req | Description | Priority |
|---------|-------------|----------|
| FR-4.1 | Calculate lift: $L = \frac{1}{2}\rho v^2 S C_L$ | Critical |
| FR-4.2 | Model canard-generated vortex effects on main wing lift | Critical |
| FR-4.3 | Implement drag polar with compressibility (wave drag) | Critical |
| FR-4.4 | Calculate moment coefficients for pitch, roll, and yaw | Critical |
| FR-4.5 | Support ground effect modeling | High |
| FR-4.6 | Model control surface effectiveness across flight envelope | High |

---

## 2. Current State Assessment

A review of `physics_engine.py` and `gripen_config.json` reveals the following gap analysis against each sub-requirement.

### 2.1 Gap Analysis

| Sub-Req | Current State | Gap |
|---------|---------------|-----|
| FR-4.1 | `AerodynamicsModel.calculate_forces_moments()` computes lift correctly using $q_{bar} \cdot S \cdot C_L$, but $C_L$ has **no Mach-number dependency** | $C_L(M)$ compressibility correction (Prandtl-Glauert) is missing |
| FR-4.2 | A `vortex_factor` multiplier based on $\sin(2\alpha)^2$ exists | The factor is empirical and not tied to canard geometry or the config's `canard_vortex_lift_factor`. No separation between canard-induced and delta-wing baseline vortex lift |
| FR-4.3 | Drag polar uses $C_D = C_{D,0} + K \cdot C_L^2$ | **Wave drag `C_D_wave(M)` is entirely absent.** The config defines `induced_drag_factor_k` but there is no transonic/supersonic correction |
| FR-4.4 | Pitching moment uses a hard-coded comment `"# Simplified"` with a fixed `Cm = -0.8 * alpha - 15.0 * q`. Roll/yaw moments are placeholder coefficients with no physical grounding. `cm0`, `cm_alpha_per_rad`, and `cm_q` exist in config but are **not used** | Full aerodynamic derivative model (`Cm`, `Cl_beta`, `Cn_beta`, `Cl_p`, `Cn_r`, damping derivatives) must replace placeholders |
| FR-4.5 | **Not implemented anywhere** | Ground effect reduces induced drag when the aircraft is within one wingspan of the ground. Required for STOL accuracy |
| FR-4.6 | Control surface effectiveness is **constant** across all flight conditions | Effectiveness must degrade at high Mach (dynamic pressure reversal / hinge moment limits) and at post-stall alpha |

### 2.2 What Is Already Correct and Must Be Preserved

- The overall structure of `AerodynamicsModel.calculate_forces_moments()` is sound.
- The `ISAAtmosphere` class correctly provides $\rho$, $T$, and $P$ — these feed directly into FR-4.1.
- The `AircraftConfig` dataclass and JSON loading pipeline are correct.
- The RK4 integrator in `PhysicsEngine` is not part of FR-4 and must not be changed.
- All existing config keys in `gripen_config.json` must remain backward-compatible.

---

## 3. Implementation Plan

The plan is divided into **six focused implementation tasks**, one per sub-requirement. Each task modifies only `physics_engine.py` and, where new parameters are needed, adds new keys to `gripen_config.json`. No other file is changed.

All code will follow:
- PEP 8 style guide
- Type hints on all function signatures
- Defensive input validation (guard clauses)
- No silent failures — raise `ValueError` for out-of-envelope inputs where appropriate
- Docstrings on every new function (Google-style)

---

### Task 1 — FR-4.1: CL Compressibility Correction (Prandtl-Glauert)

**Objective:** Make $C_L$ a function of Mach number as well as $\alpha$ and control surface deflections.

**Mathematical Basis:**

Below the transonic regime (M < 0.8), the Prandtl-Glauert compressibility correction scales the incompressible lift curve slope:

$$C_{L,\alpha}(M) = \frac{C_{L,\alpha,\text{incomp}}}{\sqrt{1 - M^2}}$$

Above M = 0.8 a blended transition to the supersonic correction (Ackeret) will be applied. The correction is clamped to avoid division by zero near M = 1.0 using a practical limit of M ≤ 0.95 for subsonic formula and M ≥ 1.05 for supersonic.

**Changes to `physics_engine.py`:**

A new private static method `_prandtl_glauert_correction(mach: float) -> float` is added to `AerodynamicsModel`. It returns a scalar multiplier applied to `cl_alpha_per_rad` before computing $C_L$. The Mach number is already computed in `PhysicsEngine.derivatives()` and must be passed into `calculate_forces_moments()`.

**Signature change:**

```python
def calculate_forces_moments(
    self,
    state: StateVector,
    controls: ControlInputs,
    rho: float,
    mach: float          # <-- new parameter
) -> Tuple[Forces, Moments]:
```

**Config changes:** None required. Uses existing `cl_alpha_per_rad`.

**Validation criterion (from PRD NFR-2.1):** At M = 0.0, correction = 1.0 (no change). At M = 0.6, correction ≈ 1.25. At M = 0.8, correction ≈ 1.67 (capped before transonic divergence).

---

### Task 2 — FR-4.2: Canard Vortex Lift Model

**Objective:** Replace the empirical `vortex_factor` with a physically grounded canard-induced vortex lift calculation that uses the config-defined `canard_vortex_lift_factor` and canard geometry.

**Mathematical Basis:**

Vortex lift on a delta or canard-delta configuration can be approximated by the leading-edge suction analogy (Polhamus 1966):

$$C_{L,\text{vortex}} = K_v \cdot \sin(\alpha) \cdot \cos^2(\alpha)$$

Where $K_v$ is a configuration constant derived from the leading-edge sweep and is mapped here from the config's `canard_vortex_lift_factor`. The total lift coefficient is:

$$C_L = C_{L,\text{linear}} + C_{L,\text{vortex}}$$

The canard vortex effect on the main wing is modelled as an upwash that increases the effective local $\alpha$ seen by the main wing root. This is proportional to the canard area ratio $S_{canard}/S_{wing}$ and the canard deflection.

**Changes to `physics_engine.py`:**

A new private method `_canard_vortex_lift(alpha: float, delta_canard: float) -> float` is added to `AerodynamicsModel`. It returns an additive $\Delta C_L$ that is summed into the total $C_L$ after the linear term. The existing `vortex_factor` block is removed and replaced.

**New config keys required in `gripen_config.json` (additive, no existing keys changed):**

```json
"aerodynamics": {
    "polhamus_kv_coefficient": 1.8,
    "canard_upwash_factor": 0.15
}
```

**Validation criterion:** At $\alpha$ = 30° (0.524 rad), vortex lift should contribute approximately 15–25% of total $C_L$, consistent with published delta-wing data.

---

### Task 3 — FR-4.3: Drag Polar with Wave Drag

**Objective:** Add Mach-dependent wave drag $C_{D,wave}(M)$ to the drag polar.

**Mathematical Basis:**

The complete drag polar is:

$$C_D = C_{D,0} + K \cdot C_L^2 + C_{D,wave}(M)$$

Wave drag is zero below the drag divergence Mach number $M_{DD}$ (approximately 0.85 for the Gripen canard-delta), rises steeply through the transonic regime, and levels off supersonically. A simple polynomial / piecewise model:

$$C_{D,wave}(M) = \begin{cases} 0 & M \leq M_{DD} \\ C_{D,wave,\text{peak}} \cdot \left(\frac{M - M_{DD}}{M_{\text{peak}} - M_{DD}}\right)^2 & M_{DD} < M \leq M_{\text{peak}} \\ C_{D,wave,\text{peak}} & M > M_{\text{peak}} \end{cases}$$

Where $M_{DD}$ = 0.85, $M_{\text{peak}}$ = 1.05, $C_{D,wave,\text{peak}}$ = 0.025 (configurable).

**Changes to `physics_engine.py`:**

A new private static method `_wave_drag(mach: float, m_dd: float, cd_wave_peak: float) -> float` is added to `AerodynamicsModel`. It is called within `calculate_forces_moments()` and the result added to the drag coefficient.

**New config keys required:**

```json
"aerodynamics": {
    "mach_drag_divergence": 0.85,
    "cd_wave_peak": 0.025,
    "mach_wave_drag_peak": 1.05
}
```

**`AircraftConfig` dataclass additions:**

```python
mach_drag_divergence: float
cd_wave_peak: float
mach_wave_drag_peak: float
```

**Validation criterion:** $C_D$ at M = 0.5 must equal $C_{D,0} + K \cdot C_L^2$ (no wave drag contribution). At M = 1.0, $C_D$ must be noticeably higher. At M = 2.0, wave drag is constant at peak value.

---

### Task 4 — FR-4.4: Full Aerodynamic Moment Coefficient Model

**Objective:** Replace the placeholder moment calculations with the physically grounded coefficient model using config values.

**Mathematical Basis (from Master Spec §11.3):**

**Pitching moment:**
$$C_m = C_{m,0} + C_{m,\alpha} \cdot \alpha + C_{m,q} \cdot \frac{q \cdot \bar{c}}{2V}$$

**Rolling moment (lateral-directional):**
$$C_l = C_{l,\beta} \cdot \beta + C_{l,p} \cdot \frac{p \cdot b}{2V} + C_{l,\delta_a} \cdot \delta_a$$

**Yawing moment:**
$$C_n = C_{n,\beta} \cdot \beta + C_{n,r} \cdot \frac{r \cdot b}{2V} + C_{n,\delta_r} \cdot \delta_r$$

Where $\bar{c}$ is the mean aerodynamic chord, $b$ is the wingspan, $\beta$ is sideslip, $p$ is roll rate, $r$ is yaw rate.

**Changes to `physics_engine.py`:**

The moment block in `calculate_forces_moments()` is rewritten to use the equations above. The hard-coded coefficients are removed. The method already receives `state` (which carries $p$, $q$, $r$, $\beta$) and `controls`.

**New config keys required:**

```json
"aerodynamics": {
    "mean_aero_chord_m": 4.0,
    "cl_beta_per_rad": -0.12,
    "cl_p_per_rad": -0.35,
    "cl_delta_a_per_rad": 0.20,
    "cn_beta_per_rad": 0.10,
    "cn_r_per_rad": -0.15,
    "cn_delta_r_per_rad": 0.08
}
```

**New `AircraftConfig` fields:**

```python
mean_aero_chord_m: float
cm0: float
cm_alpha_per_rad: float
cm_q: float
cl_beta_per_rad: float
cl_p_per_rad: float
cl_delta_a_per_rad: float
cn_beta_per_rad: float
cn_r_per_rad: float
cn_delta_r_per_rad: float
```

Note: `cm0`, `cm_alpha_per_rad`, and `cm_q` already exist in the JSON but are **not currently loaded** into `AircraftConfig`. They will be added to the dataclass and loaded.

**Validation criterion:** In trimmed level flight with $\alpha$ ≈ 5°, $C_m$ must be approximately zero (trim condition). Positive $\beta$ must produce a positive restoring yaw moment (positive $C_{n,\beta}$).

---

### Task 5 — FR-4.5: Ground Effect Model

**Objective:** Implement a ground effect correction that reduces induced drag when the aircraft is near the ground.

**Mathematical Basis:**

The classical Wieselberger ground effect factor reduces the induced drag coefficient:

$$\phi_{GE} = \frac{(16 \cdot h/b)^2}{1 + (16 \cdot h/b)^2}$$

Where $h$ is the height above ground (m) and $b$ is the wingspan. When $\phi_{GE} < 1$ (i.e., the aircraft is near the ground), the effective induced drag factor becomes:

$$K_{GE} = K \cdot \phi_{GE}$$

Ground effect is only active when $h < b$ (within one wingspan of the ground), i.e., when altitude $< 8.4$ m for the Gripen C or $< 8.6$ m for the Gripen E.

Additionally, ground effect increases effective $C_L$ by up to ~10% at very low heights; this will be modelled as a small additive $\Delta C_L$ proportional to $(1 - \phi_{GE})$.

**Changes to `physics_engine.py`:**

A new private static method `_ground_effect_factors(altitude: float, wingspan: float, induced_drag_k: float) -> Tuple[float, float]` is added to `AerodynamicsModel`. It returns `(k_effective, delta_cl_ge)`. Both values are applied inside `calculate_forces_moments()` only when altitude < wingspan.

The altitude is available from `state.z` (already used in `derivatives()`). Wingspan is added to `AircraftConfig`.

**New config keys required:**

```json
"physical_properties": {
    "wingspan_m": 8.4
}
```

(Note: `wingspan_m` currently exists in the JSON as `wingspan_m` under `physical_properties` — it is already present but **not loaded** into `AircraftConfig`. It will be added to the dataclass.)

**`AircraftConfig` addition:**

```python
wingspan_m: float
```

**Validation criterion:** At altitude = 0.5 m with $b$ = 8.4 m, $\phi_{GE}$ ≈ 0.37, so $K_{GE}$ is approximately 37% of free-air value — a significant drag reduction consistent with published ground effect data.

---

### Task 6 — FR-4.6: Control Surface Effectiveness Across the Flight Envelope

**Objective:** Model the degradation of control surface effectiveness at high Mach numbers and post-stall alpha values.

**Mathematical Basis:**

Control effectiveness degrades in two regimes:

**High Mach (aeroelastic / hinge moment reversal):**  
Above a defined effectiveness reversal Mach ($M_{rev}$, ≈ 1.3), elevon effectiveness drops. A linear degradation factor is used:

$$\eta_{Mach}(\delta) = 1.0 - k_{rev} \cdot \max(0, M - M_{rev})$$

Clamped to a minimum of 0.3 (30% authority retained at maximum Mach).

**High Alpha (post-stall effectiveness loss):**  
Above the stall alpha ($\alpha_{stall,clean}$ = 28°), control surfaces enter separated flow. Effectiveness degrades as:

$$\eta_{\alpha} = \max(0.2, 1.0 - \frac{\alpha - \alpha_{stall}}{\alpha_{max,fcs} - \alpha_{stall}})$$

Where $\alpha_{max,fcs}$ = 80° (the PRD's maximum modelled AoA from FR-1.6).

**Total effectiveness multiplier:**

$$\eta_{total} = \eta_{Mach} \cdot \eta_{\alpha}$$

This scalar is applied to all control surface contribution terms ($C_{L,\delta_e}$, $C_{L,\delta_c}$, and all moment derivatives involving control inputs) before computing forces and moments.

**Changes to `physics_engine.py`:**

A new private static method `_control_effectiveness(mach: float, alpha_rad: float, aoa_stall_rad: float, m_rev: float) -> float` is added to `AerodynamicsModel`. It returns `eta_total`. This multiplier is applied to the control surface terms inside `calculate_forces_moments()`.

**New config keys required:**

```json
"aerodynamics": {
    "mach_effectiveness_reversal": 1.3,
    "effectiveness_reversal_gradient": 0.4
}
```

**Validation criterion:** At M = 0.5, $\alpha$ = 10°, effectiveness = 1.0 (full authority). At M = 1.5, effectiveness ≤ 0.92. At $\alpha$ = 40° (post-stall), effectiveness ≤ 0.6.

---

## 4. File Change Summary

| File | Change Type | Scope |
|------|-------------|-------|
| `physics_engine.py` | Modify | `AerodynamicsModel.calculate_forces_moments()` — add Mach parameter, rewrite moment block, call new sub-methods |
| `physics_engine.py` | Add | 5 new private static/instance methods in `AerodynamicsModel` |
| `physics_engine.py` | Modify | `AircraftConfig` dataclass — add ~12 new fields |
| `physics_engine.py` | Modify | `PhysicsEngine.__init__()` — load new config keys |
| `physics_engine.py` | Modify | `PhysicsEngine.derivatives()` — pass `mach` to `calculate_forces_moments()` |
| `gripen_config.json` | Add | New aero parameter keys under `aerodynamics` for both variants |
| `gripen_config.json` | No change | All existing keys retained (backward-compatible) |

**Files not touched:** `fcs_control_laws.cpp`, `radar_ew_simulation.py`, `README.md`, `PRD_Gripen_Flight_Simulator.md`, `Gripen_Simulator_Master_Spec.md`

---

## 5. Implementation Order and Dependencies

The tasks have the following dependency chain:

```mermaid
flowchart TD
    T1["Task 1\nCL Compressibility\n(FR-4.1)"] --> T2["Task 2\nCanard Vortex Lift\n(FR-4.2)"]
    T1 --> T3["Task 3\nWave Drag\n(FR-4.3)"]
    T2 --> T6["Task 6\nControl Effectiveness\n(FR-4.6)"]
    T3 --> T6
    T4["Task 4\nMoment Coefficients\n(FR-4.4)"] --> T6
    T5["Task 5\nGround Effect\n(FR-4.5)"]
```

**Recommended implementation sequence:**

1. Task 4 first (moment coefficients) — purely additive to `AircraftConfig`, no signature changes
2. Task 1 (compressibility) — introduces the `mach` parameter, touching the most call sites
3. Task 3 (wave drag) — depends on `mach` being in scope
4. Task 2 (vortex lift) — builds on corrected lift calculation
5. Task 6 (control effectiveness) — requires Mach and alpha both being correctly handled
6. Task 5 (ground effect) — can be done independently, but best validated last against STOL test cases

---

## 6. Test Cases Mapped to FR-4

Each sub-requirement has a corresponding validation test. Tests will be written as Python `unittest` test cases in a new file `test_aerodynamics.py`.

| Test ID | FR Sub-Req | Description | Pass Criterion |
|---------|------------|-------------|----------------|
| T4-1a | FR-4.1 | Lift at M=0 vs M=0.6, same alpha | CL at M=0.6 ≈ 1.25× CL at M=0 (±5%) |
| T4-1b | FR-4.1 | Lift equation output check | $L = \frac{1}{2}\rho v^2 S C_L$ within 0.1% |
| T4-2a | FR-4.2 | Vortex lift at high alpha | $\Delta C_L$ positive and non-zero at α = 30° |
| T4-2b | FR-4.2 | Vortex lift off at low alpha | $\Delta C_L$ ≈ 0 at α = 5° |
| T4-3a | FR-4.3 | Wave drag zero below M_DD | $C_{D,wave}$ = 0 at M = 0.8 |
| T4-3b | FR-4.3 | Wave drag peak at transonic | $C_{D,wave}$ ≈ 0.025 at M = 1.1 |
| T4-4a | FR-4.4 | Pitch trim check | $C_m$ ≈ 0 in trimmed level flight |
| T4-4b | FR-4.4 | Directional stability | Positive $C_n$ for positive sideslip $\beta$ |
| T4-5a | FR-4.5 | Ground effect activation | $K_{GE}$ < $K$ when altitude < wingspan |
| T4-5b | FR-4.5 | Ground effect off at altitude | $K_{GE}$ = $K$ when altitude > wingspan |
| T4-6a | FR-4.6 | Full effectiveness subsonic | $\eta_{total}$ = 1.0 at M=0.5, α=10° |
| T4-6b | FR-4.6 | Degraded effectiveness supersonic | $\eta_{total}$ < 1.0 at M=1.5 |
| T4-6c | FR-4.6 | Degraded effectiveness post-stall | $\eta_{total}$ < 0.7 at α=40° |

---

## 7. Risks and Mitigations

| Risk | Likelihood | Impact | Mitigation |
|------|------------|--------|------------|
| Prandtl-Glauert singularity near M=1.0 | Medium | High | Clamp Mach to ≤0.95 for subsonic formula; use blending between 0.90–1.05 |
| Vortex lift overestimate at very high alpha | Medium | Medium | Cap $C_{L,vortex}$ to a maximum value derived from config `cl_max_clean` |
| Ground effect altitude uses z from NED frame | Medium | Medium | Add explicit guard: only activate when `state.z` altitude is within valid range (0–wingspan) |
| New config keys missing from variant B if JSON is not updated | Medium | Low | Add validation in `PhysicsEngine.__init__()` using `dict.get()` with safe defaults |
| Backward compatibility broken by `mach` parameter addition | Low | High | All callers of `calculate_forces_moments()` are within `physics_engine.py` itself — verify all three call sites before merging |
| Numerical instability from compressibility correction near M=0 (division by near-zero) | Low | Medium | Guard: return 1.0 if M < 0.01 |

---

## 8. Definition of Done

FR-4 is considered complete when:

- [ ] All six sub-requirements (FR-4.1 through FR-4.6) are implemented in `physics_engine.py`
- [ ] All 13 test cases in `test_aerodynamics.py` pass
- [ ] `gripen_config.json` contains all new parameter keys for both the JAS-39C and JAS-39E variants
- [ ] `AircraftConfig` dataclass correctly loads all new parameters from JSON
- [ ] `example_usage()` in `physics_engine.py` runs without errors
- [ ] PRD NFR-2.1 is satisfied: flight dynamics match published Gripen data within 5% for steady level flight cases
- [ ] Code passes a review against PEP 8, type hints, docstrings, and defensive coding criteria
- [ ] No modifications to any file outside of `physics_engine.py` and `gripen_config.json`

---

## 9. Out of Scope for This Plan

The following are **not** part of FR-4 and will not be addressed here:

- FCS control law changes (FR-2) — even where they interact with aerodynamics (e.g., control surface deflections)
- Propulsion model changes (FR-3)
- Ground effect interaction with landing gear (FR-7) — the aerodynamic ground effect model is in scope; the gear mechanics are not
- Mach-dependent radar cross-section changes (FR-5/FR-6)
- Visual rendering of aerodynamic effects

---

## 10. Identified Plan Gaps and Suggested Resolutions

The following gaps were identified during plan review:

**Gap 1 — Transonic Blending (M = 0.90 to 1.05):**  
The Prandtl-Glauert formula breaks down as M → 1.0 and the Ackeret (supersonic) formula is not valid below M = 1.05. A smooth blending function (e.g., a sigmoid or cosine blend) must bridge this region. *Suggestion: implement a linear interpolation of the two corrections in the overlap zone.*

**Gap 2 — Sideslip Angle β in Existing Calculations:**  
`calculate_forces_moments()` currently computes $\beta$ but only uses it for $C_Y$ (side force). The Task 4 moment model requires $\beta$ for rolling and yawing moments — this is already available in the method, so no structural change is needed, but the implementation note must be explicit.

**Gap 3 — Mean Aerodynamic Chord Not in Config:**  
The pitching moment formula requires $\bar{c}$ (mean aerodynamic chord). This is not currently present in `gripen_config.json`. The plan includes adding it (Task 4, new config key `mean_aero_chord_m`). A default value of 4.0 m is reasonable for the Gripen C based on its geometry ($S$ = 30 m², $b$ = 8.4 m → $\bar{c}$ ≈ 3.57 m; using 4.0 m for MAC is conservative and documented). *Action: confirm and add to both variant configs.*

**Gap 4 — Canard Vortex Model Requires Sweep Angle:**  
The Polhamus leading-edge suction analogy is more accurate when parameterised with the leading-edge sweep angle. The Gripen's canard leading edge sweep is approximately 45° and the main delta sweep is approximately 58°. *Suggestion: add `canard_sweep_deg` and `wing_sweep_deg` to the config for both variants to support a future upgrade of the Polhamus coefficient.*

**Gap 5 — No Integration Test Covering All Six Sub-Requirements Together:**  
The individual test cases cover each sub-requirement in isolation, but a combined integration test (e.g., simulating a landing approach that exercises ground effect, vortex lift at high alpha, and alpha-degraded control effectiveness together) is not planned. *Suggestion: add a single integration test case `T4-INT-1` that simulates 5 seconds of approach flight at 50 m AGL and validates that forces and moments remain physically plausible throughout.*

---

## 11. Approval

| Role | Name | Date | Decision |
|------|------|------|----------|
| Technical Lead | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |
| Project Manager | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |

---

*End of FR-4-PLAN.md*
