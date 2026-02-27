# FR-6: Electronic Warfare System — Implementation Plan

**Document:** FR-6-PLAN.md
**Requirement Reference:** PRD_Gripen_Flight_Simulator.md §2.1 FR-6
**Date:** 2026-02-17
**Verified Against:**
- `radar_ew_simulation.py` (2026-02-17) — read in full; primary reference design
- `gripen_config.json` (2026-02-17) — read in full; EW keys identified per variant
- `PRD_Gripen_Flight_Simulator.md` (2026-02-17) — read in full; FR-6 sub-requirements confirmed
- `Gripen_Simulator_Master_Spec.md` (2026-02-17) — read in full; §4, §6 provide mathematical basis
- `FR-5-PLAN.md` (2026-02-17) — read in full; defines `SensorSuite.own_rcs_m2` and `ThreatType` interfaces consumed here
**Verification Status:** All gap claims and code references confirmed against source files. No speculation.
**Status:** Draft — Awaiting Approval
**Classification:** Unclassified
**Language:** Python 3.8+
**Primary Target File:** `electronic_warfare.py` (new file)
**Secondary Target:** `gripen_config.json` (existing — additive keys only)

---

## 1. Requirement Summary

FR-6 requires the simulator to model the full offensive and defensive electronic warfare suite
of the JAS 39 Gripen. This covers noise jamming physics, DRFM deception jamming, radar warning
receiver (RWR) threat detection and classification, chaff and flare countermeasure dispensing,
and quantified jamming effectiveness.

| Sub-Req | Description | Priority |
|---------|-------------|----------|
| FR-6.1 | Implement noise jamming with burn-through range calculation | High |
| FR-6.2 | Model Digital Radio Frequency Memory (DRFM) deception jamming | High |
| FR-6.3 | Calculate range/velocity gate steal effects | High |
| FR-6.4 | Simulate Radar Warning Receiver (RWR) functionality | High |
| FR-6.5 | Model countermeasure dispensing (chaff and flare) | High |
| FR-6.6 | Calculate jamming effectiveness based on power and bandwidth ratios | High |

**Scope boundary with FR-5:**
FR-5 owns all sensor physics — what the aircraft *sees*. FR-6 owns all electronic warfare
effects — noise output, deception, threat awareness, and self-protection. The `SensorSuite`
class from FR-5 (`sensors.py`) provides `own_rcs_m2` to FR-6; FR-6 provides `RWRContact`
list back to FR-5's `generate_display_output()`. Neither module directly imports the other's
internal classes — they communicate through the `EWState` dataclass defined in Section 3.3.

**Gripen EW Suite context:**
The JAS 39E uses the Saab Electronic Warfare Suite, designated the MFS (Multi-Function
System). It includes a fully integrated DRFM jammer, RWR with 360° coverage, and a
countermeasure dispensing system. The JAS 39C carries a simpler pod-based EW suite with
limited DRFM capability. Both variants are fully covered by this plan via the variant-keyed
configuration.

---

## 2. Current State Assessment

A full read of `radar_ew_simulation.py` was performed. The following assessment is grounded
entirely in that file's actual contents.

### 2.1 What Is Already Implemented

`radar_ew_simulation.py` contains three classes relevant to FR-6:

| Class | Methods Present | Assessment |
|-------|-----------------|------------|
| `ElectronicWarfare` | `calculate_burn_through_range()`, `generate_deception_signal()`, `assess_jamming_effectiveness()` | Mathematically correct burn-through equation. Deception signal creates a range offset and a fixed Doppler shift. Effectiveness model is present but has defects (see §2.2). |
| `RadarWarningReceiver` | `detect_emissions()`, `_calculate_signal_strength()`, `_classify_threat()`, `get_highest_priority_threat()` | Basic framework present. Threat library hard-coded. Bearing defect present. Priority sort present. |
| (No class) | Chaff/flare: **not present** | No `CountermeasureSystem`, no chaff bloom model, no flare model. |

### 2.2 Gap Analysis

| Sub-Req | Current State in `radar_ew_simulation.py` | Gap |
|---------|-------------------------------------------|-----|
| **FR-6.1** Noise jamming / burn-through | `calculate_burn_through_range()` correctly implements: `R_bt = sqrt((P_t * G * sigma) / (P_j * G_j * (B_r / B_j)))` using `self.params.jammer_bandwidth_hz` and passed-in radar parameters. | **Two defects:** (1) `assess_jamming_effectiveness()` hard-codes `50e6 Hz` as the radar bandwidth instead of using the passed-in (or threat-specific) bandwidth — all burn-through calculations are wrong unless the threat radar happens to be exactly 50 MHz wide. (2) `EWParameters` and `RadarParameters` are constructed from literals in `example_usage()` — no connection to `gripen_config.json`. The JSON keys `ew_jamming_power_w`, `ew_drfm_capable`, and the radar parameters are never read by the EW module. |
| **FR-6.2** DRFM deception jamming | `generate_deception_signal()` exists: computes a retransmit time by adding a hard-coded `delay_s = 2000.0 / SPEED_OF_LIGHT` (creating a ~1 km range offset) and a hard-coded Doppler shift of `200 Hz`. Returns `(retransmit_time, doppler_shift)`. DRFM capability gated on `params.drfm_capable`. | **Three defects:** (1) Range offset is hard-coded to 1 km — not configurable, not variable over time (a real DRFM progressively walks the gate). (2) Doppler shift is hard-coded to 200 Hz — not derived from a target velocity model. (3) The function accepts `incoming_pulse_time` but returns only timing/frequency values — there is no model of the *ghost target* as a `Target` object that the radar would actually detect, so the deception has no effect on `RadarSystem.detect_targets()`. |
| **FR-6.3** Range/velocity gate steal | Partially present in `generate_deception_signal()` as time delay and frequency shift. | **Two gaps:** (1) Gate walk — progressive delay increase from initial lock to pull the enemy radar gate away — is not implemented; the delay is static per call. (2) Velocity gate steal — progressive frequency walk — is not implemented; the 200 Hz offset is static. The PRD requires *gate steal*, which by definition is a dynamic capture-and-walk sequence, not a static offset. |
| **FR-6.4** RWR functionality | `RadarWarningReceiver` framework present. `detect_emissions()` computes bearing (world azimuth — defect, see below), signal strength (simplified free-space path loss), and threat type from threat library. `get_highest_priority_threat()` sorts by type priority and signal strength. | **Four defects:** (1) `RWRContact.bearing` is computed as world azimuth `arctan2(dy, dx)` — **not relative to own nose** as the PRD requires. (2) Threat library is hard-coded inline in `_load_threat_library()` — not configurable from `gripen_config.json`. (3) `ew_rwr_bands` in the config (`["C", "X", "Ku"]` for JAS-39C and `["C", "X", "Ku", "Ka"]` for JAS-39E) is never read — variant-specific RWR band coverage is ignored. (4) No RWR scan azimuth model — in reality, an RWR has 360° coverage via multiple antennas and reports contacts from any direction, but the config key `ew_rwr_bands` implies frequency-band gating which is absent. |
| **FR-6.5** Countermeasure dispensing | **Not implemented.** | No `CountermeasureSystem` class, no chaff bloom model, no flare seduction model, no dispenser magazine count. The config has no countermeasure keys at all — all new. |
| **FR-6.6** Jamming effectiveness calculation | `assess_jamming_effectiveness()` exists: computes ratio of burn-through range to threat range and clips to `[0, 1]`. | **One defect:** Hard-codes `50e6 Hz` radar bandwidth as noted in FR-6.1. Otherwise the logic is sound. Needs to accept the actual threat radar bandwidth as a parameter. |

### 2.3 Additional Defects Found in Existing Code

| Location | Defect | Severity |
|----------|--------|----------|
| `RWRContact.bearing` | World azimuth, not nose-relative. PRD specifies "degrees from nose." | High — wrong values reported to pilot/display |
| `assess_jamming_effectiveness()` | Hard-codes `50e6` Hz radar bandwidth | High — produces incorrect effectiveness for all real threats |
| `_classify_threat()` | Returns `ThreatType.UNKNOWN` if no library match, but also returns `UNKNOWN` for any missile below 5000 Hz PRF | Medium — false classification possible |
| `_calculate_signal_strength()` | Uses hard-coded `10e9` Hz (10 GHz) in the path loss formula regardless of `emitter_frequencies[i]` | Medium — signal strength calculation is frequency-independent |
| `generate_deception_signal()` | `delay_s` default is `2000.0 / SPEED_OF_LIGHT` which produces 6.7 microseconds — this is correct for ~1 km, but the docstring says "~1km range offset" without documenting what configures the magnitude | Low — documentation gap |
| `EWParameters` | `jammer_gain_db` is stored but `jammer_gain_linear` is computed in `__init__`. No validation that `jammer_gain_db >= 0` | Low — defensive validation missing |

### 2.4 What Is Architecturally Sound and Must Be Preserved

The following elements from `radar_ew_simulation.py` are correct and will be carried forward
as the design basis for `electronic_warfare.py`:

- `calculate_burn_through_range()` — mathematically correct implementation of
  `R_bt = sqrt((P_t * G * sigma) / (P_j * G_j * (B_r / B_j)))` (Master Spec §6.1)
- `generate_deception_signal()` — correct concept: capture time + delay → range offset
  (Master Spec §6.2): `ΔR_fake = (c * Δt) / 2`
- `RWRContact` dataclass — correct shape; bearing calculation needs fixing
- `ThreatType` enum — correct and complete; imported from `radar_ew_simulation.py` initially,
  then re-homed to `electronic_warfare.py` once FR-5 plan is complete
- The priority sort in `get_highest_priority_threat()` — correct threat priority ordering
- `SPEED_OF_LIGHT` and `BOLTZMANN_CONSTANT` constants — correct physical values

### 2.5 Config Keys Present but Not Loaded by Any EW Code

| Key Path | JAS-39C | JAS-39E | Used by EW? |
|----------|---------|---------|-------------|
| `avionics.ews_model` | `"Basic EW Suite"` | `"MFS Electronic Warfare Suite"` | Never read |
| `avionics.ew_jamming_power_w` | 1500 | 5000 | Never read |
| `avionics.ew_rwr_bands` | `["C","X","Ku"]` | `["C","X","Ku","Ka"]` | Never read |
| `avionics.ew_drfm_capable` | *(absent — defaults false)* | `true` | Never read |

---

## 3. Implementation Plan

The plan defines **six focused implementation tasks**, one per FR-6 sub-requirement. All tasks
produce code in a single new file `electronic_warfare.py`. New config keys are added to
`gripen_config.json` where required. `radar_ew_simulation.py` is **not modified** — it is
retained until FR-5 and FR-6 are both implemented, at which point it becomes a superseded
reference.

All code will follow:
- PEP 8 style guide (line length 88, `black` formatting)
- Type hints on all function signatures (Python 3.8+ compatible)
- Google-style docstrings on every public class and method
- Defensive input validation: `ValueError` for out-of-contract numeric inputs,
  `TypeError` for wrong types, logged at `WARNING` before raising
- `logging` module throughout — no `print()` statements
- Seeded / injectable RNG for all probabilistic behaviour — deterministic by default
- No silent failures — all boundary violations must log at `WARNING` or above

---

### Task 1 — FR-6.1 and FR-6.6: Noise Jamming Physics — Config-Wired Burn-Through

**Objective:** Implement the noise jamming model with all parameters loaded from
`gripen_config.json`, correcting the hard-coded 50 MHz bandwidth defect, and providing a
clean `calculate_jamming_effectiveness()` API that accepts actual threat bandwidth.

#### Mathematical Basis

The burn-through range equation (Master Spec §6.1, PRD §4.1.5):

$$R_{bt} = \sqrt{\frac{P_t \cdot G_{radar} \cdot \sigma_{own}}{P_j \cdot G_j \cdot \left(\frac{B_r}{B_j}\right)}}$$

Where:
- $P_t$: Threat radar peak power (W)
- $G_{radar}$: Threat radar antenna gain (linear)
- $\sigma_{own}$: Own aircraft RCS (m²) — loaded from `SensorSuite.own_rcs_m2` (FR-5 interface)
- $P_j$: Jammer peak power (W) — from `ew_jamming_power_w` in config
- $G_j$: Jammer antenna gain (linear) — from `ew_jammer_gain_db` in config
- $B_r$: Threat radar receiver bandwidth (Hz) — from threat emitter, **not hard-coded**
- $B_j$: Jammer bandwidth (Hz) — from `ew_jammer_bandwidth_hz` in config

Jamming effectiveness at a given range $R$:

$$\text{JEff}(R) = \begin{cases} 0.0 & \text{if } R < R_{bt} \\ 1 - \frac{R_{bt}}{R} & \text{if } R \geq R_{bt} \end{cases}$$

Clipped to $[0.0, 1.0]$.

#### Config Loading

`EWConfig` is a new dataclass loaded from the `avionics` block of `gripen_config.json`:

```python
@dataclass
class EWConfig:
    """Electronic Warfare parameters loaded from JSON for one variant."""
    ews_model: str                        # e.g. "MFS Electronic Warfare Suite"
    ew_jamming_power_w: float             # Peak jammer power
    ew_jammer_gain_db: float              # New key — jammer antenna gain
    ew_jammer_bandwidth_hz: float         # New key — jammer noise bandwidth
    ew_drfm_capable: bool                 # DRFM capability flag
    ew_drfm_max_delay_s: float            # New key — maximum gate-walk delay
    ew_drfm_walk_rate_s_per_s: float      # New key — gate walk rate (s delay per s real time)
    ew_rwr_bands: list[str]               # Frequency bands covered by RWR
    ew_rwr_sensitivity_dbm: float         # New key — minimum detectable signal
    ew_rwr_360_coverage: bool             # New key — True for integrated, False for pod
    cm_chaff_count: int                   # New key — total chaff cartridges
    cm_flare_count: int                   # New key — total flare cartridges
    cm_chaff_bloom_time_s: float          # New key — chaff cloud dwell time
    cm_flare_burn_time_s: float           # New key — flare burn duration
    cm_dispense_interval_s: float         # New key — minimum interval between bursts
    own_rcs_m2: float                     # Loaded from avionics.own_rcs_m2 (added by FR-5 plan)
```

#### Changes to `electronic_warfare.py`

- `EWConfig` dataclass at module level
- `EWSystem.__init__(config: EWConfig, rng_seed: Optional[int] = None)`
- `EWSystem.calculate_burn_through_range(threat_radar_power_w, threat_radar_gain_db, threat_radar_bandwidth_hz) -> float`
  — all parameters passed in by caller; no hard-coded values
- `EWSystem.calculate_jamming_effectiveness(threat_range_m, threat_radar_power_w, threat_radar_gain_db, threat_radar_bandwidth_hz) -> float`
  — replaces `assess_jamming_effectiveness()` with corrected bandwidth parameter
- `EWSystem.is_jamming_effective(threat_range_m, burn_through_range_m) -> bool`
  — simple predicate; returns `True` if `threat_range_m >= burn_through_range_m`

#### Validation Criterion

At known parameters (P_t = 10 kW, G_radar = 34 dB ≈ 2512 linear, sigma = 2.0 m², P_j = 1500 W,
G_j = 10 dB = 10 linear, B_r = 50 MHz, B_j = 500 MHz), hand-computed `R_bt` ≈ 3871 m.
`calculate_burn_through_range()` must produce a value within 1% of this. Two calls with
identical inputs must produce identical results (no randomness in burn-through equation).
`calculate_jamming_effectiveness()` at `threat_range_m = R_bt × 2.0` must return approximately
`0.5`. At `threat_range_m < R_bt`, must return `0.0`.

---

### Task 2 — FR-6.2: DRFM Deception Jamming — Ghost Target Generation

**Objective:** Implement the DRFM deception model as a proper ghost-target generator that
produces `GhostTarget` objects compatible with `RadarSystem.detect_targets()`, replacing the
bare timing/frequency tuple returned by the existing code.

#### Mathematical Basis

Range deception via time delay (Master Spec §6.2):

$$\Delta R_{fake} = \frac{c \cdot \Delta t}{2}$$

Where $c$ is the speed of light and $\Delta t$ is the DRFM retransmission delay. A positive
$\Delta t$ places the ghost target at a range **beyond** the true aircraft position; a negative
delay is physically impossible (can't retransmit before receiving).

The apparent (ghost) range seen by the threat radar:

$$R_{ghost} = R_{true} + \Delta R_{fake}$$

Velocity deception via Doppler frequency shift:

$$\Delta v_{fake} = \frac{f_d \cdot \lambda_{radar}}{2}$$

Where $f_d$ is the injected Doppler shift in Hz and $\lambda_{radar}$ is the threat radar
wavelength.

#### Ghost Target Data Structure

```python
@dataclass
class GhostTarget:
    """A deceptive false target created by the DRFM system."""
    source_track_id: int           # Which real track this ghost is offsetting
    position: np.ndarray           # Apparent position [x, y, z] (m)
    velocity: np.ndarray           # Apparent velocity [vx, vy, vz] (m/s)
    rcs: float                     # Apparent RCS — same as own aircraft by default
    aspect_angle: float            # Apparent aspect (same as own aircraft)
    delay_s: float                 # Current DRFM delay applied
    doppler_offset_hz: float       # Current Doppler offset applied
    is_active: bool                # Whether this ghost is currently transmitting
```

`GhostTarget` uses the same fields as `Target` from `radar_ew_simulation.py` (id, position,
velocity, rcs, aspect_angle) plus DRFM-specific fields. This ensures the ghost can be injected
into a threat radar's detection pipeline without modification to that pipeline.

#### DRFM Guard

`DRFMSystem.generate_ghost_targets()` returns an empty list immediately if
`config.ew_drfm_capable is False` (JAS-39C without pod). This is logged at `DEBUG` level.

#### Changes to `electronic_warfare.py`

- `GhostTarget` dataclass at module level
- `DRFMSystem` class
  - `__init__(config: EWConfig, rng_seed: Optional[int])`
  - `generate_ghost_targets(own_position, own_velocity, own_heading_rad, locked_threat_range_m, threat_wavelength_m, timestamp_s) -> List[GhostTarget]`
  - `_compute_ghost_position(own_position, own_heading_rad, locked_range_m, delay_s) -> np.ndarray`
  - `_compute_ghost_velocity(own_velocity, doppler_offset_hz, threat_wavelength_m) -> np.ndarray`

#### Validation Criterion

With `ew_drfm_capable=False`, `generate_ghost_targets()` must return `[]`. With
`ew_drfm_capable=True`, a single call must return at least one `GhostTarget` whose `position`
is offset from `own_position` in the threat radar's line-of-sight direction. At
`delay_s = 6.67e-6 s`, `ΔR_fake = (3e8 × 6.67e-6) / 2 = 1000 m`. Verify `GhostTarget.position`
is exactly 1000 m further from threat than `own_position` along the threat bearing, within
floating-point tolerance. `GhostTarget.is_active` must be `True` on first call.

---

### Task 3 — FR-6.3: Range/Velocity Gate Steal — Progressive Gate Walk

**Objective:** Implement the full gate-steal sequence: initial lock-on to the threat radar's
range and velocity gates, progressive delay walk to pull the gate away from the true aircraft,
and final gate break when the walk distance exceeds the threat radar's gate width.

#### Concept of Operation

Gate steal is a **time-sequence** of DRFM deception, not a single static offset:

1. **Capture phase:** DRFM transmits at exactly the true range/velocity (delay = 0, Doppler = 0).
   The threat radar locks onto the DRFM signal, which is indistinguishable from the aircraft.
2. **Walk phase:** DRFM progressively increases delay (range gate walk) at rate
   `ew_drfm_walk_rate_s_per_s`. Each call to `update()` increases the delay by
   `walk_rate × dt`. The ghost target moves steadily away from the aircraft.
3. **Break phase:** When the total walk distance exceeds `ew_drfm_max_delay_s × c / 2`,
   the DRFM cuts transmission. The threat radar has been tracking empty sky; aircraft is
   undetected.
4. **Reset phase:** After a cool-down period (`cm_dispense_interval_s` is reused as a
   proxy reset timer), the sequence can restart.

#### State Machine

```python
class GateStealState(Enum):
    """States in the DRFM gate-steal sequence."""
    IDLE        = "idle"       # System inactive
    CAPTURE     = "capture"    # Transmitting at zero delay — acquiring threat gate
    WALKING     = "walking"    # Progressive delay increase
    BREAK       = "break"      # Transmission cut — threat gate lost
    COOLDOWN    = "cooldown"   # Waiting before next sequence
```

State transitions:

```
IDLE → CAPTURE  : threat emitter detected by RWR, operator initiates EW
CAPTURE → WALKING : capture_time_s elapsed (configurable)
WALKING → BREAK   : accumulated_delay >= ew_drfm_max_delay_s
BREAK → COOLDOWN  : immediately on entering BREAK
COOLDOWN → IDLE   : cooldown_time_s elapsed
IDLE → CAPTURE    : new threat engagement (loop restarts)
```

#### Velocity Gate Walk

Simultaneous with range walk, the Doppler offset increases at `ew_drfm_velocity_walk_hz_s`
(Hz per second). This walks the threat radar's velocity gate away from the true aircraft
Doppler, causing the radar to lose velocity tracking:

$$f_{d,ghost}(t) = f_{d,walk} \cdot t_{walk}$$

Where $t_{walk}$ is seconds elapsed in the WALKING state.

#### New Config Keys for Gate Steal

```json
"avionics": {
    "ew_drfm_capture_time_s": 0.5,
    "ew_drfm_cooldown_time_s": 3.0,
    "ew_drfm_velocity_walk_hz_s": 50.0
}
```

#### Changes to `electronic_warfare.py`

- `GateStealState` enum at module level
- `DRFMSystem` gains state machine fields:
  - `_gate_steal_state: GateStealState`
  - `_accumulated_delay_s: float`
  - `_accumulated_doppler_hz: float`
  - `_state_timer_s: float`
- `DRFMSystem.update(dt: float, threat_detected: bool) -> GateStealState`
  — advances the state machine; call every simulation tick
- `DRFMSystem.get_current_delay_s() -> float` — returns current DRFM delay
- `DRFMSystem.get_current_doppler_hz() -> float` — returns current Doppler offset
- `DRFMSystem.get_ghost_range_offset_m() -> float`
  — returns `(c × current_delay) / 2` — the apparent range offset in metres

#### Validation Criterion

Starting from `IDLE`, `update(dt=0.1, threat_detected=True)` must transition to `CAPTURE`.
After `capture_time_s / dt` calls, state must be `WALKING`.
In `WALKING`, `get_current_delay_s()` must increase by `walk_rate × dt` each call.
When accumulated delay reaches `ew_drfm_max_delay_s`, state must be `BREAK`.
After `cooldown_time_s / dt` more calls, state must be `IDLE`.
In `IDLE`, `get_ghost_range_offset_m()` must return `0.0`.
In `WALKING`, `get_ghost_range_offset_m()` must return `(c × accumulated_delay) / 2`.

---

### Task 4 — FR-6.4: Radar Warning Receiver — Corrected, Config-Wired RWR

**Objective:** Re-implement the RWR with correct nose-relative bearing, variant-specific
frequency band coverage from config, correct frequency-dependent signal strength, and a
configurable threat library.

#### Bearing Correction

The existing code computes world azimuth:
```python
bearing_rad = np.arctan2(range_vector[1], range_vector[0])  # WRONG
```

The correct nose-relative bearing:
```python
los_azimuth_rad = np.arctan2(range_vector[1], range_vector[0])
bearing_nose_rad = los_azimuth_rad - own_heading_rad
bearing_nose_deg = (np.degrees(bearing_nose_rad) + 360.0) % 360.0  # [0, 360)
```

This is the same correction applied in FR-5's `_track_to_symbol()` — both are nose-relative.

#### Signal Strength Correction

The existing formula hard-codes `10e9` Hz:
```python
path_loss_db = 20.0 * np.log10(range_m) + 20.0 * np.log10(10e9) - 147.55  # WRONG
```

Corrected to use the actual emitter frequency:
```python
frequency_hz = frequency_ghz * 1.0e9
path_loss_db = 20.0 * np.log10(range_m) + 20.0 * np.log10(frequency_hz) - 147.55
```

Where the constant `−147.55` is the standard Friis free-space path-loss constant (for range
in metres and frequency in Hz).

#### Band Coverage Model

The RWR's `ew_rwr_bands` from config defines which frequency bands can be detected. A threat
emitter outside all configured bands is not detectable. Band-to-frequency mapping:

| Band | Frequency Range (GHz) |
|------|-----------------------|
| C    | 4.0 – 8.0            |
| X    | 8.0 – 12.0           |
| Ku   | 12.0 – 18.0          |
| Ka   | 26.5 – 40.0          |
| S    | 2.0 – 4.0            |
| L    | 1.0 – 2.0            |

`RWRSystem._is_in_covered_band(frequency_ghz) -> bool` returns `True` if `frequency_ghz`
falls within any band in `config.ew_rwr_bands`. JAS-39C cannot detect Ka-band threats
(e.g. certain radar seekers). JAS-39E can.

#### Configurable Threat Library

The threat library is moved from hard-coded Python to a config-driven structure.
New config key `ew_rwr_threat_library` is an array of threat profiles under `avionics`.
Default entries cover the same three threat types from `radar_ew_simulation.py` plus
additional entries:

```json
"ew_rwr_threat_library": [
    {
        "name": "fighter_radar",
        "prf_min_hz": 1000, "prf_max_hz": 5000,
        "freq_min_ghz": 8.0, "freq_max_ghz": 12.0,
        "threat_type": "FIGHTER"
    },
    {
        "name": "sam_search_radar",
        "prf_min_hz": 100, "prf_max_hz": 1000,
        "freq_min_ghz": 2.0, "freq_max_ghz": 4.0,
        "threat_type": "SAM"
    },
    {
        "name": "missile_seeker",
        "prf_min_hz": 5000, "prf_max_hz": 20000,
        "freq_min_ghz": 8.0, "freq_max_ghz": 12.0,
        "threat_type": "MISSILE"
    },
    {
        "name": "aaa_radar",
        "prf_min_hz": 2000, "prf_max_hz": 8000,
        "freq_min_ghz": 8.0, "freq_max_ghz": 18.0,
        "threat_type": "AAA"
    }
]
```

#### EW State Output

The `RWRSystem.update()` method produces an `EWState` dataclass used by both the display
layer and the DRFM system:

```python
@dataclass
class EWState:
    """Electronic Warfare system state snapshot — one per update cycle."""
    timestamp_s: float
    rwr_contacts: List[RWRContact]           # All detected emitters
    priority_threat: Optional[RWRContact]    # Highest priority contact
    jamming_active: bool                     # Is noise jammer transmitting?
    drfm_state: GateStealState               # Current DRFM state
    ghost_targets: List[GhostTarget]         # Active ghost targets
    chaff_deployed: bool                     # Chaff deployment in last tick
    flare_deployed: bool                     # Flare deployment in last tick
    chaff_remaining: int                     # Remaining chaff cartridges
    flare_remaining: int                     # Remaining flare cartridges
    overall_threat_level: int                # 0=clear, 1=detected, 2=tracked, 3=missile
```

`EWState.rwr_contacts` is the list consumed by `sensors.py`'s
`SensorSuite.generate_display_output()` via the `rwr_contacts` parameter — this is the
cross-module interface.

#### Changes to `electronic_warfare.py`

- `RWRContact` dataclass re-defined here (canonical home); `ThreatType` enum re-homed here
- `RWRSystem` class
  - `__init__(config: EWConfig, rng_seed: Optional[int])`
  - `update(emitter_positions, emitter_powers_w, emitter_frequencies_ghz, emitter_prfs_hz, own_position, own_heading_rad, timestamp_s) -> List[RWRContact]`
  - `_is_in_covered_band(frequency_ghz) -> bool`
  - `_calculate_signal_strength(power_w, range_m, frequency_ghz) -> float`
  - `_classify_threat(prf_hz, frequency_ghz) -> ThreatType`
  - `get_highest_priority_threat() -> Optional[RWRContact]`

#### Validation Criterion

Target emitter at bearing 090° world azimuth; own aircraft heading 000° (North): nose-relative
bearing must be 090°. Target at world azimuth 270°, own heading 180°: nose-relative bearing
must be 090° (target is still to the right). JAS-39C with a 35 GHz (Ka-band) threat emitter:
`_is_in_covered_band(35.0)` must return `False`. JAS-39E with the same: must return `True`.
Signal strength at 100 km, 10 GHz, 10 kW must differ from signal strength at 100 km, 35 GHz,
10 kW (frequency-dependent). `_classify_threat(3000, 10.0)` must return `ThreatType.FIGHTER`.

---

### Task 5 — FR-6.5: Countermeasure Dispensing — Chaff and Flare Model

**Objective:** Implement the countermeasure dispensing system modelling chaff bloom physics,
flare seduction effectiveness, and magazine depletion.

#### Chaff Model

Chaff is a cloud of aluminium dipoles cut to half the wavelength of the threat radar, creating
a large distributed RCS that masks the aircraft. The chaff bloom grows, drifts, and eventually
disperses.

Effective chaff RCS at the peak of bloom:

$$\sigma_{chaff} = N_{dipoles} \cdot \sigma_{dipole}$$

$$\sigma_{dipole} \approx 0.88 \cdot \lambda^2 \quad \text{(half-wave dipole, broadside)}$$

Where $N_{dipoles}$ is the total number of dipoles in one cartridge (default 1e6 typical).
In the simulator, the chaff is modelled as a `GhostTarget` with `rcs = sigma_chaff` placed
at the aircraft's position at time of deployment, then drifting on the wind vector while
the aircraft manoeuvres away.

Chaff effectiveness:

$$\text{ChaffEff}(R, t) = \frac{\sigma_{chaff}}{\sigma_{chaff} + \sigma_{own}} \cdot e^{-(t / t_{bloom})}$$

Where $t$ is time since deployment and $t_{bloom}$ is `cm_chaff_bloom_time_s`. Effectiveness
decays exponentially as the chaff disperses.

#### Flare Model

A flare is a pyrotechnic decoy for infrared-guided missiles. It produces a high-temperature
source that seduces an IR seeker away from the aircraft's engine plume.

Flare seduction probability is modelled as:

$$P_{seduction} = P_{base} \cdot \left(1 - e^{-I_{flare} / I_{seeker}}\right) \cdot \text{aspect\_factor}$$

Where:
- $P_{base}$: Base probability (configurable, default 0.75)
- $I_{flare}$: Flare IR intensity (W/sr) — from config `cm_flare_intensity_w_sr`
- $I_{seeker}$: Seeker threshold intensity — from FR-9 weapon model (or default 500 W/sr)
- `aspect_factor`: Reduced probability when aircraft is in head-on aspect (seeker less likely
  to be seduced by a flare dropped behind the aircraft)

#### Dispenser State

```python
@dataclass
class DispenserState:
    """Current state of the countermeasure dispensing system."""
    chaff_remaining: int
    flare_remaining: int
    last_dispense_time_s: float       # For minimum-interval guard
    active_chaff_clouds: List[dict]   # Each cloud: {position, rcs, deploy_time_s}
    active_flares: List[dict]         # Each flare: {position, intensity, deploy_time_s}
```

#### Dispense Logic

`CountermeasureSystem.dispense(cm_type, own_position, own_velocity, timestamp_s) -> bool`

- `cm_type`: `"CHAFF"` or `"FLARE"`
- Returns `True` if successfully dispensed, `False` if magazine empty or too soon since last
  dispense (minimum interval `cm_dispense_interval_s` from config)
- Logs `WARNING` if magazine empty; logs `INFO` on successful dispense
- Decrements `chaff_remaining` or `flare_remaining`

`CountermeasureSystem.update(dt, wind_vector_m_s) -> DispenserState`

- Drifts active chaff clouds by `wind_vector_m_s × dt`
- Decays chaff RCS using exponential model
- Burns flare intensity over `cm_flare_burn_time_s`
- Removes expired clouds and flares from active lists

#### New Config Keys

```json
"avionics": {
    "cm_chaff_count": 60,
    "cm_flare_count": 60,
    "cm_chaff_bloom_time_s": 10.0,
    "cm_flare_burn_time_s": 3.5,
    "cm_dispense_interval_s": 0.5,
    "cm_chaff_dipoles_per_cartridge": 1000000,
    "cm_flare_intensity_w_sr": 1500.0,
    "cm_flare_seduction_base_prob": 0.75
}
```

Note: Chaff and flare counts are set identically (60 each) for both variants as a reasonable
simulation default. The JAS 39E may carry more in practice, but no unclassified public figures
are available to set different values.

#### Changes to `electronic_warfare.py`

- `DispenserState` dataclass at module level
- `CountermeasureSystem` class
  - `__init__(config: EWConfig, rng_seed: Optional[int])`
  - `dispense(cm_type, own_position, own_velocity, timestamp_s) -> bool`
  - `update(dt, wind_vector_m_s) -> DispenserState`
  - `get_active_chaff_as_ghost_targets(threat_frequency_ghz) -> List[GhostTarget]`
    — returns chaff clouds as `GhostTarget` objects with frequency-scaled RCS
  - `calculate_chaff_rcs(frequency_ghz) -> float`
  - `calculate_flare_seduction_probability(seeker_intensity_w_sr, aspect_angle_rad) -> float`

#### Validation Criterion

`dispense("CHAFF", ...)` when `chaff_remaining == 0` must return `False` without raising.
`dispense("CHAFF", ...)` called twice within `cm_dispense_interval_s` must return `False`
on the second call and log a `WARNING`. After a valid dispense, `chaff_remaining` must
decrease by 1. After `cm_chaff_bloom_time_s × 3.0` seconds of `update()` calls, the chaff
cloud RCS must be less than 1% of its initial value (exponential decay). At X-band (0.03 m
wavelength), `calculate_chaff_rcs()` must return `N_dipoles × 0.88 × 0.03²` within 1%.

---

### Task 6 — FR-6.6: EW System Integration — `EWSystem` Orchestration Class

**Objective:** Integrate all FR-6 components (`EWSystem`, `DRFMSystem`, `RWRSystem`,
`CountermeasureSystem`) into a single top-level `EWSystem` class that is called once per
simulation tick and returns a complete `EWState`.

#### EWSystem Update Flow

```
EWSystem.update(own_state, threats, wind_vector, timestamp_s, dt)
    │
    ├─ RWRSystem.update(...)                → rwr_contacts, priority_threat
    │
    ├─ DRFMSystem.update(dt, threat_detected)  → gate_steal_state
    │
    ├─ DRFMSystem.generate_ghost_targets(...)  → ghost_targets
    │
    ├─ EWSystem.calculate_jamming_effectiveness(...)  → per-threat effectiveness
    │
    ├─ CountermeasureSystem.update(dt, wind) → dispenser_state
    │
    └─ Returns EWState
```

The `EWSystem` evaluates jamming effectiveness for every `RWRContact` in the current update
and annotates the `EWState.overall_threat_level` based on the highest-priority contact:

| Priority Threat | `overall_threat_level` |
|-----------------|------------------------|
| None | 0 — clear |
| `FIGHTER` or `SAM` being detected (low SNR) | 1 — detected |
| `FIGHTER` or `SAM` tracking (high SNR) | 2 — tracked |
| `MISSILE` | 3 — missile launch |

`overall_threat_level` is a simple integer 0–3 that maps directly to a cockpit warning lamp
state (green / amber / red / flashing red) in the display layer.

#### Auto-Countermeasure Logic

The `EWSystem` supports an optional automatic dispensing mode (`ew_auto_cm_enabled` config
key). When `True` and `overall_threat_level == 3` (missile inbound), the system automatically
triggers a chaff burst followed by a flare burst after `cm_dispense_interval_s`:

```python
if self._config.ew_auto_cm_enabled and threat_level == 3:
    if not self._last_auto_cm_time_s or (timestamp_s - self._last_auto_cm_time_s > 2.0):
        self._cm_system.dispense("CHAFF", own_position, own_velocity, timestamp_s)
        self._auto_flare_pending = True
        self._last_auto_cm_time_s = timestamp_s
```

This models the Gripen's automatic self-protection system.

#### New Config Keys

```json
"avionics": {
    "ew_auto_cm_enabled": false,
    "ew_jamming_active_by_default": false
}
```

`ew_auto_cm_enabled` defaults `false` — pilot must manually command countermeasures unless
overridden. `ew_jamming_active_by_default` defaults `false` — jammer is off until activated.

#### Changes to `electronic_warfare.py`

- `EWSystem` top-level class
  - `__init__(config_file: str, variant_index: int, rng_seed: Optional[int] = None)`
    — loads JSON, creates `EWConfig`, instantiates all subsystems
  - `update(own_state, threat_emitters, wind_vector_m_s, timestamp_s, dt) -> EWState`
  - `activate_jammer() -> None`
  - `deactivate_jammer() -> None`
  - `dispense_countermeasure(cm_type: str) -> bool`
  - `_calculate_overall_threat_level(contacts: List[RWRContact]) -> int`

#### Validation Criterion

`EWSystem.update()` with no threat emitters must return `EWState` with
`overall_threat_level == 0`, `rwr_contacts == []`, `priority_threat is None`.
With a `ThreatType.MISSILE` contact, `overall_threat_level` must be 3.
`activate_jammer()` followed by `update()` must set `EWState.jamming_active = True`.
`deactivate_jammer()` followed by `update()` must set `EWState.jamming_active = False`.
With `ew_auto_cm_enabled=True` and `overall_threat_level == 3`, after two successive
`update()` calls the `DispenserState.chaff_remaining` must be less than initial value.

---

## 4. File Change Summary

| File | Change Type | Scope |
|------|-------------|-------|
| `electronic_warfare.py` | **Create (new)** | Complete FR-6 implementation — all 6 tasks |
| `gripen_config.json` | Add | New `avionics` sub-keys for both variants (all additive — no existing keys removed) |
| `radar_ew_simulation.py` | **No change** | Retained as superseded reference; deprecation header added after FR-6 ships |
| `sensors.py` | **No change** | FR-5 file; `SensorSuite.own_rcs_m2` consumed by FR-6 but not modified |
| `physics_engine.py` | **No change** | `StateVector` consumed by `EWSystem` interface; not modified |

### 4.1 New File Structure: `electronic_warfare.py`

```
electronic_warfare.py
├── Module-level imports and constants
│   └── Re-exports: SPEED_OF_LIGHT, BOLTZMANN_CONSTANT
├── Enumerations
│   ├── ThreatType        (re-homed from radar_ew_simulation.py)
│   └── GateStealState    (new — Task 3)
├── Dataclasses
│   ├── EWConfig           (new — Task 1)
│   ├── RWRContact         (re-homed from radar_ew_simulation.py — bearing fixed)
│   ├── GhostTarget        (new — Task 2)
│   ├── DispenserState     (new — Task 5)
│   └── EWState            (new — Task 4, integration)
├── RWRSystem              (Tasks 4 — replaces RadarWarningReceiver)
│   ├── __init__(config, rng_seed)
│   ├── update(emitter_positions, powers, frequencies, prfs, own_position, own_heading_rad, timestamp_s)
│   ├── _is_in_covered_band(frequency_ghz) -> bool
│   ├── _calculate_signal_strength(power_w, range_m, frequency_ghz) -> float
│   ├── _classify_threat(prf_hz, frequency_ghz) -> ThreatType
│   └── get_highest_priority_threat() -> Optional[RWRContact]
├── DRFMSystem             (Tasks 2 and 3 — replaces ElectronicWarfare.generate_deception_signal)
│   ├── __init__(config, rng_seed)
│   ├── update(dt, threat_detected) -> GateStealState
│   ├── generate_ghost_targets(own_position, own_velocity, own_heading_rad, locked_range_m, threat_wavelength_m, timestamp_s) -> List[GhostTarget]
│   ├── _compute_ghost_position(own_position, own_heading_rad, locked_range_m, delay_s) -> np.ndarray
│   ├── _compute_ghost_velocity(own_velocity, doppler_offset_hz, threat_wavelength_m) -> np.ndarray
│   ├── get_current_delay_s() -> float
│   ├── get_current_doppler_hz() -> float
│   └── get_ghost_range_offset_m() -> float
├── CountermeasureSystem   (Task 5 — entirely new)
│   ├── __init__(config, rng_seed)
│   ├── dispense(cm_type, own_position, own_velocity, timestamp_s) -> bool
│   ├── update(dt, wind_vector_m_s) -> DispenserState
│   ├── get_active_chaff_as_ghost_targets(threat_frequency_ghz) -> List[GhostTarget]
│   ├── calculate_chaff_rcs(frequency_ghz) -> float
│   └── calculate_flare_seduction_probability(seeker_intensity_w_sr, aspect_angle_rad) -> float
├── EWSystem               (Task 6 — top-level integration)
│   ├── __init__(config_file, variant_index, rng_seed)
│   ├── update(own_state, threat_emitters, wind_vector_m_s, timestamp_s, dt) -> EWState
│   ├── calculate_burn_through_range(threat_power_w, threat_gain_db, threat_bandwidth_hz) -> float
│   ├── calculate_jamming_effectiveness(threat_range_m, ...) -> float
│   ├── is_jamming_effective(threat_range_m, burn_through_range_m) -> bool
│   ├── activate_jammer() -> None
│   ├── deactivate_jammer() -> None
│   ├── dispense_countermeasure(cm_type) -> bool
│   └── _calculate_overall_threat_level(contacts) -> int
└── example_usage()
```

---

## 5. Task Dependency and Implementation Order

```mermaid
flowchart TD
    T1["Task 1\nNoise Jamming\nPhysics\nFR-6.1 / FR-6.6"]
    T2["Task 2\nDRFM Ghost\nTarget\nFR-6.2"]
    T3["Task 3\nGate Steal\nState Machine\nFR-6.3"]
    T4["Task 4\nRWR System\nFR-6.4"]
    T5["Task 5\nCountermeasure\nDispensing\nFR-6.5"]
    T6["Task 6\nEWSystem\nIntegration\nFR-6.6"]

    T1 --> T6
    T2 --> T3
    T3 --> T6
    T4 --> T6
    T5 --> T6

    style T1 fill:#2563eb,color:#fff
    style T2 fill:#16a34a,color:#fff
    style T3 fill:#d97706,color:#fff
    style T4 fill:#16a34a,color:#fff
    style T5 fill:#16a34a,color:#fff
    style T6 fill:#dc2626,color:#fff
```

**Recommended implementation sequence:**

1. **Task 1** — Noise jamming physics; establishes `EWConfig` and burn-through maths; all other
   tasks depend on the config structure
2. **Task 4** — RWR system; independent of jamming; produces `RWRContact` list consumed by
   Task 6
3. **Task 2** — DRFM ghost target base; establishes `GhostTarget` dataclass used by Task 3 and
   Task 5
4. **Task 3** — Gate steal state machine; extends Task 2; requires `GhostTarget`
5. **Task 5** — Countermeasures; independent of Task 2/3 except for `GhostTarget` reuse
6. **Task 6** — Integration; requires all previous tasks stable

---

## 6. Test Cases

Tests will be written as Python `unittest` test cases in a new file `test_ew.py`.

| Test ID | FR Sub-Req | Description | Pass Criterion |
|---------|------------|-------------|----------------|
| T6-1a | FR-6.1 | Burn-through range at known parameters | Within 1% of hand-calculated value (see Task 1 criterion) |
| T6-1b | FR-6.1 | No hard-coded bandwidth — different threat BW gives different result | `R_bt(B_r=50 MHz) != R_bt(B_r=100 MHz)` for same other params |
| T6-1c | FR-6.1 | Config loading JAS-39C | `ew_jamming_power_w == 1500.0` |
| T6-1d | FR-6.1 | Config loading JAS-39E | `ew_jamming_power_w == 5000.0` |
| T6-1e | FR-6.6 | Effectiveness at 2× burn-through ≈ 0.5 | `abs(effectiveness - 0.5) < 0.01` |
| T6-1f | FR-6.6 | Effectiveness below burn-through == 0.0 | `effectiveness == 0.0` when `range < R_bt` |
| T6-2a | FR-6.2 | No ghost targets when DRFM not capable | JAS-39C: `generate_ghost_targets()` returns `[]` |
| T6-2b | FR-6.2 | Ghost range offset correct | At delay 6.67e-6 s: offset = 1000.0 m within float tolerance |
| T6-2c | FR-6.2 | Ghost position further from threat | `ghost.position` is further from threat than `own_position` |
| T6-2d | FR-6.2 | Ghost velocity differs from own by Doppler | `ghost.velocity != own_velocity` when `doppler_offset_hz != 0` |
| T6-3a | FR-6.3 | IDLE → CAPTURE on threat detect | Single `update(0.1, True)` → `GateStealState.CAPTURE` |
| T6-3b | FR-6.3 | CAPTURE → WALKING after capture_time | After `capture_time_s / 0.1` calls → `GateStealState.WALKING` |
| T6-3c | FR-6.3 | Delay increases in WALKING | `get_current_delay_s()` monotonically increases in WALKING state |
| T6-3d | FR-6.3 | WALKING → BREAK at max delay | `accumulated_delay >= ew_drfm_max_delay_s` → `GateStealState.BREAK` |
| T6-3e | FR-6.3 | Range offset 0.0 in IDLE | `get_ghost_range_offset_m() == 0.0` when state is IDLE |
| T6-3f | FR-6.3 | Velocity walk progressive | `get_current_doppler_hz()` increases each tick in WALKING |
| T6-4a | FR-6.4 | Nose-relative bearing correct | Emitter 090° world, heading 000°: bearing == 090° |
| T6-4b | FR-6.4 | Nose-relative bearing correct (case 2) | Emitter 270° world, heading 180°: bearing == 090° |
| T6-4c | FR-6.4 | JAS-39C cannot detect Ka-band | `_is_in_covered_band(35.0)` returns `False` for JAS-39C |
| T6-4d | FR-6.4 | JAS-39E detects Ka-band | `_is_in_covered_band(35.0)` returns `True` for JAS-39E |
| T6-4e | FR-6.4 | Signal strength frequency-dependent | `strength(10 GHz) != strength(35 GHz)` at same range and power |
| T6-4f | FR-6.4 | Fighter classified correctly | `_classify_threat(3000, 10.0)` → `ThreatType.FIGHTER` |
| T6-4g | FR-6.4 | Missile classified correctly | `_classify_threat(10000, 10.0)` → `ThreatType.MISSILE` |
| T6-4h | FR-6.4 | Unknown threat when no match | Out-of-library PRF/freq → `ThreatType.UNKNOWN` |
| T6-5a | FR-6.5 | Empty magazine returns False | `dispense()` when `chaff_remaining == 0` returns `False` |
| T6-5b | FR-6.5 | Rapid dispense rate-limited | Second `dispense()` within `cm_dispense_interval_s` returns `False` |
| T6-5c | FR-6.5 | Magazine decrements on dispense | `chaff_remaining` decreases by 1 after valid dispense |
| T6-5d | FR-6.5 | Chaff RCS decays over time | After `3 × bloom_time_s` of updates, RCS < 1% initial |
| T6-5e | FR-6.5 | Chaff RCS at X-band mathematically correct | Within 1% of `N_dipoles × 0.88 × λ²` |
| T6-5f | FR-6.5 | Chaff cloud drifts with wind | Cloud position changes each `update(dt, wind)` call |
| T6-6a | FR-6.6 | No threats → level 0 | Empty emitter list → `overall_threat_level == 0` |
| T6-6b | FR-6.6 | Missile contact → level 3 | MISSILE contact → `overall_threat_level == 3` |
| T6-6c | FR-6.6 | Jammer activate/deactivate | `activate_jammer()` → `EWState.jamming_active == True` |
| T6-6d | FR-6.6 | Auto-CM triggers on missile | `ew_auto_cm_enabled=True`, missile detected → `chaff_remaining` decreases |
| T6-6e | FR-6.6 | EWState type completeness | `EWState` has all required fields; no `None` where not optional |
| T6-INT-1 | All | JAS-39E full update cycle | All subsystems active; no NaN; ghost targets generated; RWR populated |
| T6-INT-2 | All | JAS-39C full update cycle | DRFM inactive; Ka-band miss; basic RWR; jammer at 1500 W |

---

## 7. Risks and Mitigations

| Risk | Likelihood | Impact | Mitigation |
|------|------------|--------|------------|
| `own_rcs_m2` not yet in `gripen_config.json` until FR-5 is merged | High | Medium | FR-6 `EWConfig` loader uses `dict.get("own_rcs_m2", 2.0)` as a safe default; document dependency on FR-5 plan config additions |
| Hard-coded `50e6 Hz` in `radar_ew_simulation.py` creates wrong test baseline | Medium | Low | Tests in `test_ew.py` do not depend on `radar_ew_simulation.py`; all tests use `electronic_warfare.py` exclusively |
| `GhostTarget` objects injected into `RadarSystem.detect_targets()` may trigger unexpected detections of own aircraft | Medium | Medium | `GhostTarget.source_track_id` is used by the simulation loop to filter out ghost contributions from own-aircraft RCS; document filtering requirement in integration guide |
| Gate-steal state machine `WALKING → BREAK` transition may be instantaneous if `walk_rate` is very high | Low | Low | Add assertion that `ew_drfm_walk_rate_s_per_s < ew_drfm_max_delay_s` in `EWConfig` `__post_init__` |
| Chaff cloud list grows unbounded in long sessions if old clouds not pruned | Low | Medium | `update()` prunes clouds with `deploy_time_s + bloom_time_s × 5 < timestamp_s`; add max active clouds cap (default 20) |
| Frequency band table is hard-coded in `_is_in_covered_band()` | Low | Low | Band-to-frequency mapping is a well-established constant; document as intentionally static with a comment citing ITU-R band definitions |
| `radar_ew_simulation.py` `ThreatType` and `electronic_warfare.py` `ThreatType` are two separate classes until old file is deprecated | Medium | Medium | Until FR-5 plan's `sensors.py` is complete, add `from electronic_warfare import ThreatType` import alias in `radar_ew_simulation.py` deprecation header |

---

## 8. Relationship to Other Plans

| Plan | Interaction with FR-6 |
|------|-----------------------|
| **FR-1-PLAN** | `StateVector` from `physics_engine.py` provides `own_position`, `own_velocity`, `own_heading_rad` to `EWSystem.update()`. No change to FR-1. |
| **FR-2-PLAN** | FCS active mode does not directly interact with EW. If `FCSOutput.active_mode == "COMBAT"`, the simulation loop may auto-activate the jammer — this is an integration decision, not part of FR-6 itself. |
| **FR-3-PLAN** | Wind vector used by `CountermeasureSystem.update()` is not available from the propulsion model. The wind vector must come from the atmospheric model (FR-1/ISA extension) or be a configurable constant. Document as Gap 4. |
| **FR-5-PLAN** | `SensorSuite.own_rcs_m2` is consumed by `EWConfig` (loaded from same JSON key added by FR-5 plan). `EWState.rwr_contacts` is passed to `SensorSuite.generate_display_output()` as the `rwr_contacts` parameter. The two modules share data through `EWState` — no direct import of internal classes. `ThreatType` re-homed from `radar_ew_simulation.py` to `electronic_warfare.py`; FR-5's `sensors.py` imports it from there. |
| **FR-9-PLAN** | `CountermeasureSystem.calculate_flare_seduction_probability()` accepts `seeker_intensity_w_sr` — this value comes from the missile model in FR-9. Until FR-9 is implemented, the default of 500 W/sr is used. |

### 8.1 The EW Update Loop

FR-6 runs at the medium-frequency loop (60–120 Hz), consistent with the sensor loop per
PRD §3.2. The integration loop structure:

```mermaid
sequenceDiagram
    participant Physics as physics_engine.py (FR-1)
    participant Sensors as sensors.py (FR-5)
    participant EW as electronic_warfare.py (FR-6)
    participant Display as Game Engine Display

    loop Every ~16.7 ms at 60 Hz
        Physics->>EW: StateVector (position, velocity, heading)
        Physics->>EW: wind_vector_m_s (from atmospheric model)
        EW->>EW: RWRSystem.update()
        EW->>EW: DRFMSystem.update()
        EW->>EW: CountermeasureSystem.update()
        EW->>EW: Calculate jamming effectiveness per threat
        EW-->>Sensors: EWState.rwr_contacts
        Sensors->>Display: DisplayOutput (RWR overlay, CM status)
        EW->>Display: EWState.overall_threat_level (threat lamp)
    end
```

---

## 9. New Config Keys Summary

All keys are additive. No existing keys are changed or removed.

| JSON Path | Key | JAS-39C Default | JAS-39E Default | Purpose |
|-----------|-----|-----------------|-----------------|---------|
| `avionics` | `ew_jammer_gain_db` | 10.0 | 10.0 | Jammer antenna gain |
| `avionics` | `ew_jammer_bandwidth_hz` | 500000000.0 | 500000000.0 | Jammer noise bandwidth (500 MHz) |
| `avionics` | `ew_drfm_max_delay_s` | 0.0 | 0.000200 | Max DRFM gate-walk delay (0 = no DRFM) |
| `avionics` | `ew_drfm_walk_rate_s_per_s` | 0.0 | 0.000005 | DRFM gate walk rate |
| `avionics` | `ew_drfm_capture_time_s` | 0.0 | 0.5 | Time in CAPTURE before WALKING |
| `avionics` | `ew_drfm_cooldown_time_s` | 0.0 | 3.0 | COOLDOWN duration before next sequence |
| `avionics` | `ew_drfm_velocity_walk_hz_s` | 0.0 | 50.0 | Doppler walk rate (Hz per second) |
| `avionics` | `ew_rwr_sensitivity_dbm` | -60.0 | -70.0 | RWR minimum detectable signal (dBm) |
| `avionics` | `ew_rwr_360_coverage` | false | true | Integrated 360° RWR (vs pod) |
| `avionics` | `ew_rwr_threat_library` | (see §3.4) | (same) | Configurable threat emitter library |
| `avionics` | `cm_chaff_count` | 60 | 60 | Initial chaff cartridge count |
| `avionics` | `cm_flare_count` | 60 | 60 | Initial flare cartridge count |
| `avionics` | `cm_chaff_bloom_time_s` | 10.0 | 10.0 | Chaff cloud dwell time constant |
| `avionics` | `cm_flare_burn_time_s` | 3.5 | 3.5 | Flare pyrotechnic burn duration |
| `avionics` | `cm_dispense_interval_s` | 0.5 | 0.5 | Minimum interval between dispenses |
| `avionics` | `cm_chaff_dipoles_per_cartridge` | 1000000 | 1000000 | Dipoles per chaff cartridge |
| `avionics` | `cm_flare_intensity_w_sr` | 1500.0 | 1500.0 | Flare IR intensity (W/sr) |
| `avionics` | `cm_flare_seduction_base_prob` | 0.75 | 0.75 | Base flare seduction probability |
| `avionics` | `ew_auto_cm_enabled` | false | false | Auto countermeasure on missile lock |
| `avionics` | `ew_jamming_active_by_default` | false | false | Jammer state on system start |

---

## 10. Definition of Done

FR-6 is considered complete when:

- [ ] `electronic_warfare.py` created with all six tasks implemented
- [ ] All 38 test cases in `test_ew.py` pass, including both integration tests
- [ ] `gripen_config.json` contains all 20 new EW `avionics` keys for both variants
- [ ] `EWConfig` dataclass loads all new and existing EW keys from JSON
- [ ] `EWSystem` loads parameters from `EWConfig` — no hard-coded numeric literals remain
- [ ] `RWRSystem` bearing is nose-relative for both variants — world azimuth defect corrected
- [ ] `RWRSystem._is_in_covered_band()` correctly gates Ka-band for JAS-39C and JAS-39E
- [ ] `DRFMSystem.generate_ghost_targets()` returns `[]` when `ew_drfm_capable=False`
- [ ] Gate-steal state machine completes full cycle IDLE→CAPTURE→WALKING→BREAK→COOLDOWN→IDLE
- [ ] `CountermeasureSystem` magazine depletion is tracked and prevents over-dispense
- [ ] Chaff RCS decays to < 1% of initial value after 3× `cm_chaff_bloom_time_s`
- [ ] `EWState.rwr_contacts` is compatible with `SensorSuite.generate_display_output()` signature
- [ ] `EWSystem.calculate_burn_through_range()` uses actual threat radar bandwidth — no 50 MHz hard-code
- [ ] `radar_ew_simulation.py` receives a deprecation header comment (one-line addition only)
- [ ] No `print()` — all diagnostics via `logging`
- [ ] `example_usage()` demonstrates both variants (JAS-39C pod suite and JAS-39E integrated MFS)
- [ ] `own_rcs_m2` consumed from `EWConfig` (populated from `gripen_config.json` key added in FR-5 plan)

---

## 11. Out of Scope for This Plan

- Radar detection physics and sensor fusion — FR-5 scope
- IRST seduction by flares — interaction to be defined in FR-9 (weapon seeker model)
- Towed decoy simulation (e.g. BOZ pod variants)
- Terrain masking effects on RWR range
- IFF/SIF transponder
- ARM (Anti-Radiation Missile) threat modelling
- Classified EW techniques and exact MFS performance parameters
- Real-time audio RWR tone generation (sound system scope)
- ECM pod configuration (external store) — modelled as internal for simulation simplicity

---

## 12. Identified Plan Gaps and Suggested Resolutions

**Gap 1 — Wind Vector Source:**
`CountermeasureSystem.update()` requires a wind vector to drift chaff clouds. No wind model
exists in the current codebase. The atmospheric model (ISA, in `physics_engine.py`) models
density and temperature but not wind. *Suggestion: add a configurable constant wind vector
(e.g. `[5.0, 0.0, 0.0]` m/s — 5 m/s headwind) to `atmospherics` block of `gripen_config.json`
as a sim-wide parameter. A full dynamic wind field is a future enhancement.*

**Gap 2 — Ghost Target Filter in Simulation Loop:**
`GhostTarget` objects need to be distinguishable from real `Target` objects when injected into
the threat's radar pipeline. The simulation loop (outside FR-6 scope) must not apply
`ElectronicWarfare.assess_jamming_effectiveness()` to ghost targets themselves. *Suggestion:
add a `is_ghost: bool = False` field to the `Target` base dataclass, set `True` on
`GhostTarget`. Document this contract in `electronic_warfare.py` module docstring.*

**Gap 3 — `ew_rwr_sensitivity_dbm` Not Yet Used in Detection Range:**
The RWR sensitivity determines the maximum range at which a threat emitter can be detected.
Currently, `detect_emissions()` reports all emitters regardless of signal strength vs
sensitivity threshold. *Suggestion: add a `signal_strength >= sensitivity_dbm` guard in
`RWRSystem.update()`. Emitters below the threshold are not reported. This adds realism — a
low-power or distant emitter cannot always be detected.*

**Gap 4 — `ew_rwr_360_coverage` Not Enforced in Azimuth Model:**
`ew_rwr_360_coverage=False` (JAS-39C pod) should have an azimuth coverage gap (pods typically
cover ±90° from pod mounting axis). The current model accepts emitters from any direction. *Suggestion:
when `ew_rwr_360_coverage=False`, add an azimuth mask covering the pod's coverage arc from
config key `ew_rwr_pod_coverage_arc_deg`. Default 270° (leaves 90° coverage gap at rear).*

**Gap 5 — `GateStealState` Requires Threat Lock Persistence:**
The DRFM state machine advances based on `threat_detected: bool`. In the simulation, a threat
can briefly disappear from the RWR list (e.g. if it's in a band gap) and return. If
`threat_detected=False` resets the state to IDLE, gate-steal sequences will be fragile. *Suggestion:
add a hysteresis timer: only transition WALKING→IDLE if `threat_detected=False` for longer
than `ew_drfm_capture_time_s × 0.5`. Implement with a `_threat_loss_timer_s` field.*

**Gap 6 — Flare Effectiveness Depends on FR-9 Missile Model:**
`calculate_flare_seduction_probability()` accepts `seeker_intensity_w_sr` from the missile
model. Until FR-9 implements missile seekers, this parameter is unknown. *Suggestion: use
a configurable `cm_default_seeker_intensity_w_sr` config key (default 500 W/sr) as a
placeholder until FR-9 provides actual seeker values.*

**Gap 7 — `radar_ew_simulation.py` Dual ThreatType Definition:**
Once `electronic_warfare.py` is created, `ThreatType` exists in two places. *Suggestion:
immediately after FR-6 implementation, add one line to `radar_ew_simulation.py`:*
```python
# DEPRECATED: Use electronic_warfare.ThreatType instead
from electronic_warfare import ThreatType  # noqa: F401
```
*Full removal deferred until FR-5 `sensors.py` is also complete, at which point
`radar_ew_simulation.py` can be archived.*

---

## 13. Approval

| Role | Name | Date | Decision |
|------|------|------|----------|
| Technical Lead | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |
| Project Manager | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |

---

*End of FR-6-PLAN.md*
