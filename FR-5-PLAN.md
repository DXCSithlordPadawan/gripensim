# FR-5: Sensor and Avionics Suite — Implementation Plan

**Document:** FR-5-PLAN.md
**Requirement Reference:** PRD_Gripen_Flight_Simulator.md §2.1 FR-5
**Date:** 2026-02-17
**Verified Against:** `radar_ew_simulation.py` (2026-02-17), `gripen_config.json` (2026-02-17), `PRD_Gripen_Flight_Simulator.md`, `Gripen_Simulator_Master_Spec.md`
**Verification Status:** All gap claims confirmed against source files. One typo corrected (see Task 2).
**Status:** Draft — Awaiting Approval
**Classification:** Unclassified
**Language:** Python 3.8+
**Primary Target File:** `sensors.py` (new file)
**Secondary Target:** `gripen_config.json` (existing — additive keys only)

---

## 1. Requirement Summary

FR-5 requires the simulator to model the full Gripen sensor and avionics suite including radar
detection physics, multi-mode radar operation, RCS effects, sensor data fusion, cockpit display
presentation, passive infrared search and track, and tactical datalink.

| Sub-Req | Description | Priority |
|---------|-------------|----------|
| FR-5.1 | Implement radar detection using the radar range equation: $P_r = P_t G^2 \lambda^2 \sigma / (4\pi)^3 R^4$ | High |
| FR-5.2 | Support Pulse-Doppler and AESA radar modes with correct mode-transition logic | High |
| FR-5.3 | Model target RCS effects including aspect-angle and frequency dependency | High |
| FR-5.4 | Implement sensor fusion combining radar, IRST, and datalink tracks | High |
| FR-5.5 | Simulate Large Area Display (LAD) and MFD presentation | Medium |
| FR-5.6 | Model IRST detection based on target heat signature | High |
| FR-5.7 | Support Link-16 datalink simulation | Medium |

**Relationship to FR-6:** FR-5 owns all *sensor* and *avionics* logic — the physics of what the
aircraft sees. FR-6 owns all *electronic warfare* logic — jamming, deception, RWR, and
countermeasures. The existing `radar_ew_simulation.py` contains code relevant to both FRs;
this plan creates a clean Python module `sensors.py` for FR-5 scope only. `radar_ew_simulation.py`
is retained as a reference design for the FR-6 plan.

---

## 2. Current State Assessment

A full read of `radar_ew_simulation.py`, both variant blocks in `gripen_config.json`, and the
FR-5 sub-requirements in the PRD and Master Spec was performed. The following gap analysis is
grounded entirely in what those files currently contain.

### 2.1 Gap Analysis

| Sub-Req | Current State in `radar_ew_simulation.py` | Gap |
|---------|-------------------------------------------|-----|
| FR-5.1 | `calculate_detection_range()` correctly inverts the radar range equation to solve for maximum R. `calculate_sensitivity()` computes minimum detectable signal from noise power and required SNR. | **Three defects:** (1) System noise temperature uses hard-coded reference `290 K` — should be a configurable constant. (2) Atmospheric attenuation is a hard-coded scalar `0.95` — no frequency-dependent or range-dependent model. (3) `RadarParameters` is constructed from literals in `example_usage()` with **no connection to `gripen_config.json`**. The avionics block in the JSON (`radar_gain_db`, `radar_peak_power_kw`, `radar_frequency_ghz`, `radar_range_max_km`, `radar_range_min_km`) is never read by this module. |
| FR-5.2 | `RadarMode` enum defines `SEARCH`, `TRACK`, `TWS`, `STT`. `is_aesa: bool` flag distinguishes antenna type. `track_targets()` limits AESA to 20 tracks and Pulse-Doppler to 10. | **Three gaps:** (1) `current_mode` is initialised to `SEARCH` and **never updated** — no `set_mode()` method, no mode transition logic or guards. (2) TWS and STT modes are named in the enum but have no distinct behaviour — all detections use the same `detect_targets()` / `track_targets()` path regardless of mode. (3) AESA "variable gain" specified in the Master Spec §8 is not modelled — gain is fixed at the `RadarParameters.antenna_gain_db` value regardless of beam steering. |
| FR-5.3 | `calculate_effective_rcs()` applies `aspect_factor = 0.3 + 0.7 × cos²(aspect_angle)` — a cosine model over a single `Target.aspect_angle` scalar. | **Two gaps:** (1) No frequency dependency — real RCS varies significantly with radar wavelength; the config `radar_frequency_ghz` is never passed to the RCS model. (2) No own-aircraft RCS value exists anywhere in the config or code — required for jamming calculations in FR-6 and for threat modelling in FR-5.4. |
| FR-5.4 | **Not implemented.** | No sensor fusion class, method, or data structure exists. Each sensor (radar, IRST, datalink) is completely isolated with no shared track table. FR-5.4 requires a fused track picture combining data from all available sensors. |
| FR-5.5 | **Not implemented.** | No display data structure, no LAD/MFD output type, no symbology model. The config specifies distinct display hardware per variant: JAS-39E has `"LAD-Large-Area-Display"`; JAS-39C has `["MFD-Left", "MFD-Center", "MFD-Right"]`. Neither is read or used. |
| FR-5.6 | **Not implemented.** | No `IRSTSystem` class, no heat signature model, no infrared detection range equation. The config has `irst_present: true/false`, `irst_model: "Skyward-G"`, `irst_range_km: 50` for JAS-39E and `irst_present: false` for JAS-39C. None of these keys are loaded or used. |
| FR-5.7 | **Not implemented.** | No datalink class, no message format, no track sharing protocol. The config has `datalink: "Link-16"` for both variants but is never read. |

### 2.2 Config Keys Present but Not Loaded

The following keys exist in `gripen_config.json` under `avionics` for both variants but are
never read by any Python module:

| Key | JAS-39C | JAS-39E | Used? |
|-----|---------|---------|-------|
| `radar_type` | `"Pulse-Doppler"` | `"AESA"` | Never loaded |
| `radar_model` | `"PS-05/A"` | `"Raven ES-05"` | Never loaded |
| `radar_gain_db` | 34.0 | 42.0 | Never loaded |
| `radar_peak_power_kw` | 10.0 | 15.0 | Never loaded |
| `radar_frequency_ghz` | 10.0 | 10.0 | Never loaded |
| `radar_range_max_km` | 120 | 200 | Never loaded |
| `radar_range_min_km` | 0.5 | 0.3 | Never loaded |
| `radar_tracking_capacity` | 10 | 20 | Never loaded |
| `radar_engagement_capacity` | 4 | 6 | Never loaded |
| `irst_present` | `false` | `true` | Never loaded |
| `irst_model` | *(absent)* | `"Skyward-G"` | Never loaded |
| `irst_range_km` | *(absent)* | 50 | Never loaded |
| `ews_model` | `"Basic EW Suite"` | `"MFS Electronic Warfare Suite"` | Never loaded |
| `ew_jamming_power_w` | 1500 | 5000 | Never loaded |
| `sensor_fusion_enabled` | `false` | `true` | Never loaded |
| `datalink` | `"Link-16"` | `"Link-16"` | Never loaded |
| `displays` | `["MFD-Left",...]` | `["LAD-Large-Area-Display"]` | Never loaded |

### 2.3 Additional Defects Found in Existing Code

| Location | Defect | Impact |
|----------|--------|--------|
| `detect_targets()` | Uses `np.random.random()` with no seeded RNG — non-deterministic across calls | Untestable; test results vary between runs |
| `track_targets()` | Track list is a simple list slice — no Kalman filter, no track-ID persistence, no initiation or termination logic | Tracks cannot be associated across time steps |
| `RWRContact.bearing` | Computed as world azimuth `arctan2(dy, dx)` — not relative to aircraft nose | PRD specifies "degrees from nose"; values are wrong by the aircraft's heading angle |
| `assess_jamming_effectiveness()` | Hard-codes `50e6 Hz` radar bandwidth instead of using the actual threat radar's bandwidth | Jamming calculations are wrong unless the target happens to have exactly 50 MHz bandwidth |
| `RadarWarningReceiver._load_threat_library()` | Threat library is hard-coded inline — not configurable | Cannot be extended without code changes; variant-independent |
| `get_track_quality()` | Returns a hard-coded `0.85` — always | Track quality is meaningless as a metric |
| `RadarParameters` | Constructed from literals in `example_usage()` | No connection to `gripen_config.json`; wrong values for both variants |

### 2.4 What Is Already Correct and Must Be Preserved

The following elements in `radar_ew_simulation.py` are architecturally or mathematically sound
and must be carried forward into `sensors.py` as the design basis:

- The radar range equation inversion in `calculate_detection_range()` is mathematically correct.
- The `calculate_sensitivity()` pattern (thermal noise × required SNR) is correct.
- The `Target` dataclass structure is clean — it will be reused unchanged.
- The `RWRContact` dataclass is the correct data shape — bearing calculation needs fixing only.
- The detection probability sigmoid `1 / (1 + exp(10 × (ratio - 0.8)))` is a reasonable model.
- The `RadarMode`, `ThreatType` enums are correct and complete.
- `ElectronicWarfare` and `RadarWarningReceiver` are **FR-6 scope** — not duplicated in `sensors.py`.

---

## 3. Implementation Plan

The plan defines **seven focused implementation tasks**, one per FR-5 sub-requirement. All tasks
produce code in a single new file `sensors.py`. New config keys are added to `gripen_config.json`
where required. `radar_ew_simulation.py` is not modified — it is retained as the FR-6 reference.

All code will follow:
- PEP 8 style guide
- Type hints on all function signatures
- Google-style docstrings on every class and method
- Defensive input validation with `ValueError` for out-of-contract inputs
- `logging` module — no `print()`
- Seeded/injectable RNG for all probabilistic detection — deterministic by default
- No silent failures — boundary violations logged as warnings

---

### Task 1 — FR-5.1: Radar Detection Physics — Config-Wired Range Equation

**Objective:** Implement the radar range equation with all parameters loaded from
`gripen_config.json`, a configurable atmospheric attenuation model, and a deterministic RNG
for detection probability.

**Mathematical Basis:**

The radar range equation solved for maximum detection range:

$$R_{max} = \left(\frac{P_t \cdot G^2 \cdot \lambda^2 \cdot \sigma}{(4\pi)^3 \cdot S_{min}}\right)^{1/4}$$

Where the minimum detectable signal is:

$$S_{min} = k \cdot T_{sys} \cdot B \cdot \text{SNR}_{min}$$

With $T_{sys} = T_{ref} \cdot (F_n - 1)$ and $T_{ref}$ loaded from config (default 290 K).

**Atmospheric attenuation model:**

Free-space range is corrected for two-way atmospheric absorption:

$$R_{effective} = R_{max} \cdot e^{-\alpha_{atm} \cdot R_{max}}$$

Where $\alpha_{atm}$ is the one-way attenuation coefficient in nepers/metre, loaded from
config. Default `2e-7 Np/m` corresponds to approximately 5% loss over 120 km at X-band — matching
the existing `0.95` scalar but now range-dependent and configurable.

**Config loading:**

`AvionicsConfig` is a new dataclass loaded from the `avionics` block of `gripen_config.json`:

```python
@dataclass
class AvionicsConfig:
    """Avionics parameters loaded from JSON for one aircraft variant."""
    radar_type: str                    # "Pulse-Doppler" or "AESA"
    radar_model: str
    radar_gain_db: float
    radar_peak_power_kw: float
    radar_frequency_ghz: float
    radar_range_max_km: float
    radar_range_min_km: float
    radar_tracking_capacity: int
    radar_engagement_capacity: int
    radar_noise_figure_db: float       # New config key
    radar_bandwidth_mhz: float         # New config key
    radar_snr_required_db: float       # New config key
    radar_atm_attenuation_np_m: float  # New config key
    irst_present: bool
    irst_range_km: float               # 0.0 if irst_present is False
    irst_detection_temp_k: float       # New config key — min detectable temp rise
    irst_fov_deg: float                # New config key
    sensor_fusion_enabled: bool
    datalink: str
    datalink_message_rate_hz: float    # New config key
    own_rcs_m2: float                  # New config key — own aircraft RCS
    displays: list
```

**Deterministic RNG:**

`RadarSystem.__init__()` accepts an optional `rng_seed: Optional[int] = None`. When `None`,
uses a time-seeded RNG. When an integer, uses `numpy.random.default_rng(rng_seed)` for fully
reproducible detection sequences. All `np.random.random()` calls replaced with `self._rng`.

**New config keys required (both variants):**

```json
"avionics": {
    "radar_noise_figure_db": 3.0,
    "radar_bandwidth_mhz": 50.0,
    "radar_snr_required_db": 13.0,
    "radar_atm_attenuation_np_m": 2e-7,
    "own_rcs_m2": 2.0
}
```

Note: `own_rcs_m2` is 2.0 m² for JAS-39C and 1.5 m² for JAS-39E (reduced due to AESA
aperture design and airframe shaping — values are representative public estimates).

**New `AvionicsConfig` fields:** All fields listed above.

**Changes to `sensors.py`:**
- New `AvionicsConfig` dataclass at module level
- `SensorSuite.__init__(config_file, variant_index)` loads from JSON — no hard-coded parameters
- `RadarSystem.__init__(config, rng_seed)` — takes `AvionicsConfig`, not `RadarParameters`
- `RadarSystem.calculate_detection_range(rcs, frequency_ghz)` — frequency now a parameter
- `RadarSystem._atmospheric_correction(range_m) -> float` — range-dependent attenuation
- `RadarSystem.calculate_sensitivity() -> float` — uses `T_ref` from config, not hard-coded 290

**Validation criterion (maps to PRD TC-4):** At sea level, a 5 m² target, using JAS-39E
parameters (15 kW, 42 dB gain, 10 GHz), detection range must be within 10% of the value
computed directly from the radar range equation by hand. Non-determinism test: two `detect_targets()`
calls with the same `rng_seed` must return identical results. Different seeds must produce
statistically different results over 1000 trials.

---

### Task 2 — FR-5.2: Radar Modes — Correct Mode Architecture and Transitions

**Objective:** Implement distinct behaviour for all four radar modes with correct transition
guards and AESA-specific interleaved search/track scheduling.

**Mode definitions and behaviours:**

| Mode | Behaviour | Available on |
|------|-----------|--------------|
| `SEARCH` | Wide-area scan, maximum FOV (±60° az, ±45° el). No tracks maintained. Detects and reports contacts. | Both |
| `TWS` (Track-While-Scan) | Reduced FOV scan with simultaneous track maintenance. Tracks up to `radar_tracking_capacity` targets while continuing to scan. | Both (AESA better) |
| `STT` (Single Target Track) | Full antenna gain directed at one designated target. Best range and measurement accuracy. Scan suspended. | Both |
| `TRACK` | Alias for TWS at the class level — retained for API compatibility | Both |

**AESA vs Pulse-Doppler distinction:**

In TWS mode, AESA uses interleaved beam scheduling — the antenna dwells on each tracked
target for one pulse interval and simultaneously allocates beam time for search. Pulse-Doppler
sequentially completes a full scan before updating tracks. The implementation models this as:

- AESA TWS: Track update rate = `prf_hz / num_tracks` — degrades gracefully with more tracks
- PD TWS: Track update rate = `scan_rate_deg_s / fov_deg` scan period — fixed by scan geometry

**AESA variable gain in STT:**

In STT mode, AESA can focus all elements on one target, increasing effective gain by 3 dB
relative to the search gain. Applied as a `stt_gain_bonus_db` additive factor to
`antenna_gain_db` when `is_aesa and mode == STT`. Loaded from config.

**Mode transition logic:**

```python
VALID_TRANSITIONS = {
    RadarMode.SEARCH: {RadarMode.TWS, RadarMode.STT},
    RadarMode.TWS:    {RadarMode.SEARCH, RadarMode.STT},
    RadarMode.STT:    {RadarMode.SEARCH, RadarMode.TWS},
}
```

`set_mode(new_mode, designation_id=None)` validates the transition, resets beam state, and
logs a `WARNING` for invalid transitions without raising — the radar degrades gracefully.
Transitioning to STT requires a `designation_id` (track ID to lock on to); without one a
`ValueError` is raised.

> **Correction note:** An earlier draft of this table used `FlightMode.SEARCH` — a name that
> does not exist. The correct enum member is `RadarMode.SEARCH`. This was caught during
> verification and corrected above.

**New config keys required:**

```json
"avionics": {
    "radar_stt_gain_bonus_db": 3.0,
    "radar_search_fov_az_deg": 60.0,
    "radar_search_fov_el_deg": 45.0,
    "radar_scan_rate_deg_s": 120.0,
    "radar_prf_hz": 10000
}
```

**Changes to `sensors.py`:**
- `RadarSystem.set_mode(mode, designation_id)` — new public method with transition guard
- `RadarSystem._compute_effective_gain()` — returns gain with STT bonus if applicable
- `RadarSystem._get_detection_candidates(targets, mode)` — FOV filtering varies by mode
- `RadarSystem.update(targets, own_position, own_heading_rad, dt)` — replaces bare `detect_targets()`; dispatches by mode

**Validation criterion:** In SEARCH mode, targets outside ±60° azimuth from nose must not
be returned. Transitioning from SEARCH to STT without a `designation_id` must raise `ValueError`.
In STT mode with an AESA radar, effective antenna gain must be `radar_gain_db + stt_gain_bonus_db`.
Mode set to an invalid transition (e.g., STT→STT) must log WARNING and leave mode unchanged.

---

### Task 3 — FR-5.3: RCS Model with Aspect Angle, Frequency, and Own-Aircraft RCS

**Objective:** Enhance the RCS model with frequency-dependent scaling and expose the own-aircraft
RCS from config for use by threat assessment and FR-6 jamming calculations.

**Mathematical Basis:**

Real RCS scales with the square of wavelength for Rayleigh-regime targets and varies for
resonance and optical regimes. For a jet fighter in the optical regime, a simplified
frequency-scaling correction is applied:

$$\sigma_{eff}(\lambda) = \sigma_{ref} \cdot \left(\frac{\lambda_{ref}}{\lambda}\right)^{k_{freq}} \cdot f_{aspect}(\theta)$$

Where $\lambda_{ref}$ is the reference wavelength at which `target.rcs` was measured (X-band,
0.03 m), $\lambda$ is the current radar wavelength, and $k_{freq}$ is a frequency-scaling
exponent (default 0.25 — weak scaling for large metallic targets). $f_{aspect}$ is the existing
cosine model retained from the reference code.

**Own-aircraft RCS:**

A `SensorSuite.own_rcs_m2` property returns `config.own_rcs_m2`. This is consumed by
FR-6 EW calculations (burn-through range) through the `SensorSuite` interface rather than
requiring FR-6 to re-read the config independently.

**Heading-corrected aspect angle:**

The current code passes `target.aspect_angle` as a pre-computed field. The correct aspect
angle must account for the radar's heading relative to the target:

```python
def _compute_aspect_angle(
    own_position: np.ndarray,
    own_heading_rad: float,
    target: Target
) -> float:
    """Compute aspect angle of radar line-of-sight relative to own heading."""
    los_vector = target.position - own_position
    los_azimuth = np.arctan2(los_vector[1], los_vector[0])
    return los_azimuth - own_heading_rad  # In [-π, π]
```

This replaces the requirement for callers to pre-populate `target.aspect_angle`.

**New `AircraftConfig` field (existing JSON key, new loader):**

```python
own_rcs_m2: float    # Already added to new config key in Task 1
```

**New config keys required:** `radar_rcs_freq_exponent` (default 0.25), `radar_rcs_ref_wavelength_m`
(default 0.03) — both under `avionics`.

**Changes to `sensors.py`:**
- `RadarSystem.calculate_effective_rcs(target, own_position, own_heading_rad, wavelength_m) -> float`
  replaces old `calculate_effective_rcs(target)`
- Add `RadarSystem._compute_aspect_angle(own_position, own_heading_rad, target) -> float`
- `SensorSuite.own_rcs_m2: float` property

**Validation criterion:** At X-band (0.03 m wavelength, the reference), `calculate_effective_rcs()`
must return `target.rcs × f_aspect` within floating-point precision. At S-band (0.1 m),
effective RCS must be larger than at X-band (longer wavelength → lower frequency → generally
larger RCS for physical targets). Head-on aspect (0°) must return a lower RCS than beam
aspect (90°).

---

### Task 4 — FR-5.4: Sensor Fusion — Unified Fused Track Table

**Objective:** Implement a sensor fusion engine that combines radar, IRST, and datalink
observations into a single fused track table with track-ID persistence.

**Mathematical Basis — Track Association:**

Association between a new observation and an existing track uses a Mahalanobis-distance-like
gate. For simplicity (appropriate to a simulator), a fixed positional gate is used:

$$d_{gate}(obs, track) = \|pos_{obs} - pos_{track,predicted}\|_2 < R_{gate}$$

Where $R_{gate}$ is the gating radius (default 500 m for radar, 2000 m for IRST due to lower
angular resolution). Observations within the gate are associated with the nearest track;
observations outside the gate initiate a new tentative track.

**Fused track data structure:**

```python
@dataclass
class FusedTrack:
    """A single fused track combining data from one or more sensors."""
    track_id: int                         # Persistent integer ID
    position: np.ndarray                  # Best estimated position [x, y, z] (m)
    velocity: np.ndarray                  # Best estimated velocity [vx, vy, vz] (m/s)
    position_uncertainty_m: float         # 1-sigma position uncertainty
    contributing_sensors: List[str]       # e.g. ["RADAR", "IRST", "DATALINK"]
    radar_rcs_m2: Optional[float]         # RCS estimate if radar contributing
    irst_temp_k: Optional[float]          # Heat signature if IRST contributing
    threat_type: Optional[str]            # Classification if RWR contributing (FR-6 input)
    confidence: float                     # Track confidence [0.0, 1.0]
    age_s: float                          # Time since first detection
    last_update_s: float                  # Simulation timestamp of last update
    is_confirmed: bool                    # True after N consecutive updates
```

**Fusion algorithm:**

Track position and velocity are updated using a simple complementary filter — a weighted
average of sensor estimates weighted by `1 / position_uncertainty`:

$$\hat{x}_{fused} = \frac{\sum_i w_i \cdot x_i}{\sum_i w_i}, \quad w_i = \frac{1}{\sigma_i^2}$$

This is a simplified but physically correct fusion model appropriate for simulator fidelity.
A full Kalman filter is documented as a future upgrade gap (Section 12, Gap 1).

**Track lifecycle:**

- **Tentative:** Observed once; not yet confirmed. Not reported to display layer.
- **Confirmed:** Observed in ≥ 2 of the last 3 update cycles. Reported to display layer.
- **Coasted:** Not updated for up to `track_coast_time_s` seconds. Position extrapolated from velocity.
- **Dropped:** Not updated for longer than `track_coast_time_s`. Removed from table.

**Fusion gating — variant-dependent:**

`sensor_fusion_enabled: false` for JAS-39C means the fusion engine returns only radar tracks,
tagged with sensor `"RADAR"` only — no IRST or datalink fusion. This preserves variant
fidelity without requiring separate code paths.

**New config keys required:**

```json
"avionics": {
    "fusion_radar_gate_m": 500.0,
    "fusion_irst_gate_m": 2000.0,
    "fusion_track_coast_time_s": 10.0,
    "fusion_confirm_threshold": 2
}
```

**Changes to `sensors.py`:**
- New `FusedTrack` dataclass at module level
- New `SensorFusionEngine` class
  - `__init__(config: AvionicsConfig, rng_seed: Optional[int])`
  - `update(radar_contacts, irst_contacts, datalink_messages, timestamp_s) -> List[FusedTrack]`
  - `_associate_or_initiate(observation, sensor_name) -> int` — returns track ID
  - `_predict_tracks(dt: float)` — extrapolates coasted tracks
  - `_prune_tracks(timestamp_s: float)` — drops stale tracks
  - `get_confirmed_tracks() -> List[FusedTrack]`
- `SensorFusionEngine` instantiated inside `SensorSuite`

**Validation criterion:** Two radar observations at the same position on consecutive updates
must produce one confirmed track, not two. An IRST contact within `fusion_irst_gate_m` of an
existing radar track must merge into that track with `contributing_sensors = ["RADAR", "IRST"]`.
A track not updated for longer than `track_coast_time_s` must be absent from
`get_confirmed_tracks()`. With `sensor_fusion_enabled=False`, IRST observations must not
appear in any fused track.

---

### Task 5 — FR-5.5: Display Model — LAD and MFD Presentation

**Objective:** Produce a structured display output dataclass representing the tactical situation
as it would appear on the JAS-39E Large Area Display or JAS-39C MFD suite.

**Design principle:**

FR-5.5 does not render graphics — that is the game engine's responsibility. It defines the
**data contract** for what the display layer receives: a well-structured Python dataclass that
a visual layer (Unity, Unreal, or a 2D canvas) can consume directly without further physics
computation.

**Display symbology data structures:**

```python
@dataclass
class TrackSymbol:
    """One track symbol to be drawn on the tactical display."""
    track_id: int
    display_x: float             # Normalised display coordinate [-1.0, 1.0]
    display_y: float             # Normalised display coordinate [-1.0, 1.0]
    range_km: float
    bearing_deg: float           # From own nose
    closure_rate_m_s: float      # Positive = closing
    altitude_m: float
    sensor_icons: List[str]      # e.g. ["R"] for radar, ["I"] for IRST, ["D"] for datalink
    threat_level: int            # 0=unknown, 1=friendly, 2=neutral, 3=hostile
    is_designated: bool          # True if currently STT-locked or designated for weapons

@dataclass
class OwnshipSymbol:
    """Own-aircraft status for display."""
    heading_deg: float
    airspeed_m_s: float
    altitude_m: float
    g_load: float
    radar_mode: str              # "SEARCH", "TWS", "STT"
    irst_active: bool
    datalink_active: bool
    fuel_kg: float

@dataclass
class DisplayOutput:
    """Complete display data packet — one per display update cycle."""
    display_type: str            # "LAD" or "MFD"
    timestamp_s: float
    ownship: OwnshipSymbol
    tracks: List[TrackSymbol]
    rwr_contacts: List[dict]     # Passed through from FR-6 RWR — see Section 8
    active_warnings: List[str]   # e.g. ["STALL", "MACH_EXCEEDED"] from FR-1 / FR-2
    range_scale_km: float        # Current display range ring scale
```

**Variant-dependent display type:**

`SensorSuite.generate_display_output()` checks `config.displays`:
- If `displays == ["LAD-Large-Area-Display"]` → `display_type = "LAD"`, wider range scale default (200 km)
- Otherwise → `display_type = "MFD"`, narrower default range scale (120 km)

**Track-to-symbol conversion:**

`FusedTrack` objects are converted to `TrackSymbol` objects by computing bearing and range
relative to own position and heading. Bearing is explicitly computed as:

```python
bearing_deg = (np.degrees(np.arctan2(dy, dx)) - own_heading_deg) % 360
```

This corrects the existing `radar_ew_simulation.py` bearing defect (world azimuth vs nose-relative).

**New config keys required:** None — display type is inferred from existing `displays` key.

**Changes to `sensors.py`:**
- New `TrackSymbol`, `OwnshipSymbol`, `DisplayOutput` dataclasses
- `SensorSuite.generate_display_output(own_state, timestamp_s, rwr_contacts, warnings) -> DisplayOutput`
- `SensorSuite._track_to_symbol(track, own_position, own_heading_deg) -> TrackSymbol`

**Validation criterion:** Own-aircraft heading 090° (East), target at [10000, 0, 0] (directly
North). `bearing_deg` in `TrackSymbol` must be 270° (target is to the left of nose when
heading East). LAD display type must be selected for `variant_index=1` (JAS-39E). MFD for
`variant_index=0` (JAS-39C).

---

### Task 6 — FR-5.6: IRST System — Infrared Detection Model

**Objective:** Implement an IRST detection model based on target heat signature and atmospheric
IR transmission, only active on variants where `irst_present: true`.

**Mathematical Basis:**

IRST detection range is estimated from the target's infrared irradiance at the sensor:

$$E_{target} = \frac{I_{target}(\theta)}{R^2 \cdot \tau_{atm}}$$

Where $I_{target}(\theta)$ is the target IR intensity in watts/steradian (aspect-dependent),
$R$ is range, and $\tau_{atm}$ is atmospheric IR transmittance (simplified as an exponential
decay). Detection occurs when $E_{target} \geq E_{NEFD}$ (Noise Equivalent Flux Density of the
sensor), so the maximum detection range is:

$$R_{max,IRST} = \sqrt{\frac{I_{target}(\theta) \cdot \tau_{atm}}{E_{NEFD}}}$$

In the absence of detailed target IR intensity data, the intensity is approximated from the
target's engine exhaust temperature and nozzle area. A simplified three-category model is used:
fighter (high intensity), transport (medium), missile (very high at motor burn, zero coast).

**IRST vs radar comparison:**

IRST is passive — it does not emit radiation. This means:
1. IRST cannot be jammed by noise jammers (FR-6)
2. IRST cannot measure target range directly — range is not computable from a single sensor
3. IRST provides bearing and elevation to high accuracy, but range only via datalink correlation
   or triangulation (handled by FR-5.4 fusion engine)

**IRSTContact dataclass:**

```python
@dataclass
class IRSTContact:
    """One IRST detection — bearing and elevation only, no direct range."""
    bearing_rad: float           # From own nose (rad)
    elevation_rad: float         # From horizontal (rad)
    signal_strength_w_m2: float  # IR irradiance at sensor
    estimated_intensity_w_sr: float  # Estimated source intensity
    aspect_category: str         # "tail" | "side" | "head" (tail is hottest)
```

**Variant guard:**

`IRSTSystem.update()` returns an empty list immediately if `config.irst_present is False`.
This is logged at `DEBUG` level, not as a warning. The JAS-39C caller will never receive IRST
contacts but will not error.

**New config keys required (JAS-39E only — JAS-39C does not have IRST):**

```json
"avionics": {
    "irst_nefd_w_m2": 1e-13,
    "irst_fov_deg": 90.0,
    "irst_atm_transmittance": 0.7,
    "irst_detection_temp_k": 400.0
}
```

For JAS-39C, these keys can be omitted entirely or set to `null` — the loader uses
`dict.get(key, default)` with safe defaults and the variant guard prevents any IRST computation.

**Changes to `sensors.py`:**
- New `IRSTContact` dataclass at module level
- New `IRSTSystem` class
  - `__init__(config: AvionicsConfig, rng_seed: Optional[int])`
  - `update(targets, own_position, own_heading_rad, own_velocity_m_s) -> List[IRSTContact]`
  - `_compute_ir_intensity(target, aspect_angle_rad) -> float`
  - `_atmospheric_ir_transmittance(range_m) -> float`
  - `_compute_bearing_elevation(target, own_position, own_heading_rad) -> Tuple[float, float]`
- `SensorSuite` instantiates `IRSTSystem` only when `config.irst_present is True`

**Validation criterion:** With `irst_present=False` (JAS-39C), `IRSTSystem.update()` must
return `[]` without computation. With `irst_present=True` (JAS-39E), a target at
`irst_range_km × 0.5` km must be detected (within 50% of max range). A target beyond
`irst_range_km × 1.5` km must produce an empty result. Tail-aspect IR intensity must be
greater than head-on for the same target.

---

### Task 7 — FR-5.7: Link-16 Datalink Simulation

**Objective:** Implement a Link-16 datalink model that shares fused track data with simulated
wingmen/GCI, injects externally-sourced contacts into the local track table, and supports the
medium-frequency update loop (1–10 Hz as specified in PRD §3.2).

**Design scope:**

Full Link-16 message encoding (J-series messages) is out of scope for a flight simulator.
The implementation models the *functional effect* of Link-16: remote participants share their
own track tables at a configurable message rate, and received tracks are injected into the local
fusion engine as `"DATALINK"` sensor observations.

**DataLink message structures:**

```python
@dataclass
class DataLinkTrackMessage:
    """One track report transmitted over datalink."""
    originator_id: int           # Simulated unit number (1–63 in a J-series network)
    track_id: int                # Originator's local track ID
    position: np.ndarray         # [x, y, z] in metres (NED)
    velocity: np.ndarray         # [vx, vy, vz] in m/s
    timestamp_s: float           # Time of observation
    quality: float               # Track quality [0.0, 1.0]

@dataclass
class DataLinkOwnshipMessage:
    """Own-aircraft position report transmitted to network."""
    originator_id: int
    position: np.ndarray
    velocity: np.ndarray
    timestamp_s: float
    fuel_kg: float
    radar_mode: str
```

**Datalink engine:**

```python
class DataLinkSystem:
    def __init__(self, config: AvionicsConfig, unit_id: int = 1) -> None: ...
    def receive_messages(self, messages: List[DataLinkTrackMessage]) -> None:
        """Buffer incoming track reports for next fusion cycle."""
    def generate_ownship_report(self, own_state, timestamp_s) -> DataLinkOwnshipMessage:
        """Create own-position report for transmission to network participants."""
    def get_pending_tracks(self) -> List[DataLinkTrackMessage]:
        """Return buffered received tracks and clear the buffer."""
    def should_transmit(self, timestamp_s: float) -> bool:
        """Return True when it is time to transmit based on message_rate_hz."""
```

**Update rate:**

`datalink_message_rate_hz` from config (default 5 Hz for Link-16 tactical track data). The
simulation calls `DataLinkSystem.should_transmit()` each physics update and transmits only when
the elapsed time since last transmission exceeds `1.0 / datalink_message_rate_hz`.

**New config keys required:**

```json
"avionics": {
    "datalink_message_rate_hz": 5.0,
    "datalink_unit_id": 1
}
```

**Changes to `sensors.py`:**
- New `DataLinkTrackMessage`, `DataLinkOwnshipMessage` dataclasses
- New `DataLinkSystem` class with all methods listed above
- `SensorSuite.datalink` attribute exposed as public property
- `SensorFusionEngine.update()` accepts `datalink_messages: List[DataLinkTrackMessage]` — already
  in its signature per Task 4

**Validation criterion:** `should_transmit()` must return `True` exactly once per
`1.0 / datalink_message_rate_hz` seconds across 10 simulated seconds. A datalink track
message injected into `SensorFusionEngine.update()` at a location with no radar/IRST coverage
must produce a confirmed fused track tagged `["DATALINK"]`. Repeated datalink messages for the
same track ID from the same originator must update rather than duplicate the fused track.

---

## 4. File Change Summary

| File | Change Type | Scope |
|------|-------------|-------|
| `sensors.py` | **Create (new)** | Complete FR-5 implementation — all 7 tasks |
| `gripen_config.json` | Add | New `avionics` sub-keys for both variants (all additive) |
| `radar_ew_simulation.py` | **No change** | Retained as FR-6 reference design |
| `physics_engine.py` | **No change** | FR-5 reads `StateVector` indirectly via `SensorSuite` interface |

### 4.1 New File Structure: `sensors.py`

```
sensors.py
├── Module-level imports and constants
├── Enumerations
│   ├── RadarMode  (reused from radar_ew_simulation.py design)
│   └── ThreatType (reused — shared with FR-6 via import)
├── Dataclasses
│   ├── AvionicsConfig
│   ├── Target          (reused from radar_ew_simulation.py design)
│   ├── IRSTContact
│   ├── FusedTrack
│   ├── TrackSymbol
│   ├── OwnshipSymbol
│   ├── DisplayOutput
│   ├── DataLinkTrackMessage
│   └── DataLinkOwnshipMessage
├── RadarSystem
│   ├── __init__(config, rng_seed)
│   ├── update(targets, own_position, own_heading_rad, dt) -> List[Target]
│   ├── set_mode(mode, designation_id)
│   ├── calculate_detection_range(rcs, wavelength_m) -> float
│   ├── calculate_sensitivity() -> float
│   ├── _compute_effective_gain() -> float
│   ├── _atmospheric_correction(range_m) -> float
│   ├── calculate_effective_rcs(target, own_position, own_heading_rad) -> float
│   └── _compute_aspect_angle(own_position, own_heading_rad, target) -> float
├── IRSTSystem
│   ├── __init__(config, rng_seed)
│   ├── update(targets, own_position, own_heading_rad, own_velocity_m_s) -> List[IRSTContact]
│   ├── _compute_ir_intensity(target, aspect_angle_rad) -> float
│   ├── _atmospheric_ir_transmittance(range_m) -> float
│   └── _compute_bearing_elevation(target, own_position, own_heading_rad) -> Tuple
├── SensorFusionEngine
│   ├── __init__(config, rng_seed)
│   ├── update(radar_contacts, irst_contacts, datalink_messages, timestamp_s) -> List[FusedTrack]
│   ├── get_confirmed_tracks() -> List[FusedTrack]
│   ├── _associate_or_initiate(observation, sensor_name) -> int
│   ├── _predict_tracks(dt) -> None
│   └── _prune_tracks(timestamp_s) -> None
├── DataLinkSystem
│   ├── __init__(config, unit_id)
│   ├── receive_messages(messages) -> None
│   ├── generate_ownship_report(own_state, timestamp_s) -> DataLinkOwnshipMessage
│   ├── get_pending_tracks() -> List[DataLinkTrackMessage]
│   └── should_transmit(timestamp_s) -> bool
├── SensorSuite  (top-level integration class)
│   ├── __init__(config_file, variant_index, rng_seed)
│   ├── update(own_state, targets, datalink_in, timestamp_s) -> DisplayOutput
│   ├── generate_display_output(own_state, timestamp_s, rwr_contacts, warnings) -> DisplayOutput
│   ├── own_rcs_m2: float  (property)
│   └── datalink: DataLinkSystem  (property)
└── example_usage()
```

---

## 5. Task Dependency and Implementation Order

```mermaid
flowchart TD
    T1["Task 1\nRadar Physics\n& Config Wiring\nFR-5.1"] --> T2["Task 2\nRadar Modes\nFR-5.2"]
    T1 --> T3["Task 3\nRCS Model\nFR-5.3"]
    T2 --> T4["Task 4\nSensor Fusion\nFR-5.4"]
    T3 --> T4
    T6["Task 6\nIRST\nFR-5.6"] --> T4
    T7["Task 7\nDatalink\nFR-5.7"] --> T4
    T4 --> T5["Task 5\nDisplay Model\nFR-5.5"]

    style T1 fill:#2563eb,color:#fff
    style T2 fill:#16a34a,color:#fff
    style T3 fill:#16a34a,color:#fff
    style T6 fill:#16a34a,color:#fff
    style T7 fill:#16a34a,color:#fff
    style T4 fill:#9333ea,color:#fff
    style T5 fill:#dc2626,color:#fff
```

**Recommended implementation sequence:**

1. **Task 1** (Radar physics + config wiring) — establishes `AvionicsConfig`; all other tasks
   depend on it
2. **Task 3** (RCS model) — depends on config wavelength; self-contained otherwise
3. **Task 2** (Radar modes) — builds on Task 1 radar parameters; adds mode logic
4. **Task 6** (IRST) — independent of radar; needs `AvionicsConfig`; feeds Task 4
5. **Task 7** (Datalink) — independent of all sensor hardware; feeds Task 4
6. **Task 4** (Sensor fusion) — requires Tasks 2, 3, 6, 7 all stable
7. **Task 5** (Display model) — final layer; consumes Task 4 fused tracks

---

## 6. Test Cases

Tests will be written as Python `unittest` test cases in a new file `test_sensors.py`.

| Test ID | FR Sub-Req | Description | Pass Criterion |
|---------|------------|-------------|----------------|
| T5-1a | FR-5.1 | Range equation at known parameters | Computed range within 1% of hand-calculated value |
| T5-1b | FR-5.1 | Config loading JAS-39C | `radar_gain_db == 34.0`, `radar_peak_power_kw == 10.0` |
| T5-1c | FR-5.1 | Config loading JAS-39E | `radar_gain_db == 42.0`, `radar_peak_power_kw == 15.0` |
| T5-1d | FR-5.1 | Deterministic detection with seed | Two calls with same seed return identical results |
| T5-1e | FR-5.1 | Atmospheric correction is range-dependent | `_atmospheric_correction(10000)` < `_atmospheric_correction(1000)` |
| T5-1f | FR-5.1 | Target beyond max range not detected | Target at `range_max_km × 1.5` returns empty detection list |
| T5-2a | FR-5.2 | STT without designation raises ValueError | `set_mode(STT)` with no ID raises `ValueError` |
| T5-2b | FR-5.2 | Invalid transition logged, not raised | STT→STT logs WARNING, mode unchanged |
| T5-2c | FR-5.2 | AESA STT gain bonus applied | Effective gain = `radar_gain_db + stt_gain_bonus_db` in STT |
| T5-2d | FR-5.2 | SEARCH mode rejects off-boresight targets | Target at 65° azimuth from nose not returned in SEARCH |
| T5-2e | FR-5.2 | TWS tracks while scanning | Tracked targets returned while new contacts processed |
| T5-3a | FR-5.3 | RCS at reference wavelength unchanged | At 0.03 m wavelength, `effective_rcs == rcs × f_aspect` |
| T5-3b | FR-5.3 | S-band RCS larger than X-band | `effective_rcs(0.1 m) > effective_rcs(0.03 m)` for same target |
| T5-3c | FR-5.3 | Head-on RCS less than beam aspect | `rcs(aspect=0°) < rcs(aspect=90°)` |
| T5-3d | FR-5.3 | Own RCS from config | `sensor_suite.own_rcs_m2 == config.own_rcs_m2` |
| T5-4a | FR-5.4 | Two observations → one confirmed track | Same position detected twice → single confirmed track |
| T5-4b | FR-5.4 | IRST merges with radar track | IRST contact within gate → `contributing_sensors == ["RADAR", "IRST"]` |
| T5-4c | FR-5.4 | Stale track pruned | Track not updated for `coast_time + 1 s` absent from confirmed list |
| T5-4d | FR-5.4 | Fusion disabled on JAS-39C | IRST contact not in fused tracks when `sensor_fusion_enabled=False` |
| T5-4e | FR-5.4 | Datalink track appears without radar | DL track in coverage gap → confirmed track tagged `["DATALINK"]` |
| T5-5a | FR-5.5 | Bearing from nose correct | Target due North, heading East → `bearing_deg == 270°` |
| T5-5b | FR-5.5 | LAD selected for JAS-39E | `display_type == "LAD"` at `variant_index=1` |
| T5-5c | FR-5.5 | MFD selected for JAS-39C | `display_type == "MFD"` at `variant_index=0` |
| T5-5d | FR-5.5 | Designated track has `is_designated=True` | STT-locked track symbol has `is_designated=True` |
| T5-6a | FR-5.6 | No IRST on JAS-39C | `IRSTSystem.update()` returns `[]` for JAS-39C |
| T5-6b | FR-5.6 | Detection within range | Target at 50% `irst_range_km` detected with non-zero irradiance |
| T5-6c | FR-5.6 | No detection beyond range | Target at 150% `irst_range_km` returns empty list |
| T5-6d | FR-5.6 | Tail hotter than head-on | `ir_intensity(tail) > ir_intensity(head-on)` for same target |
| T5-7a | FR-5.7 | Transmit rate correct | `should_transmit()` returns `True` exactly 5 times in 1 second at 5 Hz |
| T5-7b | FR-5.7 | Received track in fused table | Injected DL message appears as confirmed track |
| T5-7c | FR-5.7 | Duplicate DL track updates, not duplicates | Two messages for same track_id → one fused track entry |
| T5-INT-1 | All | Full sensor update cycle — JAS-39E | All sensors active; fused tracks on LAD display; no NaN; no duplicates |
| T5-INT-2 | All | Full sensor update cycle — JAS-39C | Radar only; MFD display; IRST contacts absent; DL operational |

---

## 7. Risks and Mitigations

| Risk | Likelihood | Impact | Mitigation |
|------|------------|--------|------------|
| `AvionicsConfig` missing IRST keys for JAS-39C breaks loader | Medium | Medium | Use `dict.get(key, default)` for all optional IRST keys; document which keys are variant-specific |
| Fusion gate radius too tight causes missed associations at high target speeds | Medium | Medium | Default gates are configurable in JSON; document recommended tuning values |
| Non-determinism from uncontrolled RNG propagates to integration tests | High | Medium | All tests pass `rng_seed=42`; `example_usage()` documents the seed parameter |
| Datalink message buffering creates memory leak if messages not consumed | Low | Low | `get_pending_tracks()` clears buffer on read; add max buffer size of 100 messages with overflow warning |
| Bearing calculation change (nose-relative) breaks callers using old world-azimuth convention | Medium | Medium | `DisplayOutput.tracks[].bearing_deg` is explicitly documented as "from nose"; old convention is documented as a defect in this plan |
| Track ID integer overflow in long sessions | Low | Low | Use modulo wrap at `2^31 − 1`; document in `FusedTrack` docstring |
| `radar_ew_simulation.py` `ElectronicWarfare.assess_jamming_effectiveness()` hard-codes 50 MHz bandwidth — FR-6 must read `own_rcs_m2` from `SensorSuite` | Medium | Low | Document in Section 8 cross-reference; this plan adds `own_rcs_m2` to `AvionicsConfig` for FR-6 to consume |

---

## 8. Relationship to Other Plans

| Plan | Interaction with FR-5 |
|------|----------------------|
| FR-1-PLAN | `StateVector` provides `state.u, v, w` for airspeed and `state.z` for altitude. `FlightEnvelopeState.mach_exceeded` and `stall_onset` are included in `DisplayOutput.active_warnings`. No structural change to FR-1 required. |
| FR-2-PLAN | `FCSOutput.active_mode` populates `OwnshipSymbol.radar_mode` context. `FCSOutput.warnings` feeds `DisplayOutput.active_warnings`. No change to FR-2 required. |
| FR-3-PLAN | `PropulsionState.n1_fraction` can populate an engine status field in `OwnshipSymbol` (suggested Gap 4 below). `PropulsionState.fuel_flow_kg_s` determines remaining fuel for `OwnshipSymbol.fuel_kg`. |
| FR-6-PLAN | FR-6 `ElectronicWarfare.assess_jamming_effectiveness()` requires own-aircraft RCS — consumed from `SensorSuite.own_rcs_m2`. FR-6 `RadarWarningReceiver` produces `RWRContact` list passed into `SensorSuite.generate_display_output()` via the `rwr_contacts` parameter — FR-5 does not compute RWR, it only displays it. FR-6 is the **consumer** of `radar_ew_simulation.py`; FR-5 is not. |
| FR-8-PLAN | FR-8's modular architecture must support runtime substitution of `SensorSuite` per variant. `SensorSuite.__init__(config_file, variant_index)` already supports this via the `variant_index` parameter — consistent with FR-3's `PhysicsEngine(variant_index)`. |

### 8.1 The Sensor Update Loop

FR-5 runs at the medium-frequency loop (60–120 Hz) per PRD §3.2. The integration loop
structure is:

```mermaid
sequenceDiagram
    participant Physics as physics_engine.py (FR-1/FR-3)
    participant FCS as fcs.py (FR-2)
    participant Sensors as sensors.py (FR-5)
    participant Display as Game Engine Display

    loop Every ~16.7 ms at 60 Hz
        Physics->>Sensors: StateVector (position, velocity, heading)
        Sensors->>Sensors: RadarSystem.update()
        Sensors->>Sensors: IRSTSystem.update()
        Sensors->>Sensors: DataLinkSystem.get_pending_tracks()
        Sensors->>Sensors: SensorFusionEngine.update()
        FCS->>Sensors: FCSOutput.warnings + active_mode
        Sensors->>Display: DisplayOutput (fused tracks, symbology)
    end
```

---

## 9. New Config Keys Summary

All keys below are additive — no existing keys are changed or removed.

| JSON Path | Key | JAS-39C Default | JAS-39E Default | Purpose |
|-----------|-----|-----------------|-----------------|---------|
| `avionics` | `radar_noise_figure_db` | 3.5 | 3.0 | Receiver noise figure |
| `avionics` | `radar_bandwidth_mhz` | 50.0 | 50.0 | Radar receiver bandwidth |
| `avionics` | `radar_snr_required_db` | 13.0 | 13.0 | Minimum SNR for detection |
| `avionics` | `radar_atm_attenuation_np_m` | 2e-7 | 2e-7 | One-way atm. attenuation coefficient |
| `avionics` | `radar_stt_gain_bonus_db` | 0.0 | 3.0 | AESA STT gain bonus (0 for PD) |
| `avionics` | `radar_search_fov_az_deg` | 60.0 | 60.0 | Search scan azimuth half-angle |
| `avionics` | `radar_search_fov_el_deg` | 45.0 | 45.0 | Search scan elevation half-angle |
| `avionics` | `radar_scan_rate_deg_s` | 120.0 | 120.0 | Antenna scan rate |
| `avionics` | `radar_prf_hz` | 10000 | 10000 | Pulse repetition frequency |
| `avionics` | `radar_rcs_freq_exponent` | 0.25 | 0.25 | Frequency-scaling exponent for RCS |
| `avionics` | `radar_rcs_ref_wavelength_m` | 0.03 | 0.03 | Reference wavelength for RCS values |
| `avionics` | `own_rcs_m2` | 2.0 | 1.5 | Own-aircraft RCS (for EW / threat use) |
| `avionics` | `fusion_radar_gate_m` | 500.0 | 500.0 | Radar track association gate radius |
| `avionics` | `fusion_irst_gate_m` | 2000.0 | 2000.0 | IRST track association gate radius |
| `avionics` | `fusion_track_coast_time_s` | 10.0 | 10.0 | Time before track is dropped |
| `avionics` | `fusion_confirm_threshold` | 2 | 2 | Observations needed to confirm track |
| `avionics` | `irst_nefd_w_m2` | *(n/a)* | 1e-13 | IRST sensor sensitivity |
| `avionics` | `irst_fov_deg` | *(n/a)* | 90.0 | IRST field of view half-angle |
| `avionics` | `irst_atm_transmittance` | *(n/a)* | 0.7 | Atmospheric IR transmittance |
| `avionics` | `irst_detection_temp_k` | *(n/a)* | 400.0 | Minimum target temp for detection |
| `avionics` | `datalink_message_rate_hz` | 5.0 | 5.0 | Link-16 track update rate |
| `avionics` | `datalink_unit_id` | 1 | 1 | Simulated Link-16 unit ID |

---

## 10. Definition of Done

FR-5 is considered complete when:

- [ ] `sensors.py` created with all seven tasks implemented
- [ ] All 34 test cases in `test_sensors.py` pass, including both integration tests
- [ ] `gripen_config.json` contains all 22 new `avionics` keys for both variants
- [ ] `AvionicsConfig` dataclass loads all new and existing avionics keys from JSON
- [ ] `RadarSystem` loads parameters from `AvionicsConfig` — no hard-coded literals remain
- [ ] `RadarSystem` uses seeded RNG — all detection tests are deterministic
- [ ] Radar mode transitions are guarded and logged — no silent no-ops
- [ ] IRST returns empty list on JAS-39C (`irst_present=False`) without error
- [ ] `SensorFusionEngine` produces persistent track IDs across update cycles
- [ ] Fusion disabled on JAS-39C — IRST contacts do not appear in fused tracks
- [ ] `DisplayOutput.tracks[].bearing_deg` is nose-relative (not world azimuth)
- [ ] `SensorSuite.own_rcs_m2` property available for FR-6 consumption
- [ ] `DataLinkSystem.should_transmit()` fires at exactly `datalink_message_rate_hz`
- [ ] `radar_ew_simulation.py` is unchanged
- [ ] `physics_engine.py` is unchanged
- [ ] No `print()` — all diagnostics via `logging`
- [ ] `example_usage()` demonstrates both variants with seeded RNG

---

## 11. Out of Scope for This Plan

- Electronic warfare — noise jamming, DRFM, burn-through (FR-6)
- Radar Warning Receiver logic and threat library (FR-6)
- Countermeasure dispensing — chaff and flare (FR-6)
- Weapon employment zone computation (FR-9)
- Full Kalman filter track estimator (documented as Gap 1 below)
- Real J-series Link-16 message encoding
- Three-axis RCS measurement model with full aspect-angle matrix
- Terrain masking effects on sensor ranges
- IFF (Identification Friend or Foe) transponder simulation
- Head-Up Display (HUD) rendering — display *data* is produced, rendering is game engine scope

---

## 12. Identified Plan Gaps and Suggested Resolutions

**Gap 1 — Kalman Filter Track Estimator:**
The fusion engine uses a fixed-gate complementary filter. A proper Kalman filter would provide
optimal track estimates with covariance propagation, better handling of manoeuvring targets,
and a principled measurement noise model. *Suggestion: implement as a drop-in replacement for
`_associate_or_initiate()` in a post-FR-5 upgrade. The `FusedTrack.position_uncertainty_m`
field is already defined to carry Kalman covariance when available.*

**Gap 2 — Terrain Masking:**
Both radar and IRST detection ranges assume line-of-sight. Low-level targets behind terrain
features are not masked. *Suggestion: add a `terrain_masked: bool` flag to `FusedTrack` and
a stub `_check_line_of_sight()` method that always returns `True` for FR-5 scope, to be
implemented when a terrain model is available.*

**Gap 3 — IRST Range Measurement via Fusion:**
IRST provides bearing and elevation only — no range. The fusion engine uses the datalink or
radar range to resolve IRST-only tracks. Tracks detected only by IRST have
`position_uncertainty_m` set to a large default (10,000 m) to reflect this. *Suggestion:
document this in `IRSTContact` docstring and add a `range_resolved: bool` field to
`FusedTrack`.*

**Gap 4 — Engine Health Data in Display:**
`OwnshipSymbol` does not include N1 compressor speed or TIT — useful cockpit information from
`PropulsionState`. *Suggestion: add `engine_n1: float` and `engine_tit_k: float` optional
fields to `OwnshipSymbol`, populated from `PropulsionState` when available, defaulting to
`None` when FR-3 is not yet integrated.*

**Gap 5 — IFF Not Modelled:**
`FusedTrack.threat_level` defaults to 0 (unknown) because there is no IFF system. In combat
scenarios, all contacts are unknown. *Suggestion: accept an optional IFF response field in
`DataLinkTrackMessage` that can be used to set `threat_level` to 1 (friendly) for datalink
contacts from own-force participants.*

**Gap 6 — `radar_ew_simulation.py` Deprecation:**
Once FR-5 and FR-6 plans are both implemented, `radar_ew_simulation.py` becomes a superseded
reference. *Suggestion: add a deprecation header to `radar_ew_simulation.py` immediately after
FR-5 implementation, pointing to `sensors.py` and the forthcoming `electronic_warfare.py`.*

**Gap 7 — `RWRContact.bearing` Defect is FR-6 Scope:**
Section 2.3 of this plan notes the world-azimuth bearing defect in `RWRContact`. For
clarity: `RWRContact` is defined in `radar_ew_simulation.py` and is owned by FR-6. The
bearing fix (converting to nose-relative) must be applied in the FR-6 plan when
`electronic_warfare.py` is written. FR-5's `DisplayOutput.tracks[].bearing_deg` implements
the correct nose-relative computation independently, using `TrackSymbol` not `RWRContact`.

---

## 13. Approval

| Role | Name | Date | Decision |
|------|------|------|----------|
| Technical Lead | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |
| Project Manager | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |

---

*End of FR-5-PLAN.md*
