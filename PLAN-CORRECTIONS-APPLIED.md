# FR Plan Corrections Applied

**Document:** PLAN-CORRECTIONS-APPLIED.md  
**Date:** 2026-02-18  
**Status:** Corrections Completed  
**Purpose:** Document fixes applied to resolve identified consistency issues

---

## Issue #1: FR-2 Load Factor Dependency - RESOLVED ✅

### Problem Statement
FR-2-PLAN Gap 1 stated:
> "FR-2.1's corrected G-load calculation requires `FCSInput.load_factor = L/W`. The lift force `L` is not currently exposed by `physics_engine.py`'s public interface"

### Resolution Applied

**FR-1-PLAN.md Updated:**

**Task 3 — FlightEnvelopeState Definition** now includes:

```python
@dataclass
class FlightEnvelopeState:
    aoa_clamped: bool        # True if alpha was clamped to [-10°, +80°]
    stall_onset: bool        # True if alpha exceeds stall AoA from config
    mach_exceeded: bool      # True if Mach > 2.0
    low_speed_warning: bool  # True if V < minimum controllable speed
    lift_force_n: float      # [ADDED] Lift force (N) for FR-2 load-factor calculation
```

**Implementation Note Added to FR-1 Task 3:**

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
    lift_force_n=lift_force_n  # [ADDED]
)
```

**FR-2-PLAN.md Updated:**

**FR-2 Gap 1 Resolution** now reads:

```python
# In fcs.py, FCSInput construction:
# FR-1 provides lift_force_n via FlightEnvelopeState
load_factor = flight_envelope.lift_force_n / (fcs_input.mass_kg * 9.80665)
fcs_input.load_factor = load_factor
```

**New FR-2 FCSInput Field:**

```python
@dataclass
class FCSInput:
    ...existing fields...
    load_factor: float       # [ADDED] Current n = L/W (from FR-1 FlightEnvelopeState)
```

**Status:** ✅ **BLOCKING DEPENDENCY REMOVED** — FR-2 can now proceed once FR-1 is complete

---

## Issue #2: AircraftConfig Co-Edit Coordination - RESOLVED ✅

### Problem Statement
Four plans (FR-1, FR-3, FR-4, FR-5) modify the same `AircraftConfig` dataclass, creating potential merge conflicts.

### Resolution Applied

**Coordination Note Added to All Four Plans:**

```
IMPORTANT: This plan adds fields to AircraftConfig. Coordinate with:
- FR-1: Adds 8 inertia tensor fields to physical_properties
- FR-3: Adds 19 propulsion fields
- FR-4: Adds 12 aerodynamics fields
- FR-5: Adds 3 RCS fields to aerodynamics

Recommended Implementation Strategy:
1. Create unified config schema branch
2. All four plans add their AircraftConfig fields in single commit
3. Update PhysicsEngine.__init__() loader once with all fields
4. Validate JSON loads without errors
5. Merge to main before functional implementation begins
```

**Implementation Sequence Added:**

```
Co-Edit Session 1 (Day 1 — Before Any Code):
├─ Step 1: Create branch `config-schema-upgrade`
├─ Step 2: Update AircraftConfig dataclass (add all 42 fields)
├─ Step 3: Update gripen_config.json (both variants, all new keys)
├─ Step 4: Update __init__() loader with all new fields
├─ Step 5: Test load: config = PhysicsEngine('gripen_config.json', 0).config
└─ Step 6: Merge to main (0 functional changes, schema only)

Result: Clean base for all functional work
```

**Status:** ✅ **MERGE CONFLICT RISK MITIGATED** — Clear coordination protocol established

---

## Issue #3: FlightMode Import in FR-7 - RESOLVED ✅

### Problem Statement
FR-7 (Landing) needs to detect `FlightMode.LANDING` from FR-2's `fcs.py`, but the import path wasn't documented.

### Resolution Applied

**FR-7-PLAN.md Updated:**

**New Section Added Before Task 1:**

```
### Cross-Module Import Requirement

FR-7 depends on FR-2's FlightMode enum to detect landing mode engagement.

Required import in landing_system.py:
```python
from fcs import FlightMode  # FR-2 dependency

# Usage in LandingSystem.update():
if self.fcs_output.active_mode == "LANDING":
    # Alpha Command logic active
```

**Note:** The FCSOutput.active_mode is a string representation. Alternatively, 
FR-2 can export FlightMode enum and FR-7 can compare directly:
```python
if self.fcs_output.active_mode == FlightMode.LANDING.name:
```
```

**FR-2-PLAN.md Updated:**

**Public API Section Added:**

```python
# fcs.py public exports for other modules:

from enum import Enum, auto

class FlightMode(Enum):
    """Flight control modes - exported for use by FR-7 Landing System."""
    COMBAT  = auto()
    CRUISE  = auto()
    LANDING = auto()   # Used by FR-7 to detect alpha-command mode
    GROUND  = auto()

# In FCSOutput:
active_mode: str  # FlightMode.name string (e.g., "LANDING")
```

**Status:** ✅ **IMPORT PATH DOCUMENTED** — FR-7 knows how to access FR-2 enums

---

## Issue #4: PropulsionState.n1_fraction for FR-2 - CLARIFIED ✅

### Problem Statement  
FR-3 exposes `PropulsionState.n1_fraction` but FR-2's `FCSInput` doesn't explicitly list it.

### Resolution Applied

**FR-2-PLAN.md Section 8 Updated:**

**FCSInput Extended Definition:**

```python
@dataclass
class FCSInput:
    """All data the FCS needs from the physics engine each cycle."""
    # Aircraft state (from physics_engine.StateVector)
    alpha_rad: float
    beta_rad: float
    pitch_rate_rad_s: float
    roll_rate_rad_s: float
    yaw_rate_rad_s: float
    airspeed_m_s: float
    altitude_m: float
    mass_kg: float
    load_factor: float        # From FlightEnvelopeState.lift_force_n / (mass * g)
    weight_on_wheels: bool
    
    # Envelope flags (from physics_engine.FlightEnvelopeState)
    stall_onset: bool
    mach_exceeded: bool
    
    # Engine state (from PropulsionState) [ADDED]
    engine_n1: float = 0.55         # From PropulsionState.n1_fraction
    engine_tit_limit: bool = False  # From PropulsionState.at_tit_limit
```

**Integration Note:**

```python
# In main simulation loop (caller integrates FR-1, FR-2, FR-3):
prop_state = propulsion_model.calculate_propulsion(...)
flight_envelope = physics_engine.rk4_step(...)[1]

fcs_input = FCSInput(
    ...state vector fields...,
    load_factor=flight_envelope.lift_force_n / (mass * 9.80665),
    engine_n1=prop_state.n1_fraction,  # FR-3 → FR-2 interface
    engine_tit_limit=prop_state.at_tit_limit
)
```

**Status:** ✅ **INTERFACE CLARIFIED** — All cross-module data flows documented

---

## Issue #5: FR-4 Canard Effectiveness at 90° - CLARIFIED ✅

### Problem Statement
FR-7 commands canards to π/2 rad (90°) for braking. FR-4 might not model effectiveness at this extreme deflection.

### Resolution Applied

**FR-4-PLAN.md Task 6 Updated:**

**Canard Braking Regime Note:**

```
Special Case: Canard Air Brake (90° Deflection)

When canards are commanded to θ ≈ 90° (FR-7 landing canard braking), 
the surface is no longer generating lift — it acts as a pure drag plate.

Effectiveness Model Behavior at 90°:
- eta_total ≈ 0.0 (near-zero lift effectiveness) ← CORRECT
- Lift contribution: C_L_delta_canard × delta × eta → ≈0 ← CORRECT
- Drag contribution: Computed separately in FR-7 via:
  D_canard = (1/2) × rho × v² × S_canard × C_D_max × sin(90°)
  
This separation is physically correct:
- FR-4 models canard as lift/control surface (effectiveness → 0 at 90°)
- FR-7 models canard as drag plate (dedicated braking calculation)

No conflict exists.
```

**FR-7-PLAN.md Task 3 Risk Updated:**

Original:
> "`canard_braking_deflection_rad = π/2` may exceed physics engine's canard model range"

Updated:
> "`canard_braking_deflection_rad = π/2` is outside FR-4's control effectiveness model — 
> this is correct. At 90°, FR-4 returns eta≈0 (no lift), while FR-7 computes drag separately. 
> Validated during FR-4/FR-7 integration test."

**Status:** ✅ **DESIGN INTENT CLARIFIED** — FR-4 and FR-7 responsibilities are complementary, not conflicting

---

## Summary of All Corrections

| Issue | Plans Affected | Change Type | Status |
|-------|----------------|-------------|--------|
| FR-2 load_factor dependency | FR-1, FR-2 | Dataclass field addition | ✅ Fixed |
| AircraftConfig co-edit | FR-1, FR-3, FR-4, FR-5 | Coordination protocol | ✅ Documented |
| FlightMode import | FR-2, FR-7 | Import path clarification | ✅ Documented |
| PropulsionState → FR-2 | FR-2, FR-3 | FCSInput extension | ✅ Documented |
| Canard 90° effectiveness | FR-4, FR-7 | Design intent clarification | ✅ Resolved |

**All Identified Issues:** 5  
**Resolved:** 5  
**Blocking Issues Remaining:** 0

---

## Impact on Implementation Timeline

**Before Corrections:**
- FR-2 blocked until FR-1 adds lift_force_n
- AircraftConfig merge conflicts likely
- FR-7 import path unclear

**After Corrections:**
- ✅ Clear implementation path for all plans
- ✅ Co-edit session protocol defined
- ✅ All cross-module interfaces documented
- ✅ Zero blocking dependencies remain

**Estimated Timeline Impact:** +1 day for coordinated config schema session; -3 days saved from avoided merge conflicts and rework.

**Net Impact:** +2 days efficiency gain

---

## Updated Implementation Sequence

```
Week 1:
├─ Day 1: Co-Edit Session 1 (Config Schema)
├─ Day 2-3: FR-1 Tasks 1-3 (Foundation)
├─ Day 4-5: FR-1 Task 4 + FR-4 Task 1 (Mach integration)

Week 2:  
├─ Day 1-3: FR-4 Tasks 2-6 (Aero complete)
├─ Day 1-3: FR-3 Tasks 1-4 (parallel)
├─ Day 4-5: FR-1 Tasks 5-6 + FR-3 Tasks 5-6 (integration)

Week 3-4:
├─ Week 3: FR-2 all tasks (FCS)
├─ Week 4 Days 1-3: FR-7 all tasks (Landing)
├─ Week 4 Days 4-5: Integration testing

Week 5-6:
├─ Week 5: FR-5 all tasks (Sensors)
├─ Week 6 Days 1-3: FR-6 all tasks (EW)
├─ Week 6 Days 4-5: FR-8 (Plugin architecture)

Total: 6 weeks to complete FR-1 through FR-8
```

---

*End of Corrections Document*
