# FR-9: Weapon Systems — Implementation Plan

**Document:** FR-9-PLAN.md
**Requirement Reference:** PRD_Gripen_Flight_Simulator.md §2.1 FR-9
**Date:** 2026-02-17
**Verified Against:** All source documents read
**Status:** Draft — Awaiting Approval
**Classification:** Unclassified
**Language:** Python 3.8+
**Primary Target File:** `weapons.py` (new file)
**Dependencies:** FR-1 (physics), FR-4 (aero), FR-5 (sensors)

---

## 1. Requirement Summary

FR-9 requires simulation of air-to-air and air-to-ground weapon employment including missile guidance, launch zones, stores management, and performance impact.

| Sub-Req | Description | Priority |
|---------|-------------|----------|
| FR-9.1 | Simulate Meteor and IRIS-T missile guidance | Medium |
| FR-9.2 | Calculate launch success zones | Medium |
| FR-9.3 | Model weapon pylons and drag effects | Medium |
| FR-9.4 | Implement stores management system | Medium |
| FR-9.5 | Calculate aircraft performance with various loadouts | Medium |

---

## 2. Current State Assessment

**No weapon system code exists.** Config has `weapons` block listing hardpoints and supported ordnance but no implementation.

### Gap Analysis

| Sub-Req | Gap |
|---------|-----|
| FR-9.1 | No missile model, no guidance law, no kinematic simulation |
| FR-9.2 | No launch envelope calculator, no NEZ/MAR computation |
| FR-9.3 | Pylon drag not modeled in aero; hardpoints exist in config but not in physics |
| FR-9.4 | No `StoresManagementSystem`, no weight/CG tracking for loaded weapons |
| FR-9.5 | Performance metrics ($P_s$, turn rate) not recalculated with loadout changes |

---

## 3. Implementation Plan

### Task 1 — FR-9.1 and FR-9.2: Missile Guidance and Launch Zones

**Objective:** Model Meteor BVRAAM and IRIS-T SRAAM with simplified proportional navigation guidance and compute No-Escape Zone (NEZ) / Maximum Aerodynamic Range (MAR).

#### Meteor Missile Model

Specifications (public sources):
- Length: 3.65 m, Diameter: 0.178 m
- Mass: 185 kg, Warhead: 15 kg
- Motor: Throttleable ramjet (NEZ advantage)
- Max range: ~100 km (manufacturer claim)
- Max speed: Mach 4+

Guidance: Proportional navigation (PN):

$$\vec{a}_m = N \cdot V_m \cdot \dot{\lambda}$$

Where $N$ is the navigation constant (typically 3-5), $V_m$ is missile speed, $\dot{\lambda}$ is line-of-sight rate.

Launch Envelope:
- **NEZ (No-Escape Zone):** Range inside which target cannot escape kinematically
- **MAR (Maximum Aerodynamic Range):** Absolute max range at optimal trajectory

NEZ calculation (simplified):

$$R_{NEZ} = \frac{V_m - V_t}{a_{t,max} / V_t} \cdot t_{motor}$$

Where $V_t$ is target speed, $a_{t,max}$ is target max acceleration, $t_{motor}$ is motor burn time.

#### IRIS-T Missile Model

Specifications:
- Length: 2.94 m, Diameter: 0.127 m
- Mass: 87.4 kg
- Max range: ~25 km
- Thrust vectoring — very high off-boresight capability

Guidance: PN with thrust vectoring for terminal phase.

#### Changes to `weapons.py`

- `MissileModel` dataclass (specs)
- `MissileState` dataclass (position, velocity, guidance commands)
- `ProportionalNavigationGuidance` class
- `LaunchEnvelopeCalculator` class
  - `compute_nez(missile, own_state, target_state) -> float`
  - `compute_mar(missile, own_state, target_state) -> float`
  - `is_in_launch_zone(missile, own_state, target_state) -> bool`

---

### Task 2 — FR-9.3: Pylon Drag and External Stores

**Objective:** Model the aerodynamic drag penalty from external stores (missiles, fuel tanks) and update aircraft drag polar accordingly.

#### Drag Increment Model

Each loaded station adds drag:

$$C_{D,stores} = \sum_{i=1}^{n} C_{D,pylon,i} + C_{D,store,i} + C_{D,interference,i}$$

Where:
- $C_{D,pylon}$: Pylon itself (~0.002 per station)
- $C_{D,store}$: Weapon/tank drag (~0.005 for missile, ~0.015 for fuel tank)
- $C_{D,interference}$: Flow interaction (~0.001 per adjacent store)

#### Changes to `weapons.py`

- `ExternalStore` dataclass (type, drag_coefficient, mass_kg)
- `PylonDragModel` class
  - `compute_total_drag_increment(loaded_stores) -> float`
  - `compute_cg_shift(loaded_stores) -> np.ndarray`

#### Integration with FR-4

`AerodynamicsModel` (FR-4) must accept `external_stores_drag` input:

$$C_D = C_{D,clean} + K \cdot C_L^2 + C_{D,wave} + C_{D,stores}$$

---

### Task 3 — FR-9.4: Stores Management System

**Objective:** Track loaded weapons, manage release sequencing, update mass and CG after each release.

#### StoresManagementSystem

```python
@dataclass
class HardpointConfig:
    station_id: int
    max_load_kg: float
    compatible_types: List[str]  # ["AAM", "AGM", "TANK", "BOMB"]
    loaded_store: Optional[ExternalStore] = None

class StoresManagementSystem:
    def __init__(self, config: WeaponsConfig):
        self.hardpoints = self._initialize_hardpoints(config)
        self.total_mass_kg = 0.0
        self.cg_shift_m = np.zeros(3)
    
    def load_weapon(self, station_id: int, weapon: ExternalStore) -> bool:
        """Load weapon on specified hardpoint. Returns True if successful."""
        # Check compatibility, weight limits
        # Update mass and CG
    
    def release_weapon(self, station_id: int) -> Optional[ExternalStore]:
        """Release weapon from hardpoint. Returns released store or None."""
        # Update mass and CG
    
    def get_current_loadout(self) -> Dict[int, ExternalStore]:
        """Return dict of station_id -> loaded store."""
    
    def compute_total_drag_increment(self) -> float:
        """Compute CD increment from all loaded stores."""
```

---

### Task 4 — FR-9.5: Performance Impact Calculation

**Objective:** Recalculate $P_s$, turn rate, and range with weapons loaded vs clean configuration.

#### Performance Metrics

With stores loaded:
- Mass increases → lower T/W, lower sustained turn rate
- Drag increases → lower $P_s$, lower max speed
- CG shifts → handling characteristics change (modeled in FR-2 FCS gains adjustment)

Performance degradation:

$$P_{s,loaded} = \frac{(T - D_{clean} - D_{stores}) \cdot V}{W + W_{stores}}$$

Turn rate:

$$\dot{\psi}_{sustained} = \frac{g \sqrt{n^2 - 1}}{V}$$

Where $n$ is load factor limited by $(T - D) / W$.

#### Changes to `weapons.py`

- `PerformanceImpactCalculator` class
  - `compute_ps_degradation(clean_ps, loadout) -> float`
  - `compute_turn_rate_degradation(clean_rate, loadout) -> float`
  - `compute_range_impact(clean_range, loadout) -> float`

---

### Task 5 — FR-9 Integration

Top-level `WeaponSystem` class:

```python
class WeaponSystem:
    def __init__(self, config_file: str, variant_index: int):
        self.stores = StoresManagementSystem(config)
        self.missiles = {
            "Meteor": MissileModel(...),
            "IRIS-T": MissileModel(...),
        }
        self.launch_calc = LaunchEnvelopeCalculator()
    
    def update(self, dt: float, own_state, targets) -> WeaponSystemState:
        """Update weapon system."""
        # Track missiles in flight
        # Update launch zones for each target
        # Return weapon system state
    
    def launch_missile(self, missile_type: str, target_id: int) -> bool:
        """Attempt to launch missile at target."""
        # Check launch zone
        # Release from hardpoint
        # Instantiate MissileState
```

---

## 4. File Change Summary

| File | Change Type | Scope |
|------|-------------|-------|
| `weapons.py` | **Create (new)** | Complete FR-9 — all 5 sub-requirements |
| `gripen_config.json` | Extend | Add missile specs to `weapons` block |

---

## 5. Test Cases

| Test ID | FR Sub-Req | Description | Pass Criterion |
|---------|------------|-------------|----------------|
| T9-1a | FR-9.1 | Meteor guidance law | PN produces lateral acceleration toward target |
| T9-1b | FR-9.2 | NEZ calculation | NEZ < MAR for all conditions |
| T9-1c | FR-9.2 | Launch zone check | `is_in_launch_zone()` true when range < MAR |
| T9-3a | FR-9.3 | Pylon drag increment | 4 missiles → $C_D$ increases by ~0.02 |
| T9-4a | FR-9.4 | Load weapon | `load_weapon()` updates mass and CG |
| T9-4b | FR-9.4 | Release weapon | Mass decreases after `release_weapon()` |
| T9-5a | FR-9.5 | Ps degradation | Loaded $P_s$ < clean $P_s$ |

---

## 6. New Config Keys

```json
"weapons": {
    "missiles": {
        "Meteor": {
            "mass_kg": 185,
            "length_m": 3.65,
            "diameter_m": 0.178,
            "max_range_km": 100,
            "max_speed_mach": 4.0,
            "guidance_constant_n": 4.0,
            "drag_coefficient": 0.25
        },
        "IRIS-T": {
            "mass_kg": 87.4,
            "length_m": 2.94,
            "diameter_m": 0.127,
            "max_range_km": 25,
            "max_speed_mach": 3.0,
            "guidance_constant_n": 5.0,
            "drag_coefficient": 0.30
        }
    }
}
```

---

## 7. Definition of Done

- [ ] `weapons.py` created with all tasks
- [ ] Meteor and IRIS-T models implemented
- [ ] Launch zone calculator produces realistic NEZ/MAR
- [ ] Stores management tracks loadout and updates mass/CG
- [ ] Performance degradation calculated correctly
- [ ] All test cases pass
- [ ] Config contains missile specifications

---

## 8. Out of Scope

- Detailed missile aerodynamics (simplified point-mass model)
- Seeker gimbal limits and off-boresight tracking
- Multi-missile coordination (ripple fire)
- Air-to-ground weapons (bombs, AGMs) — AAMs only
- Countermeasure effectiveness against missiles (FR-6 flare seduction model)
- Weapon reliability / probability of kill

---

## 9. Approval

| Role | Name | Date | Decision |
|------|------|------|----------|
| Technical Lead | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |
| Project Manager | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |

---

*End of FR-9-PLAN.md*
