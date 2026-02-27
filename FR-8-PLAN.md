# FR-8: Modular Subsystem Architecture — Implementation Plan

**Document:** FR-8-PLAN.md
**Requirement Reference:** PRD_Gripen_Flight_Simulator.md §2.1 FR-8
**Date:** 2026-02-17
**Verified Against:**
- `gripen_config.json` (2026-02-17) — read in full; variant structure analyzed
- `PRD_Gripen_Flight_Simulator.md` (2026-02-17) — read §2.1 FR-8, §3.3, §5.1 in full
- `Gripen_Simulator_Master_Spec.md` (2026-02-17) — read §7, §8, §9 in full; modularity and validation requirements
- All existing `FR-*-PLAN.md` files — read to understand module interfaces
**Verification Status:** All requirements confirmed. No existing modular architecture found beyond JSON-based config.
**Status:** Draft — Awaiting Approval
**Classification:** Unclassified
**Language:** Python 3.8+
**Primary Target File:** `subsystem_manager.py` (new file)
**Secondary Target:** All existing modules gain standardized interfaces
**Dependencies:** Cross-cutting — must integrate with FR-1 through FR-7, FR-9, FR-10

---

## 1. Requirement Summary

FR-8 requires a modular, component-based architecture that allows runtime subsystem swapping
to support aircraft variants (JAS 39A/B/C/D/E/F) and Mid-Life Upgrade (MLU) configurations
without code recompilation, while enforcing physical validation constraints.

| Sub-Req | Description | Priority |
|---------|-------------|----------|
| FR-8.1 | Implement component-based architecture with standardized interfaces | High |
| FR-8.2 | Support JSON/XML configuration files for variant definitions | High |
| FR-8.3 | Enable runtime subsystem swapping without code recompilation | High |
| FR-8.4 | Validate upgrades against physical constraints | High |
| FR-8.5 | Calculate and verify Specific Excess Power ($P_s$) for any configuration | High |
| FR-8.6 | Support aircraft variants: JAS 39A/B/C/D/E/F | High |

**Architectural Philosophy:**

The Gripen simulator is not a monolithic program — it is an *architecture* that instantiates
interchangeable subsystem implementations based on a configuration manifest. Each subsystem
adheres to a standard interface contract, allowing:

1. **Variant selection** — JAS-39C uses `radar_type: "Pulse-Doppler"`; JAS-39E uses `"AESA"`
2. **MLU simulation** — upgrade `ew_jamming_power_w` from 1500 W to 5000 W at runtime
3. **Physical validation** — reject configurations that violate energy/momentum conservation
4. **Research flexibility** — academic users can test "what-if" scenarios (e.g., higher thrust
   engine) with automatic constraint checking

---

## 2. Current State Assessment

### 2.1 Existing Architecture

From reading all FR-*-PLAN.md files and examining `gripen_config.json`:

**What exists:**
- `gripen_config.json` defines two variants (`JAS-39C_Standard`, `JAS-39E_MLU`) with separate
  parameter blocks
- Each FR plan creates standalone modules (`physics_engine.py`, `landing_system.py`,
  `electronic_warfare.py`, etc.) that load config via `__init__(config_file, variant_index)`
- Config loading is duplicated in every module — each parses JSON independently
- No central subsystem registry or manager
- No validation layer between config and instantiation

**What is missing:**
- **Standardized interface** — no common base class or protocol that all subsystems implement
- **Subsystem registry** — no catalog of available subsystem types and their implementations
- **Runtime swapping** — config changes require restart (no hot-reload)
- **Physical validation** — config changes are not checked for feasibility (e.g., can the
  airframe handle increased thrust?)
- **Multi-variant support** — only two variants defined; A/B/D/F variants absent
- **Upgrade validation** — FR-8.5 requires $P_s$ calculation to prove an upgrade is physically
  possible; no such validator exists

### 2.2 Gap Analysis

| Sub-Req | Current State | Gap |
|---------|---------------|-----|
| **FR-8.1** Component architecture | Each module has `__init__(config_file, variant_index)` pattern but no enforced interface | **Three gaps:** (1) No `ISubsystem` protocol or ABC. (2) Modules have inconsistent APIs (some return dataclasses, some tuples, some None). (3) No subsystem lifecycle management (Initialize → Update → Shutdown). |
| **FR-8.2** JSON/XML config | JSON config exists with two variants | **Two gaps:** (1) Only JAS-39C and JAS-39E defined — A/B/D/F variants absent despite FR-8.6 requirement. (2) No schema validation — malformed JSON not caught until runtime KeyError. |
| **FR-8.3** Runtime swapping | Config is loaded once at startup | **Complete absence:** No hot-reload mechanism, no subsystem replacement API, no state migration on swap. All changes require process restart. |
| **FR-8.4** Physical validation | **Not implemented.** | No `ConfigValidator` class, no constraint checks, no energy/momentum conservation verification. Config can violate physics (e.g., thrust > structural limits). |
| **FR-8.5** $P_s$ calculation | Formula in Master Spec §7.2, but no code | **Not implemented:** `compute_specific_excess_power()` does not exist. Cannot prove upgrade improves performance. |
| **FR-8.6** Six variants | Two variants in JSON (C and E) | **Four variants missing:** JAS-39A, B, D, F not defined. PRD §5.1 lists all six as required. |

### 2.3 PRD Architectural Requirements

PRD §3.3 specifies:

```cpp
class ISubsystem {
public:
    virtual void Initialize(const Config& config) = 0;
    virtual void Update(double deltaTime) = 0;
    virtual StateVector GetState() const = 0;
    virtual bool Validate() const = 0;
    virtual ~ISubsystem() = default;
};
```

This is C++ — the Python equivalent is a Protocol:

```python
class ISubsystem(Protocol):
    def initialize(self, config: SubsystemConfig) -> None: ...
    def update(self, dt: float) -> SubsystemState: ...
    def get_state(self) -> SubsystemState: ...
    def validate(self) -> bool: ...
```

**Current modules do not conform to this interface.**

---

## 3. Implementation Plan

The plan defines **six focused implementation tasks**, one per FR-8 sub-requirement. Creates
`subsystem_manager.py` and adds standardized interfaces to all existing modules.

All code follows:
- PEP 8, type hints, Google-style docstrings
- ABC (Abstract Base Classes) for enforced interface compliance
- JSON schema validation via `jsonschema` library
- `logging` module — no `print()`
- Defensive validation with `ValueError` / `TypeError`

---

### Task 1 — FR-8.1: Standardized Subsystem Interface

**Objective:** Define the `ISubsystem` abstract base class that all simulator modules must
implement, enforcing lifecycle management and state query methods.

#### Interface Definition

```python
from abc import ABC, abstractmethod
from typing import Any, Dict
from dataclasses import dataclass

@dataclass
class SubsystemConfig:
    """Base class for all subsystem configuration dataclasses."""
    variant_id: str
    config_source: str  # File path or JSON string

class SubsystemState:
    """Base class for all subsystem state outputs."""
    pass

class ISubsystem(ABC):
    """Abstract base class for all simulator subsystems."""
    
    @abstractmethod
    def initialize(self, config: SubsystemConfig) -> None:
        """Initialize subsystem with configuration.
        
        Called once before first update. Must:
        - Load all parameters from config
        - Allocate internal state
        - Set up logging
        - Validate configuration (raise ValueError if invalid)
        """
        pass
    
    @abstractmethod
    def update(self, dt: float, **inputs) -> SubsystemState:
        """Update subsystem state.
        
        Called every simulation tick. Must:
        - Process inputs
        - Advance internal state by dt
        - Return output state dataclass
        - Never modify external state directly
        
        Args:
            dt: Time step in seconds
            **inputs: Named inputs from other subsystems
            
        Returns:
            SubsystemState: Output state for this tick
        """
        pass
    
    @abstractmethod
    def get_state(self) -> SubsystemState:
        """Query current subsystem state without updating.
        
        Returns:
            SubsystemState: Current internal state
        """
        pass
    
    @abstractmethod
    def validate(self) -> bool:
        """Validate subsystem configuration and state.
        
        Returns:
            bool: True if subsystem is in valid state
        """
        pass
    
    @abstractmethod
    def shutdown(self) -> None:
        """Clean shutdown of subsystem.
        
        Called on simulator exit. Must:
        - Release resources
        - Close file handles
        - Log final state if needed
        """
        pass
    
    @property
    @abstractmethod
    def subsystem_name(self) -> str:
        """Unique identifier for this subsystem type."""
        pass
```

#### Retrofitting Existing Modules

All existing modules gain `ISubsystem` compliance:

| Module | Current Signature | New Signature (ISubsystem) |
|--------|-------------------|----------------------------|
| `PhysicsEngine` (FR-1) | `__init__(config_file, variant_index)` | `initialize(config: PhysicsConfig)` |
| `LandingSystem` (FR-7) | `update(pilot_inputs, state_vector, propulsion_state, timestamp_s, dt)` | `update(dt, state_vector=..., propulsion=...)` |
| `EWSystem` (FR-6) | `update(own_state, threat_emitters, wind_vector_m_s, timestamp_s, dt)` | `update(dt, own_state=..., threats=...)` |
| `SensorSuite` (FR-5) | `update(own_state, targets, datalink_in, timestamp_s)` | `update(dt, own_state=..., targets=...)` |

**Migration strategy:** Add `ISubsystem` methods alongside existing APIs during a transition
period, deprecating old signatures in a follow-on PR.

#### Changes to `subsystem_manager.py`

- `ISubsystem` ABC at module level
- `SubsystemConfig`, `SubsystemState` base classes
- `StandardizedSubsystemWrapper` — adapter class that wraps legacy modules to provide
  `ISubsystem` interface without modifying their code

#### Validation Criterion

All modules must implement `ISubsystem` and pass `isinstance(module, ISubsystem)` check.
`initialize()` with invalid config must raise `ValueError`, not crash silently. `update()`
must return a `SubsystemState` subclass, not `None` or tuple.

---

### Task 2 — FR-8.2: Enhanced Configuration Management

**Objective:** Implement JSON schema validation, support for all six Gripen variants, and a
centralized config loader that prevents malformed configurations from reaching subsystems.

#### JSON Schema Validation

Define a JSONSchema for `gripen_config.json`:

```json
{
  "$schema": "http://json-schema.org/draft-07/schema#",
  "type": "object",
  "required": ["aircraft_metadata", "variants"],
  "properties": {
    "aircraft_metadata": {
      "type": "object",
      "required": ["manufacturer", "fcs_update_rate_hz"],
      "properties": {
        "manufacturer": {"type": "string"},
        "fcs_update_rate_hz": {"type": "number", "minimum": 100}
      }
    },
    "variants": {
      "type": "array",
      "minItems": 1,
      "items": {
        "type": "object",
        "required": ["variant_id", "designation", "physical_properties"],
        "properties": {
          "variant_id": {"type": "string"},
          "designation": {"type": "string"},
          "physical_properties": {
            "type": "object",
            "required": ["empty_weight_kg", "max_takeoff_weight_kg"],
            "properties": {
              "empty_weight_kg": {"type": "number", "minimum": 0},
              "max_takeoff_weight_kg": {"type": "number", "minimum": 0}
            }
          }
        }
      }
    }
  }
}
```

Validation occurs in `ConfigLoader.load()` using the `jsonschema` library. Malformed JSON
raises `ValidationError` before any subsystem sees it.

#### Six-Variant Configuration

Add JAS-39A, JAS-39B, JAS-39D, JAS-39F to `gripen_config.json`:

| Variant | Description | Key Differences from C/E |
|---------|-------------|--------------------------|
| JAS 39A | First-generation single-seat | Lower thrust (RM12 54kN dry), no IRST, pulse-Doppler radar |
| JAS 39B | First-generation two-seat trainer | Same as A but +300 kg empty weight, second seat |
| JAS 39C | NATO-compatible single-seat | Current baseline — already defined |
| JAS 39D | NATO-compatible two-seat trainer | Same as C but +300 kg, second seat |
| JAS 39E | Advanced single-seat (Gripen NG) | Current baseline — already defined |
| JAS 39F | Advanced two-seat (Gripen NG) | Same as E but +400 kg, second seat |

#### Centralized Config Loader

```python
class ConfigLoader:
    def __init__(self, schema_file: str):
        """Load JSON schema for validation."""
        self.schema = self._load_schema(schema_file)
    
    def load(self, config_file: str, variant_index: int) -> Dict[str, Any]:
        """Load and validate configuration for one variant."""
        with open(config_file) as f:
            full_config = json.load(f)
        
        # Validate against schema
        jsonschema.validate(full_config, self.schema)
        
        # Extract variant
        variant_config = full_config["variants"][variant_index]
        variant_config["metadata"] = full_config["aircraft_metadata"]
        
        return variant_config
    
    def list_variants(self, config_file: str) -> List[Dict[str, str]]:
        """List all available variants with basic info."""
        with open(config_file) as f:
            config = json.load(f)
        return [
            {"index": i, "id": v["variant_id"], "name": v["designation"]}
            for i, v in enumerate(config["variants"])
        ]
```

#### Changes to `subsystem_manager.py`

- `ConfigLoader` class with schema validation
- `VariantInfo` dataclass for variant metadata
- `ConfigLoader.load()`, `list_variants()`, `validate_config()`

#### New Files

- `gripen_schema.json` — JSONSchema definition for config validation

#### Validation Criterion

Loading a config with `"empty_weight_kg": -1000` must raise `ValidationError`. Loading with
`variant_index = 5` (JAS-39F) must return the F variant config dict. `list_variants()` must
return six entries.

---

### Task 3 — FR-8.3: Runtime Subsystem Swapping

**Objective:** Enable hot-swapping of subsystems at runtime without restarting the simulator,
preserving continuity of non-swapped subsystems and migrating state where possible.

#### Swap Mechanism

```python
class SubsystemManager:
    def swap_subsystem(
        self,
        subsystem_name: str,
        new_config: SubsystemConfig,
        preserve_state: bool = True
    ) -> None:
        """Hot-swap a subsystem with a new configuration.
        
        Args:
            subsystem_name: Name of subsystem to replace (e.g., "propulsion")
            new_config: New configuration for the subsystem
            preserve_state: If True, attempt to migrate old state to new instance
            
        Raises:
            ValueError: If subsystem_name not found or new config invalid
        """
        # Retrieve old subsystem
        old_subsystem = self._subsystems[subsystem_name]
        old_state = old_subsystem.get_state() if preserve_state else None
        
        # Instantiate new subsystem
        new_class = self._registry[subsystem_name]["class"]
        new_subsystem = new_class()
        new_subsystem.initialize(new_config)
        
        # Migrate state if requested
        if old_state and hasattr(new_subsystem, "migrate_state"):
            new_subsystem.migrate_state(old_state)
        
        # Validate new subsystem
        if not new_subsystem.validate():
            raise ValueError(f"New {subsystem_name} config failed validation")
        
        # Swap
        old_subsystem.shutdown()
        self._subsystems[subsystem_name] = new_subsystem
        
        self._logger.info(f"Swapped subsystem: {subsystem_name}")
```

#### State Migration

For subsystems where state can be meaningfully transferred (e.g., changing radar from
Pulse-Doppler to AESA while preserving tracked targets), an optional `migrate_state()` method
is defined:

```python
def migrate_state(self, old_state: SubsystemState) -> None:
    """Migrate state from a previous subsystem instance.
    
    Optional method. If not implemented, subsystem starts with clean state.
    
    Args:
        old_state: State from previous instance of this subsystem
    """
    # Example: preserve tracked targets when swapping radar
    if hasattr(old_state, "tracked_targets"):
        self._tracked_targets = old_state.tracked_targets[:self.tracking_capacity]
```

#### Use Case Example

Simulating a JAS-39C MLU upgrade to JAS-39E-level radar:

```python
# Runtime upgrade: C → E radar
new_radar_config = PhysicsConfig(
    variant_id="JAS-39C_with_E_Radar",
    radar_type="AESA",
    radar_peak_power_kw=15.0,
    radar_gain_db=42.0
)

manager.swap_subsystem("sensors", new_radar_config, preserve_state=True)
```

The tracked targets are preserved, but now the radar can track 20 instead of 10 (AESA
capacity).

#### Changes to `subsystem_manager.py`

- `SubsystemManager.swap_subsystem()` method
- `_migrate_state_if_possible()` helper
- `SubsystemRegistry` — catalog of subsystem names → classes

#### Validation Criterion

Swapping `"propulsion"` from RM12 to F414 configuration must result in higher thrust output
at the same throttle setting. Calling `swap_subsystem()` with an invalid subsystem name must
raise `ValueError` with clear message. Swapped subsystem must pass `validate()` check before
old subsystem is shut down (rollback if validation fails).

---

### Task 4 — FR-8.4: Physical Constraint Validation

**Objective:** Implement a `ConfigValidator` that checks proposed configurations against
physical laws (energy, momentum, structural limits) and rejects infeasible upgrades.

#### Validation Rules

| Constraint | Formula | Violation Example |
|------------|---------|-------------------|
| Mass conservation | $m_{new} = m_{empty} + m_{fuel} + m_{stores}$ | Empty weight > max takeoff weight |
| Thrust-to-weight | $\frac{T_{max}}{W} < T/W_{structural}$ | Thrust > 15.0 (airframe limit) |
| Wing loading | $\frac{W}{S} < WL_{max}$ | Weight > 600 kg/m² |
| G-load limit | $n_{max} = 9.0$ | Control gains allow > 9G pull |
| Speed limit | $V_{max} = M_{max} \times a_{sound}$ | Config allows > Mach 2.0 |
| Energy conservation | $E_{total} = mgh + \frac{1}{2}mv^2 + Q_{fuel}$ | Fuel energy < required for mission |

#### ConfigValidator Class

```python
class ConfigValidator:
    def __init__(self, reference_config: Dict):
        """Initialize with reference (known-good) configuration."""
        self.reference = reference_config
    
    def validate(self, proposed_config: Dict) -> Tuple[bool, List[str]]:
        """Validate proposed configuration against physical constraints.
        
        Returns:
            Tuple of (is_valid, list_of_violations)
        """
        violations = []
        
        # Mass conservation
        if proposed_config["empty_weight_kg"] > proposed_config["max_takeoff_weight_kg"]:
            violations.append("Empty weight exceeds max takeoff weight")
        
        # Thrust-to-weight
        tw_ratio = (proposed_config["max_thrust_afterburner_kn"] * 1000) / \
                   (proposed_config["max_takeoff_weight_kg"] * 9.80665)
        if tw_ratio > 1.5:  # Gripen structural limit
            violations.append(f"T/W ratio {tw_ratio:.2f} exceeds structural limit 1.5")
        
        # Wing loading
        wing_loading = proposed_config["max_takeoff_weight_kg"] / \
                      proposed_config["wing_area_m2"]
        if wing_loading > 600:  # kg/m²
            violations.append(f"Wing loading {wing_loading:.0f} kg/m² exceeds 600 kg/m²")
        
        # Additional checks...
        
        return (len(violations) == 0, violations)
```

#### Integration with Swap

`SubsystemManager.swap_subsystem()` calls `ConfigValidator.validate()` before instantiating
the new subsystem. If validation fails, the swap is aborted and the old subsystem remains
active.

#### Changes to `subsystem_manager.py`

- `ConfigValidator` class
- `PhysicalConstraints` dataclass defining all limits
- `SubsystemManager._validate_before_swap()` — called by `swap_subsystem()`

#### Validation Criterion

Config with `empty_weight_kg = 15000`, `max_takeoff_weight_kg = 14000` must fail validation
with "Empty weight exceeds max takeoff weight". Config with `max_thrust_afterburner_kn = 150`
(unrealistic) must fail with T/W violation. Valid config must return `(True, [])`.

---

### Task 5 — FR-8.5: Specific Excess Power Calculation

**Objective:** Implement the $P_s$ calculation function to quantify performance improvements
from configuration changes, validating that upgrades are physically beneficial.

#### Mathematical Basis

Specific Excess Power (Master Spec §7.2):

$$P_s = \frac{(T - D) \cdot V}{W}$$

Where:
- $T$: Thrust (N)
- $D$: Drag (N)
- $V$: True airspeed (m/s)
- $W$: Weight (N)

$P_s$ has units of m/s — it represents the rate of change of energy height:

$$\frac{dh_E}{dt} = P_s \quad \text{where} \quad h_E = h + \frac{V^2}{2g}$$

A positive $P_s$ means the aircraft can climb or accelerate. A higher $P_s$ is better.

#### Comparative Validation

To validate an MLU upgrade:

```python
ps_baseline = compute_ps(config_baseline, flight_condition)
ps_upgraded = compute_ps(config_upgraded, flight_condition)

if ps_upgraded <= ps_baseline:
    raise ValueError("Upgrade does not improve Ps — configuration rejected")
```

#### Standard Flight Conditions

$P_s$ is evaluated at several standard points to ensure the upgrade is beneficial across the
flight envelope:

| Condition | Altitude | Mach | Weight | Thrust Setting |
|-----------|----------|------|--------|----------------|
| Sea level max | 0 m | 0.9 | Combat | Military |
| Corner speed | 3000 m | 0.8 | Combat | Military |
| Cruise | 10000 m | 0.85 | 50% fuel | Cruise |
| High altitude | 15000 m | 1.5 | Combat | Max AB |

The upgrade must improve $P_s$ at **all four conditions** to pass validation.

#### Changes to `subsystem_manager.py`

- `compute_specific_excess_power(config, flight_condition) -> float`
- `FlightCondition` dataclass (altitude, mach, weight, thrust_setting)
- `validate_performance_improvement(baseline_config, upgraded_config) -> Tuple[bool, Dict]`
  — returns (is_better, dict_of_ps_values)

#### Validation Criterion

At sea level, Mach 0.9, combat weight, JAS-39C baseline: $P_s \approx 150$ m/s (hand-calculated
from public performance data). JAS-39E at same condition: $P_s \approx 180$ m/s (higher thrust).
`validate_performance_improvement(config_c, config_e)` must return `(True, {...})`.
A fictional downgrade (lower thrust, higher weight) must return `(False, {...})`.

---

### Task 6 — FR-8.6: Six-Variant Support Implementation

**Objective:** Populate `gripen_config.json` with complete parameter sets for all six Gripen
variants (A, B, C, D, E, F), enabling variant selection and comparison studies.

#### Variant Definitions

| Variant | Key Parameters |
|---------|----------------|
| **JAS 39A** | `empty_weight_kg: 6500`, `engine: "RM12"`, `max_thrust_ab_kn: 80.5`, `radar: "PS-05/A"`, `irst: false`, `datalink: "Link-11"` |
| **JAS 39B** | Same as A + `empty_weight_kg: 6800`, `crew: 2` |
| **JAS 39C** | Already defined — baseline |
| **JAS 39D** | Same as C + `empty_weight_kg: 7100`, `crew: 2` |
| **JAS 39E** | Already defined — baseline |
| **JAS 39F** | Same as E + `empty_weight_kg: 8400`, `crew: 2` |

#### Parameter Sourcing

All parameters from publicly available sources:
- Jane's All the World's Aircraft 2020-2021
- Saab public specifications (www.saab.com)
- Aviation Week published articles
- Swedish FMV (Försvarets materielverk) public reports

No classified data. Where exact values unavailable, conservative engineering estimates based
on similar aircraft.

#### Changes to `gripen_config.json`

- Add four new entries to `variants` array:
  - `JAS-39A_FirstGen`
  - `JAS-39B_Trainer`
  - `JAS-39D_TrainerNATO`
  - `JAS-39F_AdvancedTrainer`

#### Validation Criterion

`ConfigLoader.list_variants()` must return six entries. Loading `variant_index=0` (JAS-39A)
must return config with `empty_weight_kg: 6500`. Loading `variant_index=3` (JAS-39D) must
return config with `crew: 2` and `datalink: "Link-16"`.

---

## 4. File Change Summary

| File | Change Type | Scope |
|------|-------------|-------|
| `subsystem_manager.py` | **Create (new)** | Complete FR-8 implementation — all 6 tasks |
| `gripen_config.json` | Add | Four new variants (A, B, D, F) |
| `gripen_schema.json` | **Create (new)** | JSON schema for validation |
| All FR-1 through FR-7, FR-9, FR-10 modules | Modify | Add `ISubsystem` compliance (transition period) |

### 4.1 New File Structure: `subsystem_manager.py`

```
subsystem_manager.py
├── Module-level imports and constants
├── Abstract Base Classes
│   ├── ISubsystem              (Task 1 — enforced interface)
│   ├── SubsystemConfig         (base class)
│   └── SubsystemState          (base class)
├── Configuration Management
│   ├── ConfigLoader            (Task 2 — JSON + schema validation)
│   ├── VariantInfo             (dataclass)
│   └── ConfigValidator         (Task 4 — physical constraints)
├── Performance Validation
│   ├── FlightCondition         (dataclass — Task 5)
│   ├── compute_specific_excess_power(...) -> float
│   └── validate_performance_improvement(...) -> Tuple[bool, Dict]
├── Subsystem Registry
│   ├── SubsystemRegistry       (Task 3 — catalog of types)
│   └── StandardizedSubsystemWrapper  (adapter for legacy modules)
├── SubsystemManager            (Task 3 — top-level orchestration)
│   ├── __init__(config_file, variant_index, schema_file)
│   ├── initialize_all_subsystems()
│   ├── update_all(dt, **inputs) -> Dict[str, SubsystemState]
│   ├── swap_subsystem(name, new_config, preserve_state)
│   ├── validate_configuration(config) -> Tuple[bool, List[str]]
│   ├── list_available_subsystems() -> List[str]
│   ├── get_subsystem(name) -> ISubsystem
│   └── shutdown_all()
└── example_usage()
```

---

## 5. Task Dependency and Implementation Order

```mermaid
flowchart TD
    T1["Task 1\nISubsystem\nInterface\nFR-8.1"]
    T2["Task 2\nConfig Schema\n& Loader\nFR-8.2"]
    T6["Task 6\nSix Variants\nFR-8.6"]
    T4["Task 4\nPhysical\nValidation\nFR-8.4"]
    T5["Task 5\nPs Calculation\nFR-8.5"]
    T3["Task 3\nRuntime\nSwapping\nFR-8.3"]

    T1 --> T3
    T2 --> T3
    T2 --> T4
    T2 --> T6
    T4 --> T3
    T5 --> T3

    style T1 fill:#2563eb,color:#fff
    style T2 fill:#16a34a,color:#fff
    style T6 fill:#9333ea,color:#fff
    style T4 fill:#d97706,color:#fff
    style T5 fill:#16a34a,color:#fff
    style T3 fill:#dc2626,color:#fff
```

**Recommended implementation sequence:**

1. **Task 1** — Define `ISubsystem` interface; foundational
2. **Task 2** — Config loader with schema validation; required by all other tasks
3. **Task 6** — Add four missing variants to config; extends Task 2
4. **Task 4** — Physical validation; independent of swapping
5. **Task 5** — $P_s$ calculation; independent of swapping
6. **Task 3** — Runtime swapping; requires all previous tasks

---

## 6. Test Cases

| Test ID | FR Sub-Req | Description | Pass Criterion |
|---------|------------|-------------|----------------|
| T8-1a | FR-8.1 | ISubsystem interface enforcement | All modules pass `isinstance(module, ISubsystem)` |
| T8-1b | FR-8.1 | Invalid config raises in initialize() | `ValueError` raised, not silent failure |
| T8-1c | FR-8.1 | update() returns SubsystemState | Type check passes |
| T8-2a | FR-8.2 | Schema validation catches malformed JSON | `ValidationError` raised |
| T8-2b | FR-8.2 | Six variants loadable | `list_variants()` returns 6 entries |
| T8-2c | FR-8.2 | Variant-specific config loaded | JAS-39A has `empty_weight_kg: 6500` |
| T8-3a | FR-8.3 | Subsystem swap without restart | `swap_subsystem()` completes without exception |
| T8-3b | FR-8.3 | Invalid swap rejected | `ValueError` raised before old subsystem shut down |
| T8-3c | FR-8.3 | State migration | Tracked targets preserved after radar swap |
| T8-4a | FR-8.4 | Mass violation detected | Empty > MTOW fails validation |
| T8-4b | FR-8.4 | T/W violation detected | T/W > 1.5 fails validation |
| T8-4c | FR-8.4 | Wing loading violation | WL > 600 kg/m² fails validation |
| T8-4d | FR-8.4 | Valid config passes | `validate()` returns `(True, [])` |
| T8-5a | FR-8.5 | Ps calculation at sea level | JAS-39C: $P_s \approx 150$ m/s within 10% |
| T8-5b | FR-8.5 | Ps calculation at high altitude | JAS-39E at 15000m: $P_s > 0$ |
| T8-5c | FR-8.5 | Upgrade validation | JAS-39E $P_s$ > JAS-39C $P_s$ at all conditions |
| T8-5d | FR-8.5 | Downgrade rejected | Lower thrust config fails `validate_performance_improvement()` |
| T8-6a | FR-8.6 | JAS-39A loadable | `load(config, 0)` returns A variant |
| T8-6b | FR-8.6 | JAS-39F loadable | `load(config, 5)` returns F variant |
| T8-6c | FR-8.6 | Trainer variants have crew=2 | B, D, F variants have `crew: 2` |
| T8-INT-1 | All | Full swap cycle | Load C → swap to E → validate Ps improved |
| T8-INT-2 | All | Invalid MLU rejected | C + unrealistic thrust → validation fails |

---

## 7. Risks and Mitigations

| Risk | Likelihood | Impact | Mitigation |
|------|------------|--------|------------|
| Breaking existing modules with ISubsystem requirement | High | High | Use adapter pattern (`StandardizedSubsystemWrapper`) during transition; deprecate old APIs gradually |
| Schema validation too strict | Medium | Medium | Provide schema generator tool; validate against all six known variants before deployment |
| Ps calculation inaccurate | Medium | Medium | Cross-check against published Gripen performance charts; document assumptions |
| State migration complex | High | Medium | Make `migrate_state()` optional; document which subsystems support migration |
| Six variants poorly documented | Medium | Low | Source all parameters from public references; add citations in config comments |
| Runtime swap destabilizes simulation | Low | High | Require validation before swap; implement rollback on failure |

---

## 8. Relationship to Other Plans

| Plan | Interaction with FR-8 |
|------|-----------------------|
| **FR-1 through FR-7** | All must implement `ISubsystem` interface during transition period. Existing `__init__` patterns compatible with `initialize()` wrapper. |
| **FR-9-PLAN** | Weapons module must be swappable (e.g., Meteor vs AMRAAM loadout). FR-8 provides the mechanism. |
| **FR-10-PLAN** | Data recording must log variant ID and config hash for replay correlation. FR-8 provides `ConfigLoader.get_config_hash()`. |

### 8.1 Subsystem Dependency Graph

```mermaid
graph TD
    SM[SubsystemManager]
    SM --> P[Physics FR-1]
    SM --> F[FCS FR-2]
    SM --> PR[Propulsion FR-3]
    SM --> A[Aero FR-4]
    SM --> S[Sensors FR-5]
    SM --> E[EW FR-6]
    SM --> L[Landing FR-7]
    SM --> W[Weapons FR-9]
    SM --> D[DataRecorder FR-10]
    
    P --> F
    PR --> P
    A --> P
    S --> E
    L --> F
    W --> S
    D -.record all.-> P
    D -.record all.-> F
    D -.record all.-> PR
    D -.record all.-> S
    D -.record all.-> E
    D -.record all.-> L
    D -.record all.-> W
```

---

## 9. New Config Keys Summary

| JSON Path | Key | Purpose |
|-----------|-----|---------|
| `variants[0]` | `JAS-39A_FirstGen` | Full config for variant A |
| `variants[1]` | `JAS-39B_Trainer` | Full config for variant B |
| `variants[3]` | `JAS-39D_TrainerNATO` | Full config for variant D |
| `variants[5]` | `JAS-39F_AdvancedTrainer` | Full config for variant F |

All other keys additive within existing variant structure (no changes to C/E baselines).

---

## 10. Definition of Done

FR-8 is considered complete when:

- [ ] `subsystem_manager.py` created with all six tasks implemented
- [ ] `ISubsystem` ABC defined and documented
- [ ] All 22 test cases pass
- [ ] `gripen_config.json` contains six complete variants
- [ ] `gripen_schema.json` validates all six variants
- [ ] `ConfigValidator` enforces mass, T/W, wing loading constraints
- [ ] `compute_specific_excess_power()` produces realistic values (±10% of published data)
- [ ] `SubsystemManager.swap_subsystem()` executes without simulator restart
- [ ] State migration preserves continuity for radar and sensor swaps
- [ ] Invalid config rejected before subsystem instantiation
- [ ] All modules (FR-1 through FR-7) adapted to `ISubsystem` or wrapped
- [ ] `example_usage()` demonstrates C → E upgrade with Ps validation

---

## 11. Out of Scope for This Plan

- GUI for variant selection (command-line interface sufficient)
- Plugin system for third-party modules (future enhancement)
- Distributed simulation (multi-process architecture)
- Real-time Operating System (RTOS) integration
- Hardware-in-the-loop (HIL) support
- Configuration encryption or code signing
- Automated parameter tuning (e.g., PID gain optimization)

---

## 12. Identified Plan Gaps and Suggested Resolutions

**Gap 1 — Two-Seat Variants Have No Second Crew Model:**
Variants B, D, F are trainers with instructor and student. The simulator models only one pilot.
*Suggestion: add `crew_count` field to config. When `crew_count == 2`, `empty_weight_kg` includes
instructor weight but no additional logic is implemented. Document as a future enhancement for
multi-crew training scenarios.*

**Gap 2 — Ps Calculation Requires Drag Polar:**
`compute_specific_excess_power()` needs drag at a given flight condition. This requires the
full drag polar from FR-4. *Suggestion: `compute_ps()` accepts pre-computed drag as input, or
calls `AerodynamicsModel.compute_drag(...)` if FR-4 module is available.*

**Gap 3 — Validation Does Not Check Control Surface Saturation:**
Physical validation checks mass and thrust but not whether PID gains can command control
surfaces beyond their deflection limits. *Suggestion: add `validate_control_authority()` that
checks max commanded deflection vs `max_elevon_deflection_deg` from config.*

**Gap 4 — Schema Validation Performance Overhead:**
JSONSchema validation on every config load may be slow for large configs. *Suggestion: cache
validated configs with a hash; skip validation if hash matches. Document that manual JSON edits
require hash invalidation.*

**Gap 5 — No Rollback on Partial Swap Failure:**
If subsystem swap fails after old subsystem is shut down but before new one initializes,
simulator is in invalid state. *Suggestion: implement two-phase commit: validate new subsystem
before shutting down old one. Only swap pointer after validation passes.*

**Gap 6 — Variant A/B Have Older Datalink (Link-11 vs Link-16):**
FR-5 plan implements Link-16 only. Variants A/B predate Link-16. *Suggestion: add
`datalink_type` field to config. When `datalink_type == "Link-11"`, reduce message rate and
remove some J-series message types. Document as simplified approximation.*

---

## 13. Approval

| Role | Name | Date | Decision |
|------|------|------|----------|
| Technical Lead | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |
| Project Manager | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |

---

*End of FR-8-PLAN.md*
