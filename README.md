# Gripen Flight Simulator - Project Documentation

## Overview

This repository contains the complete specification and reference implementation for a high-fidelity Saab JAS 39 Gripen flight simulator. The simulator is designed for integration with modern game engines and provides mathematically accurate modeling of the Gripen's unique flight characteristics.

## Project Structure

```
gripen/
├── PRD_Gripen_Flight_Simulator.md          # Product Requirements Document
├── Gripen_Simulator_Master_Spec.md         # Technical Specification
├── gripen_config.json                       # Aircraft configuration data
├── fcs_control_laws.cpp                     # Flight Control System implementation
├── physics_engine.py                        # 6-DoF physics engine
├── radar_ew_simulation.py                   # Radar and EW systems
└── README.md                                # This file
```

## Key Documents

### 1. Product Requirements Document (PRD)
**File:** `PRD_Gripen_Flight_Simulator.md`

Comprehensive product requirements including:
- Functional requirements (FR-1 through FR-10)
- Non-functional requirements (performance, accuracy, maintainability)
- System architecture and data flow
- Validation and testing requirements
- Implementation phases (21-month roadmap)
- Risk assessment and mitigation strategies

**Key Sections:**
- Flight dynamics engine (6-DoF)
- Flight Control System (FCS) with fly-by-wire
- Propulsion modeling (Volvo RM12 / GE F414)
- Sensor and avionics simulation
- Electronic warfare capabilities
- Modular subsystem architecture

### 2. Master Technical Specification
**File:** `Gripen_Simulator_Master_Spec.md`

Detailed mathematical and technical specifications including:
- Core physics equations (6-DoF motion)
- Flight control laws (Alpha Command, G-Command)
- Landing logic and STOL procedures
- Electronic warfare mathematics
- Modular upgrade validation
- Physical constraints and limits

**Key Features:**
- Complete mathematical foundations
- ISA atmospheric modeling
- Aerodynamic coefficient models
- Implementation guidance
- Symbol definitions and units

### 3. Configuration File
**File:** `gripen_config.json`

JSON configuration supporting:
- JAS 39C Standard variant
- JAS 39E MLU (Mid-Life Update) variant
- Physical properties (mass, dimensions, G-limits)
- Propulsion parameters (thrust, TSFC, temperature)
- Aerodynamic coefficients
- Flight control PID gains
- Avionics specifications (radar, EW, sensors)
- Weapon systems

## Code Examples

### 1. Flight Control System
**File:** `fcs_control_laws.cpp`

C++ implementation featuring:
- Digital fly-by-wire control laws
- PID feedback controllers
- Alpha Command landing mode
- G-Command combat mode
- Triple-redundant logic
- Control surface mixing
- Anti-windup protection

**Usage:**
```cpp
FlightControlSystem fcs;
fcs.SetMode(FlightMode::LANDING);
fcs.SetLandingAlpha(12.0);  // degrees

ControlSurfaces surfaces = fcs.Update(state, input, dt);
```

### 2. Physics Engine
**File:** `physics_engine.py`

Python implementation featuring:
- 6-DoF rigid body dynamics
- ISA atmospheric model
- Aerodynamic force calculations
- Canard vortex lift modeling
- Propulsion system simulation
- RK4 numerical integration

**Usage:**
```python
engine = PhysicsEngine('gripen_config.json')
state = engine.rk4_step(state, controls, dt)
```

### 3. Radar and Electronic Warfare
**File:** `radar_ew_simulation.py`

Python implementation featuring:
- Radar range equation calculations
- AESA multi-target tracking
- Noise jamming effectiveness
- DRFM deception capabilities
- Radar Warning Receiver (RWR)
- Threat classification

**Usage:**
```python
radar = RadarSystem(radar_params, is_aesa=True)
detected = radar.detect_targets(targets, own_position)

ew = ElectronicWarfare(ew_params)
effectiveness = ew.assess_jamming_effectiveness(...)
```

## Key Features

### Unique Gripen Characteristics

1. **Relaxed Static Stability**
   - Aerodynamically unstable by design
   - Requires constant FCS intervention
   - Enables extreme maneuverability

2. **Canard-Delta Configuration**
   - Canards generate vortex lift
   - Complex aerodynamic interactions
   - High angle-of-attack capability

3. **STOL Operations**
   - Alpha Command landing mode
   - Aerodynamic canard braking
   - 500-meter landing capability

4. **Electronic Warfare**
   - MFS EW Suite simulation
   - DRFM deception jamming
   - Comprehensive RWR

### Technical Highlights

- **Physics Fidelity:** 400Hz+ update rate for FCS
- **Mathematical Accuracy:** All models peer-reviewable
- **Modular Design:** Easy variant configuration
- **Extensible:** Plugin architecture for upgrades

## Mathematical Foundation

### Core Equations

**Equations of Motion:**
```
∑F = m·dv/dt + ω × (m·v)
```

**Lift Equation:**
```
L = ½ρv²SC_L
```

**Alpha Command Control Law:**
```
u_landing = K_p·(α_ref - α_actual) + K_q·q + K_i·∫(α_ref - α_actual)dt
```

**Radar Range Equation:**
```
P_r = (P_t·G²·λ²·σ) / ((4π)³·R⁴)
```

**Burn-Through Range (EW):**
```
R_bt = √[(P_t·G·σ) / (P_j·G_j·(B_r/B_j))]
```

## Implementation Phases

### Phase 1: Core Physics (Months 1-3)
- 6-DoF physics engine
- Atmospheric modeling
- Basic aerodynamics

### Phase 2: Flight Control (Months 4-6)
- FBW implementation
- PID tuning
- Mode transitions

### Phase 3: Propulsion (Months 7-9)
- Engine modeling
- Fuel system
- Landing gear

### Phase 4: Sensors (Months 10-12)
- Radar simulation
- IRST implementation
- Sensor fusion

### Phase 5: Electronic Warfare (Months 13-15)
- Jamming models
- DRFM deception
- RWR functionality

### Phase 6: Weapons (Months 16-18)
- Missile guidance
- Launch zones
- Stores management

### Phase 7: Validation (Months 19-21)
- Testing
- Optimization
- Documentation

## Configuration Management

### Supported Variants

1. **JAS 39C (Standard)**
   - Volvo RM12 engine
   - Pulse-Doppler radar
   - Empty weight: 6,800 kg
   - Max thrust: 80.5 kN

2. **JAS 39E (MLU)**
   - GE F414-GE-39E engine
   - AESA radar (Raven ES-05)
   - Empty weight: 8,000 kg
   - Max thrust: 98.0 kN
   - IRST capable
   - Enhanced EW suite

### Adding New Variants

Modify `gripen_config.json`:
```json
{
  "variants": [
    {
      "variant_id": "JAS-39F_Custom",
      "physical_properties": {...},
      "propulsion": {...},
      "aerodynamics": {...},
      "avionics": {...}
    }
  ]
}
```

## Technical Validation

### MLU Parameter Table

| Subsystem | Variable | Impact | Validation |
|-----------|----------|--------|------------|
| Engine | T_it | Thermal efficiency | Higher F_n for same fuel |
| Airframe | C_D,0 | Drag reduction | Higher V_max and P_s |
| Radar | G_ant | Antenna gain | R_max ∝ ⁴√(G²) |
| Structures | W_empty | Weight reduction | Improved T/W ratio |

### Physical Constraints

All upgrades must satisfy:
- **Energy Conservation:** E = mgh + ½mv²
- **Structural Limits:** V-n diagram compliance
- **Specific Excess Power:** P_s = (T-D)V/W
- **G-Load Limits:** +9G / -3G

## Dependencies

### Required Libraries

**C++ Implementation:**
- C++17 or later
- Standard Template Library (STL)
- Math library (cmath)
- JSON parser (e.g., nlohmann/json)

**Python Implementation:**
- Python 3.8+
- NumPy
- Dataclasses (Python 3.7+)

### Optional Dependencies
- Game engine (Unity/Unreal/Custom)
- Physics libraries (JSBSim, OpenEaagles)
- Visualization tools

## Compliance and Safety

### Standards
- ISO C++17 Programming Language Standard
- MISRA C++ Guidelines for Safety-Critical Systems
- MIL-STD-1797 Flying Qualities

### Constraints
- **No classified information used**
- All data from public sources
- Export control compliance required
- Academic/research use permitted

## Testing and Validation

### Test Cases

1. **TC-1: Steady Level Flight**
   - Forces sum to zero (±0.1% error)

2. **TC-2: Maximum Performance**
   - Turn rate within 5% of published data

3. **TC-3: STOL Landing**
   - Landing roll ≤500m with Alpha Command

4. **TC-4: Radar Detection**
   - Detection ranges within 10% of equation

5. **TC-5: Configuration Upgrade**
   - MLU parameters load correctly

### Success Criteria

**Minimum Viable Product:**
- Safe flight through envelope
- Basic combat maneuvers
- Takeoff and landing
- Configuration selection
- Numerical stability

**Study-Level Fidelity:**
- Flight dynamics within 5% of published
- Sensor performance within 10%
- Pilot-confirmed handling realism
- Peer-reviewable mathematics

## Performance Targets

- **Physics Loop:** ≥400Hz for FCS calculations
- **Visual Rendering:** ≥60 FPS
- **Input Latency:** ≤50ms
- **Numerical Stability:** All high-G maneuvers

## References

### Technical Literature
1. Stevens & Lewis - "Aircraft Control and Simulation"
2. Etkin & Reid - "Dynamics of Flight"
3. Roskam - "Airplane Flight Dynamics"

### Gripen Sources
1. Saab public specifications
2. Jane's All the World's Aircraft
3. Swedish Defence Materiel Administration
4. Aviation Week technical articles

## Contributing

When adding features or variants:
1. Validate against physical laws
2. Update configuration JSON
3. Add test cases
4. Document mathematical basis
5. Verify against published data

## License

This is a technical specification and reference implementation for educational and research purposes. All information is derived from publicly available sources.

## Version History

| Version | Date | Changes |
|---------|------|---------|
| 1.0 | 2026-02-16 | Initial release |

## Contact and Support

For questions, clarifications, or contributions, please refer to the PRD document section 13 (Approval and Sign-Off) for stakeholder contacts.

---

**Note:** This simulator is designed for study-level fidelity. While mathematically rigorous, it should not be used for operational flight training without validation by qualified aerospace engineers and test pilots.
