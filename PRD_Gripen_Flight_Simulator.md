# Product Requirements Document
## Saab JAS 39 Gripen High-Fidelity Flight Simulator

**Document Version:** 1.0  
**Date:** February 16, 2026  
**Status:** Requirements Definition Phase  
**Classification:** Unclassified

---

## 1. Executive Summary

### 1.1 Project Overview
This document defines the requirements for developing a high-fidelity, mathematically accurate flight simulator for the Saab JAS 39 Gripen multi-role fighter aircraft. The simulator will be implemented as a software system capable of integration with modern game engines (Unity, Unreal Engine, or custom C++ engine).

### 1.2 Purpose
To create a study-level flight simulation that accurately models the Gripen's unique characteristics including:
- Relaxed static stability design
- Canard-delta wing configuration
- Advanced fly-by-wire (FBW) flight control system
- Electronic warfare capabilities
- Short Take-Off and Landing (STOL) operations

### 1.3 Scope
The system shall provide:
- Physics-based flight dynamics modeling (6-DoF)
- Digital flight control system simulation
- Modular subsystem architecture supporting upgrades
- Sensor and avionics simulation
- Electronic warfare system modeling
- Landing and ground operations logic

---

## 2. System Requirements

### 2.1 Functional Requirements

#### FR-1: Flight Dynamics Engine
**Priority:** Critical  
**Description:** The system shall implement a Six Degrees of Freedom (6-DoF) rigid body physics model.

**Sub-requirements:**
- FR-1.1: Calculate aircraft motion using Newton's Second Law: $\sum \vec{F} = m \dot{\vec{v}} + \vec{\omega} \times (m \vec{v})$
- FR-1.2: Support non-linear aerodynamic coefficients ($C_L$, $C_D$, $C_m$) sensitive to Mach number and Angle of Attack
- FR-1.3: Model vortex lift interaction between canards and delta wing
- FR-1.4: Implement International Standard Atmosphere (ISA) for dynamic air density calculations
- FR-1.5: Support flight envelope from 0 to Mach 2.0
- FR-1.6: Handle Angle of Attack range from -10° to +80°

#### FR-2: Flight Control System (FCS)
**Priority:** Critical  
**Description:** The system shall implement a digital fly-by-wire control system with relaxed stability management.

**Sub-requirements:**
- FR-2.1: Convert pilot input to commanded G-loads and roll rates (not direct control surface commands)
- FR-2.2: Implement triple-redundant PID feedback loops with configurable gains
- FR-2.3: Execute control law calculations at ≥400Hz update rate
- FR-2.4: Support mode transitions: Combat Mode, Cruise Mode, Landing Mode
- FR-2.5: Provide Alpha (α) Command logic for landing operations
- FR-2.6: Implement automatic stability augmentation
- FR-2.7: Support manual override with appropriate warnings

#### FR-3: Propulsion System
**Priority:** Critical  
**Description:** The system shall model turbofan engine behavior with thermodynamic accuracy.

**Sub-requirements:**
- FR-3.1: Calculate net thrust as function of altitude, Mach number, and throttle position
- FR-3.2: Implement fuel consumption using TSFC (Thrust Specific Fuel Consumption)
- FR-3.3: Update aircraft center of gravity dynamically based on fuel burn
- FR-3.4: Support engine variants: Volvo RM12 and GE F414-GE-39E
- FR-3.5: Model engine spool-up and spool-down dynamics
- FR-3.6: Implement temperature and pressure limits

#### FR-4: Aerodynamic Modeling
**Priority:** Critical  
**Description:** The system shall accurately model the Gripen's unique aerodynamic characteristics.

**Sub-requirements:**
- FR-4.1: Calculate lift using: $L = \frac{1}{2} \rho v^2 S C_L$
- FR-4.2: Model canard-generated vortex effects on main wing lift
- FR-4.3: Implement drag polar with compressibility effects
- FR-4.4: Calculate moment coefficients for pitch, roll, and yaw
- FR-4.5: Support ground effect modeling
- FR-4.6: Model control surface effectiveness across flight envelope

#### FR-5: Sensor and Avionics Suite
**Priority:** High  
**Description:** The system shall simulate radar, infrared search and track (IRST), and datalink capabilities.

**Sub-requirements:**
- FR-5.1: Implement radar detection using: $P_r = \frac{P_t G^2 \lambda^2 \sigma}{(4\pi)^3 R^4}$
- FR-5.2: Support Pulse-Doppler and AESA radar modes
- FR-5.3: Model target radar cross-section (RCS) effects
- FR-5.4: Implement sensor fusion logic combining multiple data sources
- FR-5.5: Simulate Large Area Display (LAD) presentation
- FR-5.6: Model IRST detection based on target heat signature
- FR-5.7: Support Link-16 datalink simulation

#### FR-6: Electronic Warfare System
**Priority:** High  
**Description:** The system shall model offensive and defensive electronic warfare capabilities.

**Sub-requirements:**
- FR-6.1: Implement noise jamming with burn-through range calculation
- FR-6.2: Model Digital Radio Frequency Memory (DRFM) deception jamming
- FR-6.3: Calculate range/velocity gate steal effects
- FR-6.4: Simulate radar warning receiver (RWR) functionality
- FR-6.5: Model countermeasure dispensing (chaff/flare)
- FR-6.6: Calculate jamming effectiveness based on power and bandwidth ratios

#### FR-7: Landing Logic
**Priority:** High  
**Description:** The system shall implement specialized STOL landing procedures.

**Sub-requirements:**
- FR-7.1: Provide Alpha Command mode maintaining 12-14° AoA on approach
- FR-7.2: Implement autothrottle for descent rate control
- FR-7.3: Calculate canard aerodynamic braking on touchdown
- FR-7.4: Support short-field landing distance ≤500 meters
- FR-7.5: Model weight-on-wheels sensor triggering
- FR-7.6: Implement nose wheel steering logic

#### FR-8: Modular Subsystem Architecture
**Priority:** High  
**Description:** The system shall support upgrades and variant configurations through modular design.

**Sub-requirements:**
- FR-8.1: Implement component-based architecture with standardized interfaces
- FR-8.2: Support JSON/XML configuration files for variant definitions
- FR-8.3: Enable runtime subsystem swapping without code recompilation
- FR-8.4: Validate upgrades against physical constraints
- FR-8.5: Calculate and verify Specific Excess Power ($P_s$) for any configuration
- FR-8.6: Support aircraft variants: JAS 39A/B/C/D/E/F

#### FR-9: Weapon Systems
**Priority:** Medium  
**Description:** The system shall model air-to-air and air-to-ground weapon employment.

**Sub-requirements:**
- FR-9.1: Simulate Meteor and IRIS-T missile guidance
- FR-9.2: Calculate launch success zones
- FR-9.3: Model weapon pylons and drag effects
- FR-9.4: Implement stores management system
- FR-9.5: Calculate aircraft performance with various loadouts

#### FR-10: Data Recording and Replay
**Priority:** Medium  
**Description:** The system shall provide comprehensive flight data recording capabilities.

**Sub-requirements:**
- FR-10.1: Record all flight parameters at minimum 60Hz
- FR-10.2: Support flight replay functionality
- FR-10.3: Export data in standard formats (CSV, HDF5)
- FR-10.4: Provide telemetry streaming capability
- FR-10.5: Support "black box" recorder mode

### 2.2 Non-Functional Requirements

#### NFR-1: Performance
- NFR-1.1: Physics engine shall execute at ≥400Hz for FCS calculations
- NFR-1.2: Visual rendering shall maintain ≥60 FPS on target hardware
- NFR-1.3: Sub-stepping shall prevent numerical instability in high-G maneuvers
- NFR-1.4: System latency from input to visual feedback shall be ≤50ms

#### NFR-2: Accuracy
- NFR-2.1: Flight dynamics shall match published Gripen performance data within 5%
- NFR-2.2: All mathematical models shall be based on peer-reviewed physics
- NFR-2.3: Sensor models shall reflect real-world detection ranges within 10%
- NFR-2.4: Fuel consumption shall match published TSFC values within 3%

#### NFR-3: Maintainability
- NFR-3.1: Code shall follow C++ coding standards (ISO C++17 or later)
- NFR-3.2: All subsystems shall have unit test coverage ≥80%
- NFR-3.3: Documentation shall be generated from code comments (Doxygen)
- NFR-3.4: Configuration files shall be human-readable (JSON/XML)

#### NFR-4: Extensibility
- NFR-4.1: New aircraft variants shall be addable without core code changes
- NFR-4.2: Plugin architecture shall support third-party modules
- NFR-4.3: API shall be provided for external visualization systems
- NFR-4.4: Physics model shall be engine-agnostic

#### NFR-5: Compliance
- NFR-5.1: Code shall meet MISRA C++ guidelines for safety-critical systems
- NFR-5.2: No classified data shall be used or required
- NFR-5.3: All specifications shall be based on publicly available information
- NFR-5.4: Export control regulations shall be considered for distribution

---

## 3. Technical Architecture

### 3.1 System Components

```
┌─────────────────────────────────────────────────────────┐
│                  User Interface Layer                    │
│  (Cockpit Display, Controls, HUD, Instruments)          │
└─────────────────────────────────────────────────────────┘
                          ↓
┌─────────────────────────────────────────────────────────┐
│              Flight Management Layer                     │
│  (Mode Logic, Autopilot, Navigation)                    │
└─────────────────────────────────────────────────────────┘
                          ↓
┌─────────────────────────────────────────────────────────┐
│          Flight Control System (FCS) Layer               │
│  (Control Laws, Stability Augmentation)                 │
└─────────────────────────────────────────────────────────┘
                          ↓
┌─────────────────────────────────────────────────────────┐
│              Physics Engine Layer                        │
│  (6-DoF, Aerodynamics, Propulsion, Mass Properties)     │
└─────────────────────────────────────────────────────────┘
                          ↓
┌─────────────────────────────────────────────────────────┐
│           Sensor & Avionics Layer                        │
│  (Radar, IRST, EW, Datalinks)                          │
└─────────────────────────────────────────────────────────┘
                          ↓
┌─────────────────────────────────────────────────────────┐
│          Weapons & Stores Layer                          │
│  (Missile Guidance, Ballistics, Stores Management)      │
└─────────────────────────────────────────────────────────┘
                          ↓
┌─────────────────────────────────────────────────────────┐
│        Configuration & Data Management                   │
│  (Variant Configs, Telemetry, Data Recording)           │
└─────────────────────────────────────────────────────────┘
```

### 3.2 Data Flow Architecture

**High-Frequency Loop (400Hz+):**
1. Read pilot input devices
2. Execute FCS control laws
3. Calculate control surface deflections
4. Update 6-DoF physics state
5. Apply atmospheric and propulsion forces
6. Integrate motion equations

**Medium-Frequency Loop (60-120Hz):**
1. Update sensor detections
2. Process radar/IRST tracking
3. Evaluate weapon employment zones
4. Update navigation state
5. Render visual display

**Low-Frequency Loop (1-10Hz):**
1. Process datalink messages
2. Update mission systems
3. Log flight data
4. Check system health

### 3.3 Module Interface Specification

All subsystems shall implement standardized interfaces:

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

---

## 4. Mathematical Foundation

### 4.1 Core Equations

#### 4.1.1 Equations of Motion
$$\sum \vec{F} = m \dot{\vec{v}} + \vec{\omega} \times (m \vec{v})$$

Where:
- $m$: Aircraft mass (variable with fuel burn)
- $\vec{v}$: Velocity vector
- $\vec{\omega}$: Angular velocity vector

#### 4.1.2 Lift Equation
$$L = \frac{1}{2} \rho v^2 S C_L$$

Where:
- $\rho$: Air density (ISA model)
- $v$: True airspeed
- $S$: Reference wing area
- $C_L$: Lift coefficient (function of α, M)

#### 4.1.3 Alpha Command Control Law
$$u_{landing} = K_{p} (\alpha_{ref} - \alpha_{actual}) + K_{q} \cdot q + K_{i} \int (\alpha_{ref} - \alpha_{actual}) \, dt$$

Where:
- $K_p$: Proportional gain
- $K_q$: Pitch rate damping
- $K_i$: Integral gain
- $q$: Pitch rate

#### 4.1.4 Radar Range Equation
$$P_r = \frac{P_t G^2 \lambda^2 \sigma}{(4\pi)^3 R^4}$$

Where:
- $P_r$: Received power
- $P_t$: Transmitted power
- $G$: Antenna gain
- $\sigma$: Target radar cross-section
- $R$: Range to target

#### 4.1.5 Burn-Through Range (EW)
$$R_{bt} = \sqrt{\frac{P_t \cdot G \cdot \sigma}{P_j \cdot G_j \cdot (B_r / B_j)}}$$

Where:
- $P_j$: Jamming power
- $G_j$: Jammer antenna gain
- $B_r$: Radar bandwidth
- $B_j$: Jammer bandwidth

#### 4.1.6 Specific Excess Power
$$P_s = \frac{(T - D) \cdot V}{W}$$

Where:
- $T$: Thrust
- $D$: Drag
- $V$: Velocity
- $W$: Weight

---

## 5. Configuration Management

### 5.1 Variant Support
The system shall support the following Gripen variants through configuration files:
- JAS 39A: Single-seat, first generation
- JAS 39B: Two-seat trainer variant
- JAS 39C: Upgraded single-seat (NATO compatible)
- JAS 39D: Upgraded two-seat
- JAS 39E: Advanced single-seat (Gripen NG)
- JAS 39F: Advanced two-seat (Gripen NG)

### 5.2 Configuration File Structure
See `gripen_config.json` for detailed parameter definitions.

Key configuration categories:
- Physical properties (mass, dimensions)
- Propulsion parameters (thrust, TSFC, temperature limits)
- Aerodynamic coefficients (drag polar, lift curves)
- Avionics specifications (radar modes, EW capabilities)
- Flight control gains (PID parameters)

---

## 6. Validation and Testing

### 6.1 Validation Requirements

#### VR-1: Flight Envelope Validation
- Compare simulated performance against published specifications
- Validate maximum speed, altitude, and G-limits
- Verify takeoff and landing distances

#### VR-2: Handling Qualities
- Assess pilot control response against Cooper-Harper scale
- Validate mode transitions (combat to landing)
- Verify stability augmentation effectiveness

#### VR-3: System Integration
- Test all subsystem interfaces
- Validate data flow at all loop frequencies
- Verify configuration loading for all variants

#### VR-4: Physical Correctness
- Energy conservation checks across all maneuvers
- Momentum conservation validation
- Thermodynamic consistency in propulsion model

### 6.2 Test Cases

#### TC-1: Steady Level Flight
**Objective:** Validate trimmed flight at various speeds and altitudes  
**Criteria:** Forces sum to zero within 0.1% error margin

#### TC-2: Maximum Performance
**Objective:** Verify corner speed and maximum turn rate  
**Criteria:** Match published sustained turn rate within 5%

#### TC-3: STOL Landing
**Objective:** Validate short-field landing procedure  
**Criteria:** Achieve landing roll ≤500m with Alpha Command active

#### TC-4: Radar Detection
**Objective:** Test sensor range against various target RCS  
**Criteria:** Detection ranges match radar range equation within 10%

#### TC-5: Configuration Upgrade
**Objective:** Verify MLU configuration loading  
**Criteria:** All parameters update correctly, $P_s$ improves as expected

---

## 7. Implementation Phases

### Phase 1: Core Physics (Months 1-3)
**Deliverables:**
- 6-DoF physics engine
- ISA atmospheric model
- Basic aerodynamic model
- Integration with game engine

**Success Criteria:**
- Aircraft flies stably in level flight
- Forces balance in trimmed conditions
- Physics loop runs at ≥400Hz

### Phase 2: Flight Control System (Months 4-6)
**Deliverables:**
- FBW control laws implementation
- PID controller tuning
- Mode transition logic
- Alpha Command for landing

**Success Criteria:**
- Pilot can command G-loads and roll rates
- Aircraft remains stable without pilot input
- Smooth transitions between flight modes

### Phase 3: Propulsion and Systems (Months 7-9)
**Deliverables:**
- Engine thrust model
- Fuel system with CoG updates
- Hydraulic system simulation
- Landing gear dynamics

**Success Criteria:**
- Thrust varies correctly with altitude and speed
- Fuel consumption matches TSFC specifications
- Landing gear extends/retracts properly

### Phase 4: Sensors and Avionics (Months 10-12)
**Deliverables:**
- Radar detection model
- IRST simulation
- Sensor fusion logic
- HMI/LAD display

**Success Criteria:**
- Targets detected at appropriate ranges
- Multiple sensors provide unified tactical picture
- Display presents actionable information

### Phase 5: Electronic Warfare (Months 13-15)
**Deliverables:**
- Jamming effectiveness model
- DRFM deception simulation
- RWR functionality
- Countermeasure deployment

**Success Criteria:**
- Jamming reduces detection probability
- Deception creates ghost targets
- RWR identifies threat emitters

### Phase 6: Weapons Integration (Months 16-18)
**Deliverables:**
- Missile guidance simulation
- Launch zone computation
- Stores management
- Weapon effects

**Success Criteria:**
- Missiles track targets appropriately
- Launch zones calculated correctly
- Aircraft performance varies with loadout

### Phase 7: Validation and Polish (Months 19-21)
**Deliverables:**
- Complete test suite
- Performance optimization
- Documentation
- MLU configurations

**Success Criteria:**
- All test cases pass
- System runs smoothly on target hardware
- Documentation complete and accurate

---

## 8. Risk Assessment

### 8.1 Technical Risks

| Risk | Probability | Impact | Mitigation |
|------|-------------|--------|------------|
| Numerical instability in high-G maneuvers | Medium | High | Implement adaptive sub-stepping, Runge-Kutta integration |
| Insufficient performance on target hardware | Medium | Medium | Profile early, optimize hot paths, consider GPU acceleration |
| Classified data requirements | Low | High | Use only publicly available information, reverse-engineer from behavior |
| Complex FCS tuning | High | Medium | Implement automated gain tuning, use pilot feedback |
| Integration with game engine | Medium | Medium | Abstract physics from rendering, use middleware if needed |

### 8.2 Schedule Risks

| Risk | Probability | Impact | Mitigation |
|------|-------------|--------|------------|
| Underestimated complexity | Medium | High | Phased approach, early prototyping |
| Resource availability | Medium | Medium | Cross-train team members, document thoroughly |
| Scope creep | High | Medium | Strict change control, prioritize requirements |

---

## 9. Success Criteria

### 9.1 Minimum Viable Product (MVP)
The simulator shall be considered minimally viable when:
1. Aircraft can be flown safely through the entire flight envelope
2. Basic combat maneuvers are possible (turns, climbs, dives)
3. Takeoff and landing can be accomplished
4. Configuration files allow variant selection
5. Physics model is numerically stable

### 9.2 Full Release
The simulator shall be considered complete when:
1. All functional requirements are implemented
2. All test cases pass with acceptable margins
3. Performance meets NFR specifications
4. Documentation is complete
5. At least two aircraft variants are fully configured
6. MLU upgrade path is demonstrated

### 9.3 Study-Level Fidelity
The simulator shall be considered "study-level" when:
1. Flight dynamics match published data within 5%
2. Sensor models reflect real-world performance within 10%
3. Pilots familiar with the Gripen confirm handling realism
4. Academic or professional institutions can use for research
5. Mathematical models are peer-reviewable

---

## 10. Dependencies and Constraints

### 10.1 External Dependencies
- Game engine (Unity/Unreal) or custom rendering system
- Physics library (optional: JSBSim, OpenEaagles)
- Input device support (joystick, HOTAS)
- Operating system: Windows 10/11, Linux

### 10.2 Constraints
- No classified information shall be used
- All data must be from public sources
- Export control compliance required for distribution
- Performance must be achievable on consumer hardware

### 10.3 Assumptions
- Public Gripen specifications are sufficiently accurate
- Control law behavior can be reverse-engineered from pilot accounts
- Game engine can support 400Hz physics sub-stepping
- JSON configuration provides sufficient flexibility

---

## 11. Glossary

| Term | Definition |
|------|------------|
| 6-DoF | Six Degrees of Freedom - three translational and three rotational axes |
| AoA | Angle of Attack - angle between chord line and relative wind |
| AESA | Active Electronically Scanned Array radar |
| CoG | Center of Gravity |
| DRFM | Digital Radio Frequency Memory |
| FBW | Fly-By-Wire - electronic flight control system |
| FCS | Flight Control System |
| FDM | Flight Dynamics Model |
| IRST | Infrared Search and Track |
| ISA | International Standard Atmosphere |
| LAD | Large Area Display |
| MLU | Mid-Life Update |
| PID | Proportional-Integral-Derivative controller |
| RCS | Radar Cross Section |
| RWR | Radar Warning Receiver |
| STOL | Short Take-Off and Landing |
| TSFC | Thrust Specific Fuel Consumption |

---

## 12. References

### 12.1 Technical References
1. Stevens, B. L., & Lewis, F. L. (2003). *Aircraft Control and Simulation*
2. Etkin, B., & Reid, L. D. (1996). *Dynamics of Flight: Stability and Control*
3. Roskam, J. (1995). *Airplane Flight Dynamics and Automatic Flight Controls*
4. Blanchard, D. (1998). *Introduction to the Technology of Flight*

### 12.2 Gripen-Specific Sources
1. Saab public specifications and marketing materials
2. Swedish Defence Materiel Administration (FMV) public reports
3. Aviation Week technical articles
4. Flight International published performance data
5. Jane's All the World's Aircraft

### 12.3 Standards
1. ISO C++17 Programming Language Standard
2. MISRA C++ Guidelines for Safety-Critical Systems
3. DO-178C Software Considerations in Airborne Systems
4. MIL-STD-1797 Flying Qualities of Piloted Aircraft

---

## 13. Approval and Sign-Off

### 13.1 Document Control

| Version | Date | Author | Changes |
|---------|------|--------|---------|
| 0.1 | 2026-02-16 | Initial | Draft for review |
| 1.0 | 2026-02-16 | Initial | Approved for development |

### 13.2 Stakeholder Review

| Role | Name | Date | Status |
|------|------|------|--------|
| Technical Lead | [Pending] | [Pending] | [Pending] |
| Project Manager | [Pending] | [Pending] | [Pending] |
| Quality Assurance | [Pending] | [Pending] | [Pending] |
| Subject Matter Expert | [Pending] | [Pending] | [Pending] |

---

## Appendix A: Related Documents

1. `Gripen_Simulator_Master_Spec.md` - Detailed technical specification
2. `gripen_config.json` - Configuration file template
3. `test_specifications.md` - Detailed test procedures
4. `api_documentation.md` - Developer API reference

---

**End of Product Requirements Document**
