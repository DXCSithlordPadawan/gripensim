# Master Technical Specification: Saab JAS 39 Gripen Simulation
**Project Scope:** High-Fidelity Digital Twin, Flight Dynamics Model (FDM), and Modular Systems Architecture.

---

## 1. Core Physics & Flight Dynamics (6-DoF)
The simulation is built on a Six Degrees of Freedom (6-DoF) rigid-body model.
* **Equation of Motion:**
  $$\sum \vec{F} = m \dot{\vec{v}} + \vec{\omega} \times (m \vec{v})$$
* **Atmospheric Model:** International Standard Atmosphere (ISA) integration for dynamic density ($\rho$) and pressure ($P$).
* **Aero-Elasticity:** Non-linear Aerodynamic Coefficients ($C_L, C_D, C_m$) mapped to Mach and Angle of Attack ($\alpha$).
* **Vortex Lift:** Explicit modeling of the canard-wing interaction to simulate lift generation at high AoA.

---

## 2. Flight Control System (FCS) - Fly-By-Wire
The Gripen is aerodynamically unstable; the FCS acts as the stability integrator.
* **Combat Logic:** Joystick input is interpreted as G-load (Pitch) and Roll-Rate command.
* **Alpha ($\alpha$) Command Landing Logic:** In landing mode, the FCS maintains a reference Alpha ($\alpha_{ref}$) between 12° and 14°.
  $$u_{landing} = K_{p} (\alpha_{ref} - \alpha_{actual}) + K_{q} \cdot q + K_{i} \int (\alpha_{ref} - \alpha_{actual}) \, dt$$
* **STOL Capabilities:** Upon "Weight-on-Wheels" (WoW), the FCS triggers aerodynamic braking by tilting canards to $\approx 90^\circ$ to maximize drag and nose-gear downforce.

---

## 3. Propulsion: Volvo RM12 / GE F414-GE-39E
* **Thrust Model:** Net Thrust ($F_n$) is a function of Altitude ($h$), Mach ($M$), and Compressor Speed ($N_1$).
* **Fuel Flow:** Dynamic mass-flow calculation ($\dot{m}_f = TSFC \cdot F_n$).
* **Center of Gravity (CoG):** The physics engine must recalculate the moment of inertia as fuel levels in the internal tanks fluctuate.

---

## 4. Electronic Warfare (EW) & Sensors
* **Radar Range Equation:** $$P_r = \frac{P_t G^2 \lambda^2 \sigma}{(4\pi)^3 R^4}$$
* **AESA Modeling:** Interleaved search-and-track capabilities with variable gain ($G$).
* **Jamming & DRFM:** Model Noise Jamming via the Burn-Through Range ($R_{bt}$) formula:
  $$R_{bt} = \sqrt{\frac{P_t \cdot G \cdot \sigma}{P_j \cdot G_j \cdot (B_r / B_j)}}$$

---

## 5. Landing Logic & Flare Control

Unlike many carrier-based jets that "smash" onto the deck, the Gripen uses its canards as massive air brakes upon touchdown.

### 5.1 Autothrottle & Alpha Command
In landing mode, the FCS switches from G-command to Alpha (α) Command. The math maintains a specific Angle of Attack (typically 12–14°) regardless of weight, allowing the pilot to control the descent rate solely with the throttle.

### 5.2 The Goal State
The system targets a specific reference Alpha ($\alpha_{ref}$), typically 12° to 14° for the Gripen.

* If $\alpha_{actual} < \alpha_{ref}$: The FCS increases pitch/canard deflection.
* If $\alpha_{actual} > \alpha_{ref}$: The FCS reduces pitch to prevent a stall.

### 5.3 The Mathematical Control Loop
The software must calculate the Alpha Error ($\alpha_{\epsilon}$) and feed it into the elevon/canard actuator logic:

$$\alpha_{\epsilon} = \alpha_{ref} - \alpha_{actual}$$

The command sent to the control surfaces ($u_{landing}$) is a combination of this error and the pitch rate ($q$) to provide damping:

$$u_{landing} = K_{p} \cdot \alpha_{\epsilon} + K_{q} \cdot q + K_{i} \int \alpha_{\epsilon} \, dt$$

Where:
* $K_p$: Proportional gain (responsiveness to alpha changes).
* $K_q$: Pitch rate damping (prevents "pitch oscillations" or "bobbing" on approach).
* $K_i$: Integral gain (removes steady-state error due to weight/CG shifts).

### 5.4 Autothrottle Integration (Speed-on-Thrust)
Since the pitch is "locked" to a specific Alpha, the pilot controls the Rate of Descent (RoD) using only the throttle.

**Math:** The simulator must calculate the Vertical Velocity ($V_z$) as a function of Thrust ($T$) and Lift ($L$).

If the pilot increases thrust, the aircraft climbs or shallows the glide slope while maintaining the same nose-high $\alpha_{ref}$ attitude.

### 5.5 Touchdown & Weight-on-Wheels (WoW)
Once the Weight-on-Wheels sensor triggers (Load > 2000kg):

1. The Alpha logic is disabled.
2. **Canard Flare:** The FCS commands $\delta_{canard} \approx 90^\circ$ to the relative wind.
3. **Aerodynamic Drag Equation:** 
   $$F_{drag} = \frac{1}{2} \rho v^2 S(C_{D,base} + C_{D,canard})$$

### 5.6 Canard Braking Logic
Upon nose-wheel touchdown, the FCS must command the canards to a full-forward tilt (nearly 90° to the airflow).

**Math:** 
$$D_{total} = D_{airframe} + (q \cdot S_{canard} \cdot C_{D,max} \cdot \sin(\theta_{tilt}))$$

This creates a massive aerodynamic downforce on the nose wheel, allowing for immediate and aggressive manual wheel braking without skidding.

---

## 6. Electronic Warfare (EW) & Signal Processing

The Gripen E uses the MFS (Multi-Functional System) Electronic Warfare suite. In a simulator, this is modeled as "Digital Radio Frequency Memory" (DRFM).

### 6.1 The Noise Jamming Equation
To simulate "masking" an enemy radar, your software must calculate the Burn-Through Range ($R_{bt}$).

$$R_{bt} = \sqrt{\frac{P_t \cdot G \cdot \sigma}{P_j \cdot G_j \cdot (B_r / B_j)}}$$

Where:
* $P_j$: Jamming power.
* $B_r / B_j$: The ratio of the radar's bandwidth to the jammer's bandwidth.

### 6.2 Deception Jamming (Range/Velocity Gate Steal)
This requires the software to create "Ghost Targets" by capturing the incoming radar pulse and re-transmitting it with a slight time delay ($\Delta t$) or frequency shift ($f_d$), tricking the enemy's math into seeing a target that isn't there.

The delay calculation:
$$\Delta R_{fake} = \frac{c \cdot \Delta t}{2}$$

Where $c$ is the speed of light, creating an apparent range offset.

### 6.3 Radar Warning Receiver (RWR)
The RWR must detect and classify threat emitters based on:
* Pulse Repetition Frequency (PRF)
* Signal strength and direction
* Emission characteristics matching known threat library

---

## 7. Modular Subsystem Upgrades (Extensibility)
The simulation supports subsystem swapping via a **Port-Based Interface**. Each module must adhere to physical conservation laws (Mass, Momentum, Energy).

### 7.1 Upgrade Validation Requirements:
1. **Propulsion:** Must respect the Brayton Cycle limits. Thrust increases must correlate with $\dot{m}$ (mass flow) or $T$ (temperature) variables.
2. **Aerodynamics:** Upgrades to airframe (e.g., drag reduction) must be reflected in the non-linear $C_D$ lookup tables.
3. **Avionics:** Radar upgrades must modify the Gain ($G$) and Peak Power ($P_t$) variables within the Radar Range Equation.

### 7.2 Mathematical Proof of Improvement:
Any "Improved" module must be verified by calculating the **Specific Excess Power ($P_s$)**:
$$P_s = \frac{(T - D) \cdot V}{W}$$
* **$T$**: Thrust | **$D$**: Drag | **$V$**: Velocity | **$W$**: Weight
* An upgrade is "Physically Possible" only if $P_s$ remains within the structural and thermal limits of the airframe materials.

---

## 8. Technical Validation Table (MLU Parameters)

| Subsystem | Variable Name | Physics Impact | Mathematical Result (Proof) |
|-----------|---------------|----------------|----------------------------|
| **Engine** | $T_{it}$ (Turbine Inlet Temp) | Increases Thermal Efficiency | Higher $F_n$ (Thrust) for the same fuel flow $\dot{m}_f$. |
| **Engine** | $\dot{m}_{air}$ (Mass Flow) | Increases Bypass Ratio | Improved TSFC (Lower fuel burn at cruise). |
| **Airframe** | $C_{D,0}$ (Zero-Lift Drag) | Smoothing/Coating upgrades | Higher $V_{max}$ and improved $P_s$ (Specific Excess Power). |
| **Airframe** | $S_{canard}$ (Surface Area) | Larger Canards (Gripen E style) | Increased $C_{L,max}$ and higher pitch rate $q$ at low speeds. |
| **Radar** | $G_{ant}$ (Antenna Gain) | Transition from Mechanical to AESA | $R_{max} \propto \sqrt[4]{G^2}$. Doubling gain increases range by ≈41%. |
| **EW Suite** | $P_j$ (Jamming Power) | Higher ERP (Effective Radiated Power) | Reduces enemy $R_{bt}$ (Burn-through range) via noise floor elevation. |
| **FCS** | $f_{sample}$ (Sample Rate) | Faster Processor / Digital Bus | Lower transport delay; allows for tighter PID gains ($K_p$, $K_d$) without oscillation. |
| **Structures** | $W_{empty}$ (Empty Weight) | Carbon Fiber / Weight Reduction | Improved Thrust-to-Weight Ratio (T/W) and lower wing loading. |

---

## 9. Physical Validation & Constraints

All "improvements" must be mathematically provable and physically bounded.

### 9.1 Conservation Laws
* **Total Energy:** $E = mgh + \frac{1}{2}mv^2$ must be conserved.
* **Momentum:** Linear and angular momentum must be conserved in all maneuvers.
* **Mass:** Total mass must decrease monotonically as fuel is consumed.

### 9.2 Structural Limits
Every upgrade must be verified against the **V-n Diagram** (Velocity-Load Factor diagram).

**The Constraint:** If you increase Thrust ($T$), you must verify that the aircraft doesn't exceed its:
* Maximum Structural Speed ($V_{ne}$)
* Maximum Dynamic Pressure ($q_{max}$)
* G-Load limits (+9G / -3G for Gripen)

### 9.3 Performance Validation
**The Proof:** An MLU that increases weight (e.g., more sensors) must mathematically decrease the Sustained Turn Rate (STR) unless there is a compensatory increase in Thrust or Lift.

$$STR = \frac{\sqrt{n^2 - 1}}{V}$$

Where $n$ is the Load Factor, limited by $(T - D)$.

### 9.4 Thermodynamic Limits
Engine upgrades must respect:
* Maximum turbine inlet temperature (material limits)
* Compressor stall margins
* Thermal expansion constraints

---

## 10. Atmospheric Model (ISA Standard)

### 10.1 Temperature
$$T = T_0 - L \cdot h$$

Where:
* $T_0$ = 288.15 K (sea level standard temperature)
* $L$ = 0.0065 K/m (temperature lapse rate)
* $h$ = altitude in meters

### 10.2 Pressure
$$P = P_0 \left(1 - \frac{L \cdot h}{T_0}\right)^{\frac{g \cdot M}{R \cdot L}}$$

Where:
* $P_0$ = 101325 Pa (sea level pressure)
* $g$ = 9.80665 m/s² (gravity)
* $M$ = 0.0289644 kg/mol (molar mass of air)
* $R$ = 8.31447 J/(mol·K) (universal gas constant)

### 10.3 Density
$$\rho = \frac{P \cdot M}{R \cdot T}$$

---

## 11. Aerodynamic Coefficient Models

### 11.1 Lift Coefficient
The lift coefficient varies with angle of attack and Mach number:

$$C_L = C_{L,0} + C_{L,\alpha} \cdot \alpha + C_{L,\delta_e} \cdot \delta_e$$

Where:
* $C_{L,0}$: Zero-lift coefficient
* $C_{L,\alpha}$: Lift curve slope
* $\delta_e$: Elevon deflection

### 11.2 Drag Polar
$$C_D = C_{D,0} + K \cdot C_L^2 + C_{D,wave}(M)$$

Where:
* $C_{D,0}$: Zero-lift drag (parasitic drag)
* $K$: Induced drag factor
* $C_{D,wave}$: Wave drag (function of Mach number)

### 11.3 Moment Coefficient
$$C_m = C_{m,0} + C_{m,\alpha} \cdot \alpha + C_{m,q} \cdot \frac{q \cdot \bar{c}}{2V}$$

Where:
* $C_{m,0}$: Zero-alpha pitching moment
* $C_{m,\alpha}$: Static stability derivative
* $C_{m,q}$: Pitch damping derivative
* $\bar{c}$: Mean aerodynamic chord

---

## 12. Implementation Notes

### 12.1 Numerical Integration
Use **4th-order Runge-Kutta (RK4)** for integrating equations of motion:

```
k1 = f(t, x)
k2 = f(t + dt/2, x + dt*k1/2)
k3 = f(t + dt/2, x + dt*k2/2)
k4 = f(t + dt, x + dt*k3)
x_next = x + (dt/6) * (k1 + 2*k2 + 2*k3 + k4)
```

### 12.2 Sub-Stepping Strategy
When visual frame rate is 60Hz (16.67ms) but FCS requires 400Hz (2.5ms):

```cpp
const double visualDeltaTime = 1.0 / 60.0;
const double physicsDeltaTime = 1.0 / 400.0;
const int subSteps = (int)(visualDeltaTime / physicsDeltaTime);

for (int i = 0; i < subSteps; i++) {
    UpdateFCS(physicsDeltaTime);
    UpdatePhysics(physicsDeltaTime);
}
UpdateVisuals();
```

### 12.3 Coordinate Systems
* **Body Frame:** Origin at aircraft CG, x-forward, y-right, z-down
* **Earth Frame:** NED (North-East-Down) for navigation
* **Wind Frame:** Aligned with relative velocity vector

---

**Document Status:** Final Consolidated Version 1.1  
**Compiler Note:** Ensure C++ physics loops run at $\ge$ 400Hz for numerical stability.

---

## Appendix A: Symbol Definitions

| Symbol | Definition | Units |
|--------|------------|-------|
| $\alpha$ | Angle of Attack | degrees or radians |
| $\rho$ | Air density | kg/m³ |
| $V$ | True airspeed | m/s |
| $M$ | Mach number | dimensionless |
| $C_L$ | Lift coefficient | dimensionless |
| $C_D$ | Drag coefficient | dimensionless |
| $C_m$ | Moment coefficient | dimensionless |
| $F_n$ | Net thrust | Newtons |
| $\dot{m}_f$ | Fuel mass flow | kg/s |
| $TSFC$ | Thrust Specific Fuel Consumption | kg/(N·s) |
| $P_s$ | Specific Excess Power | m/s |
| $q$ | Pitch rate | rad/s or deg/s |
| $\delta_e$ | Elevon deflection | degrees |
| $\delta_c$ | Canard deflection | degrees |

---

**End of Technical Specification**
