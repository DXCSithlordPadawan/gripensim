"""
Physics Engine for Gripen Flight Simulator
6-DoF Rigid Body Dynamics Implementation

This module implements the core physics calculations for aircraft motion
including forces, moments, and atmospheric modeling.

Author: Gripen Simulator Team
Date: 2026-02-16
Version: 1.0
"""

import numpy as np
from dataclasses import dataclass
from typing import Tuple
import json

# Constants
G_ACCEL = 9.80665  # m/s^2
DEG_TO_RAD = np.pi / 180.0
RAD_TO_DEG = 180.0 / np.pi


@dataclass
class AircraftConfig:
    """Aircraft configuration parameters from JSON"""
    empty_weight_kg: float
    wing_area_m2: float
    canard_area_m2: float
    cd0_base: float
    cl_alpha_per_rad: float
    cl_delta_elevon_per_rad: float
    cl_delta_canard_per_rad: float
    induced_drag_factor_k: float
    max_thrust_afterburner_kn: float
    tsfc_dry: float
    tsfc_afterburner: float


@dataclass
class StateVector:
    """6-DoF state vector"""
    # Position (Earth frame, NED)
    x: float  # North position (m)
    y: float  # East position (m)
    z: float  # Down position (m, negative = altitude)
    
    # Velocity (Body frame)
    u: float  # Forward velocity (m/s)
    v: float  # Lateral velocity (m/s)
    w: float  # Vertical velocity (m/s)
    
    # Orientation (Euler angles)
    phi: float    # Roll (rad)
    theta: float  # Pitch (rad)
    psi: float    # Yaw (rad)
    
    # Angular rates (Body frame)
    p: float  # Roll rate (rad/s)
    q: float  # Pitch rate (rad/s)
    r: float  # Yaw rate (rad/s)
    
    # Mass properties
    mass: float  # Current mass (kg)


@dataclass
class ControlInputs:
    """Control surface deflections"""
    canard_left: float   # rad
    canard_right: float  # rad
    elevon_left: float   # rad
    elevon_right: float  # rad
    rudder: float        # rad
    throttle: float      # [0, 1]
    afterburner: bool


@dataclass
class Forces:
    """Forces acting on aircraft (Body frame)"""
    fx: float  # X-axis force (N)
    fy: float  # Y-axis force (N)
    fz: float  # Z-axis force (N)


@dataclass
class Moments:
    """Moments acting on aircraft (Body frame)"""
    l: float  # Rolling moment (N·m)
    m: float  # Pitching moment (N·m)
    n: float  # Yawing moment (N·m)


class ISAAtmosphere:
    """International Standard Atmosphere model"""
    
    # ISA constants
    T0 = 288.15  # Sea level temperature (K)
    P0 = 101325  # Sea level pressure (Pa)
    L = 0.0065   # Temperature lapse rate (K/m)
    R = 287.05   # Specific gas constant for air (J/kg·K)
    
    @staticmethod
    def get_conditions(altitude: float) -> Tuple[float, float, float]:
        """
        Calculate atmospheric conditions at given altitude
        
        Args:
            altitude: Altitude above sea level (m)
            
        Returns:
            Tuple of (temperature_K, pressure_Pa, density_kg_m3)
        """
        # Temperature
        if altitude < 11000:
            temperature = ISAAtmosphere.T0 - ISAAtmosphere.L * altitude
        else:
            # Simplified - assume isothermal above tropopause
            temperature = ISAAtmosphere.T0 - ISAAtmosphere.L * 11000
        
        # Pressure
        if altitude < 11000:
            pressure = ISAAtmosphere.P0 * \
                      (1 - ISAAtmosphere.L * altitude / ISAAtmosphere.T0) ** 5.255
        else:
            P_11km = ISAAtmosphere.P0 * (1 - ISAAtmosphere.L * 11000 / ISAAtmosphere.T0) ** 5.255
            pressure = P_11km * np.exp(-G_ACCEL * (altitude - 11000) / 
                                       (ISAAtmosphere.R * temperature))
        
        # Density
        density = pressure / (ISAAtmosphere.R * temperature)
        
        return temperature, pressure, density
    
    @staticmethod
    def speed_of_sound(temperature: float) -> float:
        """
        Calculate speed of sound
        
        Args:
            temperature: Temperature (K)
            
        Returns:
            Speed of sound (m/s)
        """
        gamma = 1.4  # Ratio of specific heats for air
        return np.sqrt(gamma * ISAAtmosphere.R * temperature)


class AerodynamicsModel:
    """Aerodynamic force and moment calculations"""
    
    def __init__(self, config: AircraftConfig):
        self.config = config
    
    def calculate_forces_moments(self, 
                                 state: StateVector,
                                 controls: ControlInputs,
                                 rho: float) -> Tuple[Forces, Moments]:
        """
        Calculate aerodynamic forces and moments
        
        Args:
            state: Current aircraft state
            controls: Control surface deflections
            rho: Air density (kg/m^3)
            
        Returns:
            Tuple of (Forces, Moments)
        """
        # Calculate airspeed and alpha/beta
        V = np.sqrt(state.u**2 + state.v**2 + state.w**2)
        alpha = np.arctan2(state.w, state.u)
        beta = np.arcsin(state.v / V) if V > 0.1 else 0.0
        
        # Dynamic pressure
        q_bar = 0.5 * rho * V**2
        
        # Effective canard and elevon deflections
        delta_canard = (controls.canard_left + controls.canard_right) / 2.0
        delta_elevon = (controls.elevon_left + controls.elevon_right) / 2.0
        
        # Lift coefficient with canard vortex effect
        CL = (self.config.cl_alpha_per_rad * alpha + 
              self.config.cl_delta_elevon_per_rad * delta_elevon +
              self.config.cl_delta_canard_per_rad * delta_canard)
        
        # Apply vortex lift enhancement at high alpha
        vortex_factor = 1.0 + 0.3 * (np.sin(2 * alpha) ** 2)
        CL *= vortex_factor
        
        # Drag coefficient (drag polar)
        CD = self.config.cd0_base + self.config.induced_drag_factor_k * CL**2
        
        # Side force coefficient (simplified)
        CY = -0.5 * beta
        
        # Lift and drag in wind axes
        L = q_bar * self.config.wing_area_m2 * CL
        D = q_bar * self.config.wing_area_m2 * CD
        Y = q_bar * self.config.wing_area_m2 * CY
        
        # Transform to body axes
        forces = Forces(
            fx = -D * np.cos(alpha) + L * np.sin(alpha),
            fy = Y,
            fz = -D * np.sin(alpha) - L * np.cos(alpha)
        )
        
        # Moments (simplified model)
        # Real implementation would use detailed moment coefficients
        
        # Pitching moment
        Cm = -0.8 * alpha - 15.0 * state.q * 0.1  # Simplified
        M_pitch = q_bar * self.config.wing_area_m2 * 4.0 * Cm
        
        # Rolling moment (from differential surfaces)
        delta_aileron = (controls.elevon_left - controls.elevon_right) / 2.0
        Cl = 0.3 * delta_aileron - 0.2 * state.p
        M_roll = q_bar * self.config.wing_area_m2 * 8.0 * Cl
        
        # Yawing moment
        Cn = 0.1 * controls.rudder - 0.1 * state.r
        M_yaw = q_bar * self.config.wing_area_m2 * 6.0 * Cn
        
        moments = Moments(
            l = M_roll,
            m = M_pitch,
            n = M_yaw
        )
        
        return forces, moments


class PropulsionModel:
    """Engine thrust and fuel consumption"""
    
    def __init__(self, config: AircraftConfig):
        self.config = config
    
    def calculate_thrust(self,
                        throttle: float,
                        afterburner: bool,
                        altitude: float,
                        mach: float) -> Tuple[float, float]:
        """
        Calculate engine thrust and fuel flow
        
        Args:
            throttle: Throttle position [0, 1]
            afterburner: Afterburner engaged
            altitude: Altitude (m)
            mach: Mach number
            
        Returns:
            Tuple of (thrust_N, fuel_flow_kg_s)
        """
        # Maximum thrust (convert kN to N)
        max_thrust = self.config.max_thrust_afterburner_kn * 1000.0
        
        # Altitude correction (simplified)
        # Real model would use tables or polynomial fits
        alt_factor = np.exp(-altitude / 10000.0)
        
        # Mach correction (simplified)
        mach_factor = 1.0 - 0.2 * (mach - 0.8) if mach > 0.8 else 1.0
        mach_factor = np.clip(mach_factor, 0.5, 1.0)
        
        # Calculate thrust
        if afterburner:
            thrust = throttle * max_thrust * alt_factor * mach_factor
            tsfc = self.config.tsfc_afterburner
        else:
            # Military power is ~60% of max with AB
            thrust = throttle * 0.6 * max_thrust * alt_factor * mach_factor
            tsfc = self.config.tsfc_dry
        
        # Fuel flow
        fuel_flow = tsfc * thrust
        
        return thrust, fuel_flow


class PhysicsEngine:
    """Main 6-DoF physics engine"""
    
    def __init__(self, config_file: str):
        """
        Initialize physics engine with aircraft configuration
        
        Args:
            config_file: Path to JSON configuration file
        """
        with open(config_file, 'r') as f:
            data = json.load(f)
        
        # Load aircraft configuration (using standard variant)
        variant = data['variants'][0]  # JAS-39C Standard
        
        self.config = AircraftConfig(
            empty_weight_kg=variant['physical_properties']['empty_weight_kg'],
            wing_area_m2=variant['physical_properties']['wing_area_m2'],
            canard_area_m2=variant['physical_properties']['canard_area_m2'],
            cd0_base=variant['aerodynamics']['cd0_base'],
            cl_alpha_per_rad=variant['aerodynamics']['cl_alpha_per_rad'],
            cl_delta_elevon_per_rad=variant['aerodynamics']['cl_delta_elevon_per_rad'],
            cl_delta_canard_per_rad=variant['aerodynamics']['cl_delta_canard_per_rad'],
            induced_drag_factor_k=variant['aerodynamics']['induced_drag_factor_k'],
            max_thrust_afterburner_kn=variant['propulsion']['max_thrust_afterburner_kn'],
            tsfc_dry=variant['propulsion']['tsfc_dry'],
            tsfc_afterburner=variant['propulsion']['tsfc_afterburner']
        )
        
        self.aero_model = AerodynamicsModel(self.config)
        self.propulsion_model = PropulsionModel(self.config)
        self.atmosphere = ISAAtmosphere()
    
    def derivatives(self, 
                   state: StateVector,
                   controls: ControlInputs) -> StateVector:
        """
        Calculate state derivatives (equations of motion)
        
        Args:
            state: Current state vector
            controls: Control inputs
            
        Returns:
            State derivatives (d/dt of state)
        """
        # Get atmospheric conditions
        altitude = -state.z  # Negative z is altitude
        temp, press, rho = self.atmosphere.get_conditions(altitude)
        
        # Calculate airspeed and Mach
        V = np.sqrt(state.u**2 + state.v**2 + state.w**2)
        a = self.atmosphere.speed_of_sound(temp)
        mach = V / a if a > 0 else 0.0
        
        # Aerodynamic forces and moments
        aero_forces, aero_moments = self.aero_model.calculate_forces_moments(
            state, controls, rho)
        
        # Propulsion
        thrust, fuel_flow = self.propulsion_model.calculate_thrust(
            controls.throttle, controls.afterburner, altitude, mach)
        
        # Total forces (Body frame)
        # Thrust along x-axis, add gravity in Earth frame
        Fx = aero_forces.fx + thrust
        Fy = aero_forces.fy
        Fz = aero_forces.fz
        
        # Transform gravity to body frame
        g_body_x = -state.mass * G_ACCEL * np.sin(state.theta)
        g_body_y = state.mass * G_ACCEL * np.cos(state.theta) * np.sin(state.phi)
        g_body_z = state.mass * G_ACCEL * np.cos(state.theta) * np.cos(state.phi)
        
        Fx += g_body_x
        Fy += g_body_y
        Fz += g_body_z
        
        # Linear accelerations (Body frame)
        u_dot = Fx / state.mass - state.q * state.w + state.r * state.v
        v_dot = Fy / state.mass - state.r * state.u + state.p * state.w
        w_dot = Fz / state.mass - state.p * state.v + state.q * state.u
        
        # Angular accelerations (simplified - assumes symmetric aircraft)
        # Real implementation would use full inertia tensor
        Ixx = 12000.0  # kg·m^2 (approximate)
        Iyy = 45000.0
        Izz = 50000.0
        
        p_dot = aero_moments.l / Ixx
        q_dot = aero_moments.m / Iyy
        r_dot = aero_moments.n / Izz
        
        # Euler angle rates
        phi_dot = state.p + state.q * np.sin(state.phi) * np.tan(state.theta) + \
                  state.r * np.cos(state.phi) * np.tan(state.theta)
        theta_dot = state.q * np.cos(state.phi) - state.r * np.sin(state.phi)
        psi_dot = (state.q * np.sin(state.phi) + state.r * np.cos(state.phi)) / \
                  np.cos(state.theta)
        
        # Position derivatives (transform body velocity to Earth frame)
        cos_theta = np.cos(state.theta)
        sin_theta = np.sin(state.theta)
        cos_phi = np.cos(state.phi)
        sin_phi = np.sin(state.phi)
        cos_psi = np.cos(state.psi)
        sin_psi = np.sin(state.psi)
        
        x_dot = (cos_theta * cos_psi * state.u + 
                 (sin_phi * sin_theta * cos_psi - cos_phi * sin_psi) * state.v +
                 (cos_phi * sin_theta * cos_psi + sin_phi * sin_psi) * state.w)
        
        y_dot = (cos_theta * sin_psi * state.u +
                 (sin_phi * sin_theta * sin_psi + cos_phi * cos_psi) * state.v +
                 (cos_phi * sin_theta * sin_psi - sin_phi * cos_psi) * state.w)
        
        z_dot = (-sin_theta * state.u +
                 sin_phi * cos_theta * state.v +
                 cos_phi * cos_theta * state.w)
        
        # Mass rate (fuel burn)
        mass_dot = -fuel_flow
        
        # Return derivatives
        return StateVector(
            x=x_dot, y=y_dot, z=z_dot,
            u=u_dot, v=v_dot, w=w_dot,
            phi=phi_dot, theta=theta_dot, psi=psi_dot,
            p=p_dot, q=q_dot, r=r_dot,
            mass=mass_dot
        )
    
    def rk4_step(self,
                 state: StateVector,
                 controls: ControlInputs,
                 dt: float) -> StateVector:
        """
        Integrate state forward one time step using RK4
        
        Args:
            state: Current state
            controls: Control inputs
            dt: Time step (seconds)
            
        Returns:
            Updated state
        """
        # k1 = f(t, x)
        k1 = self.derivatives(state, controls)
        
        # k2 = f(t + dt/2, x + dt*k1/2)
        state_k2 = self._add_states(state, k1, dt / 2.0)
        k2 = self.derivatives(state_k2, controls)
        
        # k3 = f(t + dt/2, x + dt*k2/2)
        state_k3 = self._add_states(state, k2, dt / 2.0)
        k3 = self.derivatives(state_k3, controls)
        
        # k4 = f(t + dt, x + dt*k3)
        state_k4 = self._add_states(state, k3, dt)
        k4 = self.derivatives(state_k4, controls)
        
        # x_next = x + (dt/6) * (k1 + 2*k2 + 2*k3 + k4)
        new_state = StateVector(
            x = state.x + (dt / 6.0) * (k1.x + 2*k2.x + 2*k3.x + k4.x),
            y = state.y + (dt / 6.0) * (k1.y + 2*k2.y + 2*k3.y + k4.y),
            z = state.z + (dt / 6.0) * (k1.z + 2*k2.z + 2*k3.z + k4.z),
            u = state.u + (dt / 6.0) * (k1.u + 2*k2.u + 2*k3.u + k4.u),
            v = state.v + (dt / 6.0) * (k1.v + 2*k2.v + 2*k3.v + k4.v),
            w = state.w + (dt / 6.0) * (k1.w + 2*k2.w + 2*k3.w + k4.w),
            phi = state.phi + (dt / 6.0) * (k1.phi + 2*k2.phi + 2*k3.phi + k4.phi),
            theta = state.theta + (dt / 6.0) * (k1.theta + 2*k2.theta + 2*k3.theta + k4.theta),
            psi = state.psi + (dt / 6.0) * (k1.psi + 2*k2.psi + 2*k3.psi + k4.psi),
            p = state.p + (dt / 6.0) * (k1.p + 2*k2.p + 2*k3.p + k4.p),
            q = state.q + (dt / 6.0) * (k1.q + 2*k2.q + 2*k3.q + k4.q),
            r = state.r + (dt / 6.0) * (k1.r + 2*k2.r + 2*k3.r + k4.r),
            mass = state.mass + (dt / 6.0) * (k1.mass + 2*k2.mass + 2*k3.mass + k4.mass)
        )
        
        return new_state
    
    @staticmethod
    def _add_states(state: StateVector, derivative: StateVector, dt: float) -> StateVector:
        """Helper to add state + derivative*dt"""
        return StateVector(
            x = state.x + derivative.x * dt,
            y = state.y + derivative.y * dt,
            z = state.z + derivative.z * dt,
            u = state.u + derivative.u * dt,
            v = state.v + derivative.v * dt,
            w = state.w + derivative.w * dt,
            phi = state.phi + derivative.phi * dt,
            theta = state.theta + derivative.theta * dt,
            psi = state.psi + derivative.psi * dt,
            p = state.p + derivative.p * dt,
            q = state.q + derivative.q * dt,
            r = state.r + derivative.r * dt,
            mass = state.mass + derivative.mass * dt
        )


def example_usage():
    """Example of using the physics engine"""
    
    # Initialize engine with config file
    engine = PhysicsEngine('gripen_config.json')
    
    # Create initial state (level flight at 5000m, 200 m/s)
    state = StateVector(
        x=0.0, y=0.0, z=-5000.0,  # 5000m altitude
        u=200.0, v=0.0, w=0.0,     # 200 m/s forward
        phi=0.0, theta=0.0, psi=0.0,  # Level
        p=0.0, q=0.0, r=0.0,       # No rotation
        mass=10000.0               # 10000 kg (with fuel)
    )
    
    # Create control inputs
    controls = ControlInputs(
        canard_left=0.0,
        canard_right=0.0,
        elevon_left=0.0,
        elevon_right=0.0,
        rudder=0.0,
        throttle=0.7,
        afterburner=False
    )
    
    # Simulate for 1 second at 400Hz
    dt = 1.0 / 400.0
    for i in range(400):
        state = engine.rk4_step(state, controls, dt)
    
    print(f"After 1 second:")
    print(f"  Altitude: {-state.z:.1f} m")
    print(f"  Speed: {np.sqrt(state.u**2 + state.v**2 + state.w**2):.1f} m/s")
    print(f"  Mass: {state.mass:.1f} kg")


if __name__ == "__main__":
    example_usage()
