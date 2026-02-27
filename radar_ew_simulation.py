"""
Radar and Electronic Warfare Simulation Module
For Gripen Flight Simulator

Implements:
- Radar Range Equation
- AESA multi-target tracking
- Electronic Warfare (EW) jamming
- DRFM deception jamming
- Radar Warning Receiver (RWR)

Author: Gripen Simulator Team
Date: 2026-02-16
Version: 1.0
"""

import numpy as np
from dataclasses import dataclass
from typing import List, Tuple, Optional
from enum import Enum


# Physical constants
SPEED_OF_LIGHT = 299792458.0  # m/s
BOLTZMANN_CONSTANT = 1.380649e-23  # J/K


class RadarMode(Enum):
    """Radar operating modes"""
    SEARCH = "search"
    TRACK = "track"
    TWS = "track_while_scan"
    STT = "single_target_track"


class ThreatType(Enum):
    """RWR threat classification"""
    FIGHTER = "fighter"
    SAM = "surface_to_air_missile"
    AAA = "anti_aircraft_artillery"
    MISSILE = "missile"
    UNKNOWN = "unknown"


@dataclass
class Target:
    """Target information"""
    id: int
    position: np.ndarray  # [x, y, z] in meters
    velocity: np.ndarray  # [vx, vy, vz] in m/s
    rcs: float           # Radar Cross Section in m^2
    aspect_angle: float  # Angle to target in radians


@dataclass
class RadarParameters:
    """Radar system parameters"""
    peak_power_w: float
    antenna_gain_db: float
    wavelength_m: float
    bandwidth_hz: float
    noise_figure_db: float
    pulse_width_s: float
    prf_hz: float  # Pulse Repetition Frequency
    beam_width_deg: float
    scan_rate_deg_s: float
    max_range_km: float
    min_range_km: float


@dataclass
class EWParameters:
    """Electronic Warfare parameters"""
    jamming_power_w: float
    jammer_gain_db: float
    jammer_bandwidth_hz: float
    drfm_capable: bool


@dataclass
class RWRContact:
    """RWR detected emitter"""
    bearing: float        # Degrees from nose
    threat_type: ThreatType
    signal_strength: float  # dB
    prf_hz: float
    frequency_ghz: float


class RadarSystem:
    """Pulse-Doppler / AESA Radar Simulation"""
    
    def __init__(self, params: RadarParameters, is_aesa: bool = False):
        """
        Initialize radar system
        
        Args:
            params: Radar parameters
            is_aesa: True for AESA, False for Pulse-Doppler
        """
        self.params = params
        self.is_aesa = is_aesa
        self.current_mode = RadarMode.SEARCH
        self.tracked_targets: List[Target] = []
        
        # Convert dB to linear
        self.antenna_gain_linear = 10.0 ** (params.antenna_gain_db / 10.0)
        self.noise_figure_linear = 10.0 ** (params.noise_figure_db / 10.0)
        
        # Calculate system noise temperature
        self.system_temp_k = 290.0 * (self.noise_figure_linear - 1.0)
        
        # Calculate minimum detectable signal
        self.calculate_sensitivity()
    
    def calculate_sensitivity(self):
        """Calculate radar sensitivity (minimum detectable signal)"""
        # Thermal noise power
        noise_power = BOLTZMANN_CONSTANT * self.system_temp_k * self.params.bandwidth_hz
        
        # SNR required for detection (typically 13 dB)
        snr_required_db = 13.0
        snr_required_linear = 10.0 ** (snr_required_db / 10.0)
        
        # Minimum detectable signal
        self.min_detectable_signal_w = noise_power * snr_required_linear
    
    def calculate_detection_range(self, rcs: float) -> float:
        """
        Calculate maximum detection range for given RCS
        
        Args:
            rcs: Target Radar Cross Section (m^2)
            
        Returns:
            Maximum detection range (m)
        """
        # Radar Range Equation:
        # P_r = (P_t * G^2 * lambda^2 * sigma) / ((4*pi)^3 * R^4)
        
        # Solve for R:
        # R = ((P_t * G^2 * lambda^2 * sigma) / ((4*pi)^3 * P_r))^(1/4)
        
        numerator = (self.params.peak_power_w * 
                    self.antenna_gain_linear**2 * 
                    self.params.wavelength_m**2 * 
                    rcs)
        
        denominator = ((4.0 * np.pi)**3 * self.min_detectable_signal_w)
        
        range_m = (numerator / denominator) ** 0.25
        
        # Apply atmospheric attenuation (simplified)
        # Real model would use detailed atmospheric absorption
        attenuation_factor = 0.95  # 5% loss
        range_m *= attenuation_factor
        
        return range_m
    
    def detect_targets(self, 
                      targets: List[Target],
                      own_position: np.ndarray) -> List[Target]:
        """
        Determine which targets are detected
        
        Args:
            targets: List of potential targets
            own_position: Own aircraft position [x, y, z]
            
        Returns:
            List of detected targets
        """
        detected = []
        
        for target in targets:
            # Calculate range to target
            range_vector = target.position - own_position
            range_m = np.linalg.norm(range_vector)
            
            # Check if in radar FOV
            azimuth = np.arctan2(range_vector[1], range_vector[0])
            elevation = np.arctan2(range_vector[2], 
                                  np.sqrt(range_vector[0]**2 + range_vector[1]**2))
            
            # Simplified FOV check (±60° azimuth, ±45° elevation)
            if abs(azimuth) > np.radians(60) or abs(elevation) > np.radians(45):
                continue
            
            # Calculate effective RCS (aspect angle dependent)
            effective_rcs = self.calculate_effective_rcs(target)
            
            # Calculate detection range for this RCS
            max_detect_range = self.calculate_detection_range(effective_rcs)
            
            # Check if detected
            if range_m <= max_detect_range and range_m >= (self.params.min_range_km * 1000):
                # Add detection probability (not always 100%)
                detection_prob = self.calculate_detection_probability(
                    range_m, max_detect_range)
                
                if np.random.random() < detection_prob:
                    detected.append(target)
        
        return detected
    
    def calculate_effective_rcs(self, target: Target) -> float:
        """
        Calculate effective RCS based on aspect angle
        
        Args:
            target: Target information
            
        Returns:
            Effective RCS (m^2)
        """
        # RCS varies significantly with aspect angle
        # Front/rear aspect typically lower than beam aspect
        
        # Simplified model: cosine variation
        aspect_factor = 0.3 + 0.7 * np.cos(target.aspect_angle)**2
        
        return target.rcs * aspect_factor
    
    def calculate_detection_probability(self, 
                                       actual_range: float,
                                       max_range: float) -> float:
        """
        Calculate probability of detection
        
        Args:
            actual_range: Actual range to target (m)
            max_range: Maximum detection range (m)
            
        Returns:
            Detection probability [0, 1]
        """
        # Simplified model: probability decreases with range
        range_ratio = actual_range / max_range
        
        if range_ratio > 1.0:
            return 0.0
        
        # Sigmoid-like curve
        prob = 1.0 / (1.0 + np.exp(10.0 * (range_ratio - 0.8)))
        
        return np.clip(prob, 0.0, 1.0)
    
    def track_targets(self, targets: List[Target], dt: float):
        """
        Update target tracks
        
        Args:
            targets: Currently detected targets
            dt: Time step (seconds)
        """
        if self.is_aesa:
            # AESA can track multiple targets simultaneously
            self.tracked_targets = targets[:20]  # Max 20 tracks
        else:
            # Pulse-Doppler limited to fewer simultaneous tracks
            self.tracked_targets = targets[:10]  # Max 10 tracks
    
    def get_track_quality(self, target: Target) -> float:
        """
        Get track quality metric [0, 1]
        
        Args:
            target: Tracked target
            
        Returns:
            Track quality (1.0 = perfect)
        """
        # Simplified: based on range and time on track
        # Real implementation would use Kalman filter covariance
        return 0.85  # Placeholder


class ElectronicWarfare:
    """Electronic Warfare System"""
    
    def __init__(self, params: EWParameters):
        """
        Initialize EW system
        
        Args:
            params: EW parameters
        """
        self.params = params
        self.jammer_gain_linear = 10.0 ** (params.jammer_gain_db / 10.0)
    
    def calculate_burn_through_range(self,
                                     radar_power_w: float,
                                     radar_gain_linear: float,
                                     target_rcs: float,
                                     radar_bandwidth_hz: float) -> float:
        """
        Calculate burn-through range for noise jamming
        
        Args:
            radar_power_w: Enemy radar peak power
            radar_gain_linear: Enemy radar antenna gain (linear)
            target_rcs: Our RCS
            radar_bandwidth_hz: Enemy radar bandwidth
            
        Returns:
            Burn-through range (m) - range at which radar can see through jamming
        """
        # Burn-through range equation:
        # R_bt = sqrt((P_t * G * sigma) / (P_j * G_j * (B_r / B_j)))
        
        bandwidth_ratio = radar_bandwidth_hz / self.params.jammer_bandwidth_hz
        
        numerator = radar_power_w * radar_gain_linear * target_rcs
        denominator = (self.params.jamming_power_w * 
                      self.jammer_gain_linear * 
                      bandwidth_ratio)
        
        if denominator <= 0:
            return 0.0
        
        burn_through_range = np.sqrt(numerator / denominator)
        
        return burn_through_range
    
    def generate_deception_signal(self,
                                  incoming_pulse_time: float,
                                  delay_s: float = None) -> Tuple[float, float]:
        """
        Generate DRFM deception signal (range/velocity gate steal)
        
        Args:
            incoming_pulse_time: Time of incoming radar pulse
            delay_s: Optional time delay (None = auto-calculate)
            
        Returns:
            Tuple of (retransmit_time, frequency_shift_hz)
        """
        if not self.params.drfm_capable:
            return None, None
        
        # Range gate steal: add time delay to appear farther away
        if delay_s is None:
            # Create ~1km range offset
            delay_s = 2000.0 / SPEED_OF_LIGHT  # Two-way travel time
        
        retransmit_time = incoming_pulse_time + delay_s
        
        # Velocity gate steal: add frequency shift
        # Simulate 100 m/s closure rate difference
        doppler_shift = 200.0  # Hz (simplified)
        
        return retransmit_time, doppler_shift
    
    def assess_jamming_effectiveness(self,
                                    threat_range_m: float,
                                    threat_radar_power_w: float,
                                    threat_radar_gain_linear: float,
                                    own_rcs: float) -> float:
        """
        Assess effectiveness of jamming against a threat
        
        Args:
            threat_range_m: Range to threat radar
            threat_radar_power_w: Threat radar power
            threat_radar_gain_linear: Threat radar gain
            own_rcs: Own aircraft RCS
            
        Returns:
            Effectiveness metric [0, 1] (1 = completely effective)
        """
        # Calculate burn-through range
        burn_through = self.calculate_burn_through_range(
            threat_radar_power_w,
            threat_radar_gain_linear,
            own_rcs,
            50e6  # Assume 50 MHz radar bandwidth
        )
        
        if threat_range_m < burn_through:
            # Inside burn-through range - jamming ineffective
            effectiveness = 0.0
        else:
            # Outside burn-through range - calculate effectiveness
            ratio = burn_through / threat_range_m
            effectiveness = 1.0 - ratio
        
        return np.clip(effectiveness, 0.0, 1.0)


class RadarWarningReceiver:
    """Radar Warning Receiver (RWR) System"""
    
    def __init__(self):
        """Initialize RWR system"""
        self.threat_library = self._load_threat_library()
        self.contacts: List[RWRContact] = []
    
    def _load_threat_library(self) -> dict:
        """Load threat emitter library"""
        # Simplified threat library
        # Real system would have extensive database
        return {
            'fighter_radar': {
                'prf_range': (1000, 5000),
                'frequency_range': (8, 12),  # X-band GHz
                'threat_type': ThreatType.FIGHTER
            },
            'sam_radar': {
                'prf_range': (100, 1000),
                'frequency_range': (2, 4),  # S-band GHz
                'threat_type': ThreatType.SAM
            },
            'missile_seeker': {
                'prf_range': (5000, 20000),
                'frequency_range': (8, 12),  # X-band GHz
                'threat_type': ThreatType.MISSILE
            }
        }
    
    def detect_emissions(self,
                        emitter_positions: List[np.ndarray],
                        emitter_powers: List[float],
                        emitter_frequencies: List[float],
                        emitter_prfs: List[float],
                        own_position: np.ndarray) -> List[RWRContact]:
        """
        Detect radar emissions
        
        Args:
            emitter_positions: List of emitter positions
            emitter_powers: List of emitter powers (W)
            emitter_frequencies: List of frequencies (GHz)
            emitter_prfs: List of PRFs (Hz)
            own_position: Own aircraft position
            
        Returns:
            List of RWR contacts
        """
        contacts = []
        
        for i, pos in enumerate(emitter_positions):
            # Calculate bearing to emitter
            range_vector = pos - own_position
            bearing_rad = np.arctan2(range_vector[1], range_vector[0])
            bearing_deg = np.degrees(bearing_rad)
            
            # Calculate signal strength (simplified)
            range_m = np.linalg.norm(range_vector)
            signal_strength = self._calculate_signal_strength(
                emitter_powers[i], range_m)
            
            # Classify threat
            threat_type = self._classify_threat(
                emitter_prfs[i], emitter_frequencies[i])
            
            contact = RWRContact(
                bearing=bearing_deg,
                threat_type=threat_type,
                signal_strength=signal_strength,
                prf_hz=emitter_prfs[i],
                frequency_ghz=emitter_frequencies[i]
            )
            
            contacts.append(contact)
        
        self.contacts = contacts
        return contacts
    
    def _calculate_signal_strength(self, power_w: float, range_m: float) -> float:
        """Calculate received signal strength in dB"""
        # Simplified free-space path loss
        path_loss_db = 20.0 * np.log10(range_m) + 20.0 * np.log10(10e9) - 147.55
        signal_db = 10.0 * np.log10(power_w) - path_loss_db
        return signal_db
    
    def _classify_threat(self, prf: float, frequency: float) -> ThreatType:
        """Classify threat based on emission characteristics"""
        # Check against threat library
        for threat_name, characteristics in self.threat_library.items():
            prf_match = (characteristics['prf_range'][0] <= prf <= 
                        characteristics['prf_range'][1])
            freq_match = (characteristics['frequency_range'][0] <= frequency <= 
                         characteristics['frequency_range'][1])
            
            if prf_match and freq_match:
                return characteristics['threat_type']
        
        return ThreatType.UNKNOWN
    
    def get_highest_priority_threat(self) -> Optional[RWRContact]:
        """Get highest priority threat for defensive response"""
        if not self.contacts:
            return None
        
        # Priority: Missile > SAM > Fighter > Unknown
        priority_map = {
            ThreatType.MISSILE: 4,
            ThreatType.SAM: 3,
            ThreatType.FIGHTER: 2,
            ThreatType.UNKNOWN: 1
        }
        
        sorted_contacts = sorted(
            self.contacts,
            key=lambda c: (priority_map[c.threat_type], c.signal_strength),
            reverse=True
        )
        
        return sorted_contacts[0] if sorted_contacts else None


def example_usage():
    """Example of radar and EW system usage"""
    
    # Create radar system (AESA)
    radar_params = RadarParameters(
        peak_power_w=15000.0,
        antenna_gain_db=42.0,
        wavelength_m=0.03,  # 10 GHz
        bandwidth_hz=50e6,
        noise_figure_db=3.0,
        pulse_width_s=1e-6,
        prf_hz=10000,
        beam_width_deg=3.0,
        scan_rate_deg_s=120.0,
        max_range_km=200.0,
        min_range_km=0.3
    )
    
    radar = RadarSystem(radar_params, is_aesa=True)
    
    # Create EW system
    ew_params = EWParameters(
        jamming_power_w=5000.0,
        jammer_gain_db=10.0,
        jammer_bandwidth_hz=500e6,
        drfm_capable=True
    )
    
    ew = ElectronicWarfare(ew_params)
    
    # Create RWR
    rwr = RadarWarningReceiver()
    
    # Example target
    target = Target(
        id=1,
        position=np.array([50000, 10000, 5000]),  # 50km range
        velocity=np.array([-300, 0, 0]),
        rcs=5.0,  # 5 m^2
        aspect_angle=0.0  # Head-on
    )
    
    own_position = np.array([0, 0, 5000])
    
    # Detect target
    detected = radar.detect_targets([target], own_position)
    print(f"Targets detected: {len(detected)}")
    
    if detected:
        max_range = radar.calculate_detection_range(target.rcs)
        print(f"Maximum detection range: {max_range/1000:.1f} km")
    
    # EW assessment
    threat_range = 60000  # 60 km
    effectiveness = ew.assess_jamming_effectiveness(
        threat_range, 10000.0, 100.0, 2.0)
    print(f"Jamming effectiveness: {effectiveness*100:.1f}%")
    
    # RWR detection
    emitters = [np.array([60000, 20000, 0])]
    powers = [10000.0]
    frequencies = [10.0]
    prfs = [3000.0]
    
    rwr_contacts = rwr.detect_emissions(
        emitters, powers, frequencies, prfs, own_position)
    print(f"RWR contacts: {len(rwr_contacts)}")
    
    if rwr_contacts:
        priority_threat = rwr.get_highest_priority_threat()
        print(f"Priority threat: {priority_threat.threat_type.value} at {priority_threat.bearing:.1f}°")


if __name__ == "__main__":
    example_usage()
