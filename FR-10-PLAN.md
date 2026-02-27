# FR-10: Data Recording and Replay — Implementation Plan

**Document:** FR-10-PLAN.md
**Requirement Reference:** PRD_Gripen_Flight_Simulator.md §2.1 FR-10
**Date:** 2026-02-17
**Verified Against:** All source documents read
**Status:** Draft — Awaiting Approval
**Classification:** Unclassified
**Language:** Python 3.8+
**Primary Target File:** `data_recorder.py` (new file)
**Dependencies:** All FRs (FR-1 through FR-9) — records all subsystem states

---

## 1. Requirement Summary

FR-10 requires comprehensive flight data recording at high frequency with replay capability and multiple export formats for analysis.

| Sub-Req | Description | Priority |
|---------|-------------|----------|
| FR-10.1 | Record all flight parameters at minimum 60Hz | Medium |
| FR-10.2 | Support flight replay functionality | Medium |
| FR-10.3 | Export data in standard formats (CSV, HDF5) | Medium |
| FR-10.4 | Provide telemetry streaming capability | Medium |
| FR-10.5 | Support "black box" recorder mode | Medium |

---

## 2. Current State Assessment

**No data recording exists.** All subsystems produce ephemeral state — no persistence.

### Gap Analysis

| Sub-Req | Gap |
|---------|-----|
| FR-10.1 | No `DataRecorder` class, no frame buffer, no disk writer |
| FR-10.2 | No replay engine, no state restoration mechanism |
| FR-10.3 | No CSV/HDF5 exporter |
| FR-10.4 | No network streaming (UDP/TCP telemetry) |
| FR-10.5 | No crash-protected storage, no circular buffer |

---

## 3. Implementation Plan

### Task 1 — FR-10.1: High-Frequency Data Recording

**Objective:** Capture all subsystem states at ≥60 Hz and write to disk with minimal performance impact.

#### Data Frame Structure

```python
@dataclass
class DataFrame:
    """Single timestamped snapshot of all simulator state."""
    timestamp_s: float
    frame_number: int
    
    # FR-1: Physics
    position_ned_m: np.ndarray  # [N, E, D]
    velocity_ned_m_s: np.ndarray
    euler_angles_rad: np.ndarray  # [roll, pitch, yaw]
    angular_rates_rad_s: np.ndarray
    alpha_deg: float
    beta_deg: float
    airspeed_m_s: float
    altitude_msl_m: float
    mach: float
    
    # FR-2: FCS
    fcs_mode: str
    control_surfaces_deg: Dict[str, float]
    pilot_inputs: Dict[str, float]
    
    # FR-3: Propulsion
    thrust_n: float
    fuel_remaining_kg: float
    n1_percent: float
    
    # FR-5: Sensors
    radar_contacts: int
    irst_contacts: int
    
    # FR-6: EW
    rwr_contacts: int
    jamming_active: bool
    
    # FR-7: Landing
    wow_active: bool
    alpha_command_active: bool
    
    # FR-9: Weapons
    weapons_loaded: Dict[int, str]
    
    # Configuration
    variant_id: str
    config_hash: str
```

#### Recording Strategy

**Circular buffer** for black-box mode:
- Fixed size (e.g., last 60 seconds at 60 Hz = 3600 frames)
- Overwrites oldest when full
- Critical for crash analysis (last moments preserved)

**Continuous recording** for mission replay:
- Append-only file
- Periodic flush (every 300 frames / 5 sec)
- Frame index for fast seeking

#### DataRecorder Class

```python
class DataRecorder:
    def __init__(self, config: RecorderConfig):
        self.buffer = CircularBuffer(max_size=3600)  # 60 sec @ 60 Hz
        self.file_writer = HDF5Writer(filename=config.output_file)
        self.frame_counter = 0
        self.recording_active = False
    
    def record_frame(self, frame: DataFrame) -> None:
        """Record one data frame."""
        self.buffer.append(frame)
        if self.recording_active:
            self.file_writer.write(frame)
        self.frame_counter += 1
    
    def start_recording(self) -> None:
        """Start continuous recording to disk."""
        self.recording_active = True
    
    def stop_recording(self) -> None:
        """Stop recording, flush buffer."""
        self.recording_active = False
        self.file_writer.flush()
    
    def export_csv(self, output_path: str) -> None:
        """Export recorded data to CSV."""
        # Flatten DataFrames to tabular format
    
    def export_hdf5(self, output_path: str) -> None:
        """Export to HDF5 (already the internal format)."""
        # Copy file
```

---

### Task 2 — FR-10.2: Flight Replay

**Objective:** Load recorded flight data and reconstruct simulation state at any point in time for analysis or re-viewing.

#### Replay Engine

```python
class ReplayEngine:
    def __init__(self, recording_file: str):
        self.reader = HDF5Reader(recording_file)
        self.frames = self.reader.load_all_frames()
        self.current_index = 0
        self.playback_speed = 1.0  # 1.0 = real-time
    
    def seek_to_time(self, timestamp_s: float) -> None:
        """Jump to specific timestamp in recording."""
        self.current_index = self._find_frame_index(timestamp_s)
    
    def get_next_frame(self) -> Optional[DataFrame]:
        """Get next frame in replay sequence."""
        if self.current_index < len(self.frames):
            frame = self.frames[self.current_index]
            self.current_index += 1
            return frame
        return None
    
    def set_playback_speed(self, speed: float) -> None:
        """Set replay speed (0.1 = slow-mo, 2.0 = 2x speed)."""
        self.playback_speed = speed
```

#### Integration with Simulator

Replay mode disables pilot inputs and physics integration. Instead:
1. `ReplayEngine.get_next_frame()` provides state
2. Display layer renders state as-is
3. Sensors and weapons frozen (not re-simulated)

This is **playback**, not **re-simulation**. For deterministic re-simulation (replay pilot
inputs with different config), use `ReplayEngine.get_pilot_inputs()` + normal sim loop.

---

### Task 3 — FR-10.3: Export Formats

**Objective:** Support CSV and HDF5 export for MATLAB, Python pandas, and other analysis tools.

#### CSV Export

Flattened tabular format:

```csv
timestamp_s,frame_number,position_n_m,position_e_m,position_d_m,alpha_deg,airspeed_m_s,...
0.0,0,0.0,0.0,5000.0,0.0,100.0,...
0.0167,1,0.0,0.0,5000.0,0.1,100.2,...
```

- One row per frame
- All numeric fields
- Complex fields (arrays) expanded to multiple columns
- Easy to load in Excel, MATLAB, pandas

#### HDF5 Export

Hierarchical format:

```
/metadata
    /variant_id
    /recording_date
    /duration_s
/physics
    /position_ned (N×3 array)
    /velocity_ned (N×3 array)
    /euler_angles (N×3 array)
/fcs
    /mode (N-length string array)
    /control_surfaces (N×M array)
```

- Efficient storage (compressed)
- Fast random access
- Preserves array structure
- Standard format for scientific computing

---

### Task 4 — FR-10.4: Telemetry Streaming

**Objective:** Stream live flight data over network for real-time monitoring / external visualization.

#### UDP Telemetry

Lightweight protocol for low-latency streaming:

```python
class TelemetryStreamer:
    def __init__(self, host: str, port: int):
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.dest = (host, port)
    
    def send_frame(self, frame: DataFrame) -> None:
        """Send frame as UDP packet."""
        packet = self._serialize(frame)  # MessagePack or JSON
        self.socket.sendto(packet, self.dest)
```

**Use cases:**
- External HUD display on second monitor
- Instructor station for training
- Remote debugging during development
- Integration with motion platforms

---

### Task 5 — FR-10.5: Black Box Recorder Mode

**Objective:** Crash-protected recording that preserves last N seconds of flight even if simulator crashes.

#### Crash Protection Strategy

1. **Circular buffer in RAM** — last 60 seconds always available
2. **Periodic checkpoint to disk** — every 5 seconds, write buffer to crash file
3. **On clean shutdown** — convert crash file to permanent recording
4. **On crash** — crash file contains last 60 seconds before failure

```python
class BlackBoxRecorder(DataRecorder):
    def __init__(self, config: RecorderConfig):
        super().__init__(config)
        self.crash_file = Path(config.crash_file_path)
        self._start_checkpoint_thread()
    
    def _checkpoint(self) -> None:
        """Periodic flush to crash-protected file."""
        while self.recording_active:
            self.crash_file.write_bytes(pickle.dumps(self.buffer))
            time.sleep(5.0)
    
    def recover_from_crash(self) -> Optional[List[DataFrame]]:
        """Load crash file if exists."""
        if self.crash_file.exists():
            return pickle.loads(self.crash_file.read_bytes())
        return None
```

---

## 4. File Change Summary

| File | Change Type | Scope |
|------|-------------|-------|
| `data_recorder.py` | **Create (new)** | Complete FR-10 — all 5 tasks |
| `gripen_config.json` | Add | Recording config block |

---

## 5. Test Cases

| Test ID | FR Sub-Req | Description | Pass Criterion |
|---------|------------|-------------|----------------|
| T10-1a | FR-10.1 | Recording at 60 Hz | 60 frames recorded per second |
| T10-1b | FR-10.1 | Circular buffer wraps | Buffer size = 3600, frame 3601 overwrites frame 1 |
| T10-2a | FR-10.2 | Replay loads file | `ReplayEngine` loads all frames without error |
| T10-2b | FR-10.2 | Seek to timestamp | `seek_to_time(30.0)` positions at frame ~1800 |
| T10-3a | FR-10.3 | CSV export | CSV file readable by pandas |
| T10-3b | FR-10.3 | HDF5 export | HDF5 file readable by h5py |
| T10-4a | FR-10.4 | UDP streaming | Packets received on remote host |
| T10-5a | FR-10.5 | Crash recovery | `recover_from_crash()` returns last 60 sec of data |

---

## 6. New Config Keys

```json
"data_recording": {
    "enabled": true,
    "recording_rate_hz": 60,
    "output_directory": "./recordings",
    "black_box_duration_s": 60.0,
    "crash_file_path": "./crash.dat",
    "telemetry_enabled": false,
    "telemetry_host": "127.0.0.1",
    "telemetry_port": 5555
}
```

---

## 7. Definition of Done

- [ ] `data_recorder.py` created with all tasks
- [ ] Recording at ≥60 Hz with <1% performance impact
- [ ] Replay engine can load and seek through recordings
- [ ] CSV and HDF5 export functional
- [ ] UDP telemetry streaming operational
- [ ] Black box mode preserves last 60 seconds on crash
- [ ] All test cases pass

---

## 8. Out of Scope

- Video recording (screen capture)
- Audio commentary / voice recording
- Network synchronization for multi-player
- Database storage (SQL)
- Cloud upload / storage
- Automatic crash reporting
- Real-time visualization dashboard (separate tool)

---

## 9. Approval

| Role | Name | Date | Decision |
|------|------|------|----------|
| Technical Lead | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |
| Project Manager | [Pending] | [Pending] | ☐ Approved / ☐ Changes Required |

---

*End of FR-10-PLAN.md*
