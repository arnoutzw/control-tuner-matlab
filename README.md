# Control Tuner MATLAB App

A comprehensive control system design and analysis tool with real-time 3D visualization, supporting both SISO (Single-Input Single-Output) and MIMO (Multi-Input Multi-Output) systems.

## Overview

The Control Tuner App provides an interactive environment for:
- Designing and tuning PID controllers
- Analyzing frequency and time domain responses
- Visualizing system behavior with real-time 3D animations
- Testing reference tracking trajectories
- Simulating physical systems (mass-spring-damper, electrical circuits, tiltable platforms)

## Features

### 🎛️ Dual Mode Operation

#### SISO Mode
Single-input single-output control system design with:
- **Plant Models:**
  - Mass-Spring-Damper (mechanical systems)
  - RL Circuit (electrical systems)
  - RLC Circuit (electrical systems)
  - Generic transfer function (custom systems)
  - 1st and 2nd order support

- **PID Controller:**
  - Proportional gain (Kp)
  - Integral frequency (fi)
  - Derivative frequency (fd)
  - Derivative filter time constant (Tf)
  - Enable/disable toggle

- **Filters (5 stages):**
  - Lead compensator
  - Lag compensator
  - Notch filter
  - All filters disabled by default
  - Cascade configuration

- **Signal Generators:**
  - Step, Ramp, Sine, Square, Sawtooth
  - Configurable amplitude, frequency, delay
  - Duty cycle (Square wave only)
  - Initial conditions (x₀)
  - No DC offset (signals centered at zero)

- **Visualization:**
  - Bode magnitude and phase plots
  - Time domain response
  - Mass-spring-damper animation
  - Stability metrics (gain margin, phase margin, crossover frequencies)

#### MIMO Mode (3-DoF Tiltable Platform)
Three decoupled SISO systems representing a tiltable disc on springs:

- **Channels:**
  - **Z**: Vertical position (meters)
  - **Rx**: Tilt around X-axis (degrees)
  - **Ry**: Tilt around Y-axis (degrees)

- **Plant Parameters (per channel):**
  - Mass/Inertia (kg or kg·m²)
  - Damping coefficient
  - Spring stiffness
  - Default: Z(m=1, c=1, k=10), Rx(I=0.08, c=0.2, k=2), Ry(I=0.05, c=0.2, k=2)

- **PID Controllers:**
  - Independent PID for each channel
  - Default Kp = 10 for all channels
  - Configurable fi, fd, Tf per channel

- **Signal Generators:**
  - 3 independent generators (one per channel)
  - Same signal types as SISO mode
  - No DC offset

### 📊 Visualization & Analysis

#### Bode Plots
- Magnitude and phase plots
- Linked x-axes (synchronized zoom/pan)
- **Zoom to Fit** button - resets to [0.01 Hz, Nyquist frequency]
- Color-coded channels for MIMO:
  - Z: Amber/Orange
  - Rx: Blue
  - Ry: Green
- Stability markers (crossover frequencies, margins)

#### 3D Platform Visualization (MIMO)
- **Disc Rendering:**
  - Closed cylindrical disc with shiny top surface
  - Opaque with metallic appearance
  - Specular highlights and lighting effects

- **Realistic Springs:**
  - 4 tubular metallic springs at corners
  - 8 fixed coils with variable pitch
  - Realistic compression/extension physics
  - Springs compress/extend based on disc position

- **Coordinate System:**
  - RGB axes at disc center (X=Red, Y=Green, Z=Blue)
  - 0.3m arrow length
  - Rotates with disc to show orientation

- **Live Position Display:**
  - Real-time Rx, Ry, Z values
  - Angles in degrees (± format)
  - Z position in meters (4 decimal places)
  - Top-left corner overlay

- **Animation Controls:**
  - Play/Pause button
  - Speed control: 0.25×, 0.5×, 1×, 2×, 4×
  - Magnification factor (0.1× to 100×) for visualizing small tilts

### 🎯 Reference Tracking (MIMO)

Pre-programmed trajectory patterns for testing closed-loop performance:

#### Path Types

**1. Circular Tilt**
- Constant tilt angle rotating around Z-axis
- Rx(t) = A·cos(2πft)
- Ry(t) = A·sin(2πft)
- Z(t) = 0

**2. Figure-8**
- Lissajous figure-8 pattern
- Rx(t) = A·sin(2πft)
- Ry(t) = A·sin(4πft)
- Z(t) = 0

**3. Spiral Up**
- Circular tilt with linear vertical rise
- Rx(t) = A·cos(2πft)
- Ry(t) = A·sin(2πft)
- Z(t) = zRate·t
- Configurable Z Rate (m/s), default: 0.05 m/s

**4. Cone Trace**
- Circular tilt with sinusoidal vertical oscillation
- Rx(t) = A·cos(2πft)
- Ry(t) = A·sin(2πft)
- Z(t) = 0.1·sin(2πft)

#### Path Parameters
- **Tilt Angle**: 0-90° (default: 25°)
- **Frequency**: 0.001-10 Hz (default: 0.3 Hz)
- **Duration**: User-defined (default: 10 s)
- **Z Rate**: 0-1 m/s for Spiral Up (default: 0.05 m/s)

#### Execution
- Automatically enables all PID controllers
- Updates signal generators for each channel
- Displays 3D reference path preview
- Switches to 3D View for visualization
- Paths execute with user-specified duration

### 📥 Data Playback (MIMO)

Load and visualize custom trajectory data from MATLAB workspace:

- **Input Format:** MATLAB timeseries objects
  - `ts_rx` - Rx tilt data (degrees)
  - `ts_ry` - Ry tilt data (degrees)
  - `ts_z` - Z position data (meters)

- **Requirements:**
  - Each timeseries must have `.Time` and `.Data` properties
  - Data must be 1D vectors (singleton dimensions auto-removed)
  - All three timeseries required

- **Features:**
  - Preview plot shows all 3 channels
  - Z data scaled ×10 for visibility
  - Duration and sample count displayed
  - Play button animates loaded trajectory
  - Magnification applies to loaded data

- **Example:**
  ```matlab
  % See example_playback.m for sample code
  t = 0:0.01:10;
  ts_rx = timeseries(5*cos(2*pi*0.5*t), t, 'Name', 'Rx_Tilt');
  ts_ry = timeseries(5*sin(2*pi*0.5*t), t, 'Name', 'Ry_Tilt');
  ts_z = timeseries(0.1*sin(2*pi*0.2*t), t, 'Name', 'Z_Position');
  ```

### ⚙️ Simulation Settings

#### Sample Time (Ts)
- Replaces separate f_min/f_max controls
- **Default**: 0.00025 s (250 μs)
- **Range**: 1 μs to 1 s
- **Nyquist Frequency**: fmax = 1/(2×Ts)
  - Default: 2000 Hz
- **f_min**: Fixed at 0.01 Hz
- Auto-updates Bode plot frequency range

#### Time Domain
- **T_end**: Simulation duration (default: 10 s)
- **Sample points**: 2000 points
- **Frequency points**: 600 log-spaced points

### 🎨 Theme Support

- Light/Dark mode toggle
- Synchronized across all UI elements
- Preserves color coding for channels
- Updates plot backgrounds and text colors

### 🎮 Controls & Interface

#### Layout
- **Sidebar (320px)**: Settings and parameters
  - Tabbed interface (Sim, Plant/PID, Filters/Reference)
  - Compact numeric input fields
  - Section labels for organization

- **Plot Area**: Visualization and results
  - Tabbed plots (Bode, 3D View, Time Domain, etc.)
  - Full-screen plot rendering
  - Interactive zoom/pan with linked axes

#### Keyboard Shortcuts
- Standard MATLAB figure interactions
- Mouse wheel zoom
- Click-drag pan

## Technical Details

### System Architecture
- **Plant Models**: Transfer function representation
- **Controllers**: PID in series configuration
- **Filters**: Cascade filter chain
- **Simulation**: Custom state-space solver
- **Visualization**: Real-time graphics with rotation matrices

### 3D Graphics
- **Rendering**: Patch/surface objects with lighting
- **Materials**: Phong shading with specular highlights
- **Coordinate Transforms**: 3D rotation matrices (Rx, Ry)
- **Animation**: Timer-based (25 Hz refresh rate)
- **Spring Physics**: Helical geometry with tubular cross-section

### MIMO System Decoupling
- Three independent SISO loops
- No cross-coupling between channels
- Parallel simulation and visualization
- Overlaid Bode plots with color coding

## Default Parameters

### SISO
- Plant: Mass-Spring-Damper (m=1, c=1, k=10)
- PID: Disabled by default
- Filters: All disabled
- Sample Time: 0.00025 s

### MIMO
- Plant:
  - Z: m=1 kg, c=1 Ns/m, k=10 N/m
  - Rx: I=0.08 kg·m², c=0.2 N·m·s/rad, k=2 N·m/rad
  - Ry: I=0.05 kg·m², c=0.2 N·m·s/rad, k=2 N·m/rad
- PID: Kp=10 for all channels
- Sample Time: 0.00025 s
- Reference: Circular Tilt, 25°, 0.3 Hz, 10 s

## File Structure

```
ControlTunerApp.m          Main application file (~2500 lines)
example_playback.m         Example timeseries data generator
README.md                  This file
```

## Usage

### Launching the App
```matlab
app = ControlTunerApp();
```

### Basic Workflow

#### SISO Mode
1. Select plant model and parameters
2. Configure PID gains
3. Add filters if needed
4. Choose signal type and parameters
5. View Bode plot and time response
6. Tune until desired performance achieved

#### MIMO Mode
1. Switch to MIMO tab
2. Adjust plant parameters for each channel
3. Configure PID controllers (default Kp=10 works well)
4. Test with signal generators or reference tracking
5. View 3D animation and verify behavior
6. Use magnification for small tilt angles

#### Reference Tracking
1. Go to MIMO > Reference Tracking tab
2. Select path type
3. Set angle, frequency, duration
4. For Spiral Up: set Z rate
5. Click "Execute Path"
6. Watch 3D animation and monitor position display

#### Data Playback
1. Create timeseries objects in MATLAB workspace
2. Go to MIMO > Data Playback tab
3. Click "Load Workspace Data..."
4. Select ts_rx, ts_ry, ts_z
5. Preview data in plot
6. Click "Play Loaded Data"

## Tips & Tricks

### Performance Tuning
- Start with Kp=10, fi=0.08 Hz, fd=0.8 Hz
- Increase Kp for faster response (watch for overshoot)
- Decrease fi for less steady-state error
- Increase fd for more damping

### Visualization
- Use magnification (10×-100×) for small tilts (<1°)
- Adjust animation speed for better observation
- "Zoom to Fit" resets Bode plot after manual zoom

### Stability
- Monitor gain and phase margins in Bode plot
- GM > 6 dB and PM > 30° for robust stability
- Red stability indicators mean unstable system

### Signal Selection
- **Step**: Test transient response
- **Sine**: Test frequency response at specific frequency
- **Square**: Test rise/fall behavior
- **Ramp**: Test tracking capability
- **Sawtooth**: Test periodic tracking

## Known Limitations

- MIMO channels are decoupled (no cross-coupling simulation)
- Spring rendering may slow down on older graphics hardware
- Maximum 5 filters in SISO mode
- Animation speed limited by graphics performance

## Requirements

- MATLAB R2020b or newer
- No additional toolboxes required
- Graphics hardware acceleration recommended for smooth 3D rendering

## Version History

- **v1.0**: Initial SISO implementation
- **v2.0**: Added MIMO mode with 3-DoF platform
- **v2.1**: Added reference tracking paths
- **v2.2**: Added data playback functionality
- **v2.3**: Added realistic spring rendering
- **v2.4**: Added coordinate system vectors and position display
- **v2.5**: Replaced f_min/f_max with sample time, added zoom to fit

## License

All rights reserved.

## Author

Arnout Zwartbol
Development assisted by Claude (Anthropic)

## Acknowledgments

- Built with MATLAB App Designer
- 3D graphics inspired by physical control systems
- PID tuning methods based on classical control theory
