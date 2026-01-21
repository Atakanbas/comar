# DDS Bridge Setup for Wheel Encoders

## Overview
This guide explains how to bridge the `wheel_encoders` topic from PX4 to ROS 2 using the Micro-XRCE-DDS Agent.

## What's Been Added

### 1. DDS Topics Configuration
**File**: `src/enelsis_px4_bridge/config/dds_topics.yaml`

Configures topic bridging:
- **PX4 → ROS 2**: `wheel_encoders`, `vehicle_imu`, `vehicle_status`
- **ROS 2 → PX4**: `obstacle_distance` (for Lidar)

### 2. Wheel Encoders Monitor Node
**File**: `src/enelsis_px4_bridge/enelsis_px4_bridge/wheel_encoders_monitor.py`

A simple ROS 2 node to monitor encoder data:
- Front steering angle (degrees)
- Rear wheel speed (m/s) and distance (m)

## Setup Instructions

### Step 1: Build the Package
```bash
cd ~/px4_lidar_slam_ws
colcon build --packages-select enelsis_px4_bridge
source install/setup.bash
```

### Step 2: Start Micro-XRCE-DDS Agent with Configuration

**Option A: Using the config file directly**
```bash
cd ~/px4_lidar_slam_ws/src/enelsis_px4_bridge/config
MicroXRCEAgent udp4 -p 8888 -r dds_topics.yaml
```

**Option B: Using installed config**
```bash
# After colcon build, the config is installed to:
cd ~/px4_lidar_slam_ws/install/enelsis_px4_bridge/share/enelsis_px4_bridge/config
MicroXRCEAgent udp4 -p 8888 -r dds_topics.yaml
```

**Option C: Without config (auto-discovery, less efficient)**
```bash
MicroXRCEAgent udp4 -p 8888
```

### Step 3: Start PX4 Modules
On Pixhawk console:
```bash
# Start Arduino encoder reader
arduino_enc_i2c start

# Start autonomous rover module (choose mode)
rover_lidar_guard start

# Check status
arduino_enc_i2c status
rover_lidar_guard status
```

### Step 4: Monitor Wheel Encoders in ROS 2
```bash
# Terminal 1: Monitor raw wheel_encoders
ros2 topic echo /fmu/out/wheel_encoders

# Terminal 2: Run the monitor node (formatted output)
ros2 run enelsis_px4_bridge wheel_encoders_monitor

# Terminal 3: Check topic info
ros2 topic info /fmu/out/wheel_encoders
ros2 topic hz /fmu/out/wheel_encoders
```

## Expected Data

### WheelEncoders Message Structure
```
timestamp: <microseconds>
wheel_angle: [0.0, <front_steering_rad>]    # Index 0=rear, 1=front
wheel_speed_m_s: [<rear_speed>, 0.0]        # Index 0=rear, 1=front
distance_m: [<rear_distance>, 0.0]          # Index 0=rear, 1=front
```

### Example Output from Monitor
```
Encoders #1: Front=+12.50° | Rear: +0.425 m/s, +15.234 m
Encoders #2: Front=+18.30° | Rear: +0.520 m/s, +15.789 m
Encoders #3: Front=+23.10° | Rear: +0.480 m/s, +16.301 m
```

## Parameters Configuration

### PX4 Side (arduino_enc_i2c module)
```bash
# I2C configuration
param set AENC_I2C_BUS 1
param set AENC_I2C_ADDR 42       # 0x2A

# Front encoder (steering)
param set AENC_ENC_PPR 1024      # Pulses per revolution
param set AENC_GEAR_RATIO 100    # Motor:output gear ratio

# Rear hall sensor (drive)
param set AENC_HALL_SPR 260      # Steps per wheel revolution
param set AENC_REAR_RAD 0.26     # Wheel radius (meters)

# Publish rate: 20 Hz (50ms interval in code)
```

### Autonomous Mode Parameters
```bash
# Enable autonomous navigation
param set ARV_AUTO_MODE 1        # 0=legacy, 1=autonomous

# Steering limits
param set ARV_MAX_STEER 45.0     # Max ±45°
param set ARV_MNV_ANGLE 30.0     # Maneuver angle

# Speed control
param set ARV_CRUISE_SPEED 0.3   # m/s
param set ARV_MNV_SPEED 0.2      # m/s
param set ARV_SPEED_KP 200.0     # PID gains
param set ARV_SPEED_KI 20.0
param set ARV_SPEED_KD 10.0

# Obstacle distances (autonomous uses ARV_*, not RLG_*)
param set ARV_SAFE_DIST 120      # cm
param set ARV_SIDE_DIST 80       # cm
```

### Lidar FOV Update
```bash
# Match ROS 2 scan_to_obstacle_distance FOV
param set RLG_FOV_DEG 180        # Full 180° (was 60°)
param set RLG_CNTR_HALF_AN 30    # Center window ±30°

# Save parameters
param save
```

## Troubleshooting

### No wheel_encoders topic in ROS 2
1. Check DDS agent is running with correct config
2. Verify PX4 module is started: `arduino_enc_i2c status`
3. Check uORB topic on PX4: `listener wheel_encoders`

### Encoder data looks wrong
1. Check Arduino I2C address: Should be 0x2A (42)
2. Verify Arduino code is uploaded and running
3. Check calibration: `AENC_HALL_SPR` should match Arduino calibration

### Steering angle exceeds limits
1. Check `ARV_MAX_STEER` parameter (default ±45°)
2. Verify encoder home position was set correctly on Arduino boot
3. Reset if needed: Send 'H' command via Arduino serial

### Autonomous mode not working
1. Verify `ARV_AUTO_MODE=1`
2. Check vehicle is armed: `commander arm`
3. Monitor state: `rover_lidar_guard status`
4. Check obstacle distance: `listener obstacle_distance`

## Integration with EKF (Optional - Future Enhancement)

To fuse wheel odometry with IMU and Lidar for better localization:

1. Create `wheel_odometry_publisher.py` node
2. Convert `wheel_encoders` → `nav_msgs/Odometry` using Ackermann kinematics
3. Add to `ekf.yaml`:
   ```yaml
   odom1: /wheel_odom
   odom1_config: [true, true, false, ...]
   ```

## References

- PX4 DDS Topics: https://docs.px4.io/main/en/middleware/uxrce_dds.html
- Micro-XRCE-DDS Agent: https://github.com/eProsima/Micro-XRCE-DDS-Agent
- px4_msgs: https://github.com/PX4/px4_msgs


