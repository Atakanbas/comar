# Autonomous Ackermann System - Testing & Validation Guide

## Overview
This guide provides step-by-step testing procedures for the integrated autonomous navigation system after implementing the critical fixes.

## Pre-Test Checklist

### Hardware Setup
- [ ] Arduino connected to Pixhawk via I2C (SDA/SCL, GND, 5V)
- [ ] Front encoder (steering) connected to Arduino D2/D3/D4
- [ ] Rear Hall sensor connected to Arduino D11/D12/D13
- [ ] Lidar connected to companion computer via USB
- [ ] Pixhawk connected to companion computer (TELEM2 or USB)
- [ ] Motors: Front (AUX1/AUX4 GPIO), Rear (MAIN6 PWM)

### Software Setup
- [ ] Arduino code uploaded (with 0x2A I2C address)
- [ ] PX4 firmware flashed with custom modules
- [ ] ROS 2 workspace built (`colcon build`)
- [ ] DDS bridge configuration ready

---

## TEST 1: Arduino I2C Communication

**Objective**: Verify Arduino-PX4 I2C communication is working correctly

### Steps:
```bash
# On Pixhawk console
arduino_enc_i2c start
sleep 2
arduino_enc_i2c status
```

### Expected Output:
```
Running
I2C bus: 1, address: 0x2A (42 decimal = 0x2A)
Front encoder: PPR=1024, Gear ratio=100
Rear hall: Steps/rev=260, Wheel radius=0.260 m
Last valid data: <X> ms ago
```

### Pass Criteria:
✅ Module starts without errors
✅ I2C address is 0x2A (42 decimal)
✅ "Last valid data" shows recent timestamp (< 500ms)
✅ No timeout errors in `dmesg`

### Troubleshooting:
- ❌ "Failed to open I2C device" → Check wiring, I2C bus number
- ❌ "I2C slave address" error → Arduino not responding, check power
- ❌ "CRC mismatch" → Arduino/PX4 Payload16 struct mismatch

---

## TEST 2: Encoder Data Validation

**Objective**: Verify encoder readings are accurate and responsive

### Test 2A: Front Steering Encoder
```bash
# On Pixhawk console
listener wheel_encoders
```

**Actions**:
1. Manually turn front wheels LEFT (counterclockwise when viewed from above)
2. Observe `wheel_angle[1]` value (should increase to positive)
3. Return to center (should return to ~0)
4. Turn front wheels RIGHT (clockwise)
5. Observe `wheel_angle[1]` value (should decrease to negative)

**Expected Behavior**:
- Center position: `wheel_angle[1] ≈ 0.0 rad` (0°)
- Left turn: `wheel_angle[1] > 0` (positive, max ~0.785 rad = 45°)
- Right turn: `wheel_angle[1] < 0` (negative, min ~-0.785 rad = -45°)
- Smooth changes, no jumps or glitches

### Test 2B: Rear Drive Encoder
```bash
# On Pixhawk console
listener wheel_encoders
```

**Actions**:
1. Manually rotate rear wheel FORWARD (vehicle forward direction)
2. Observe `wheel_speed_m_s[0]` (should be positive or near-zero if slow)
3. Observe `distance_m[0]` (should accumulate positively)

**Expected Behavior**:
- Forward rotation: `distance_m[0]` increases
- Speed calculation: ~0.26m per wheel revolution (260 steps, 0.26m radius)
- No excessive noise or invalid readings

### Pass Criteria:
✅ Front angle responds smoothly to manual steering
✅ Angle limits are respected (±45° max)
✅ Rear distance accumulates correctly
✅ No CRC errors or timeouts

---

## TEST 3: Lidar FOV Verification

**Objective**: Verify PX4 now reads full 180° FOV from ROS 2 Lidar

### Setup:
```bash
# On companion computer
ros2 topic echo /fmu/in/obstacle_distance --once
```

### On PX4:
```bash
# Check parameter
param show RLG_FOV_DEG
param show RLG_CNTR_HALF_AN

# Should show:
# RLG_FOV_DEG = 180 (was 60 before fix)
# RLG_CNTR_HALF_AN = 30

# Monitor obstacle detection
rover_lidar_guard status
```

### Test Procedure:
1. Place obstacle at **center front** (0°, ~1m away)
   - Should detect: "Center obstacle: YES"

2. Place obstacle at **45° left** (~0.7m away)
   - Should detect: "Side obstacle: YES" (with ARV_AUTO_MODE=1)

3. Place obstacle at **80° left** (near edge, ~0.5m away)
   - Should detect in forward cone analysis

4. Remove all obstacles
   - Should show: "Center obstacle: NO", "Side obstacle: NO"

### Expected Output (rover_lidar_guard status):
```
Forward Cone Distances (±90°):
  Bins [0-35]: X valid bins
  Key bins (center ±3): [bin15:75°=120cm] [bin16:80°=135cm] ...

Data Quality: RELIABLE
FOV: ±90.0° (RLG_FOV_DEG=180)
Center Distance (sanitized/robust): XXX cm
```

### Pass Criteria:
✅ Full 180° FOV is being processed (bins 0-35 used)
✅ Center window is ±30° (6 bins each side if 5° increment)
✅ Obstacles detected at wide angles (not just ±30°)
✅ No "Unexpected frame" warnings

---

## TEST 4: State Machine Modes

### Test 4A: Legacy Mode (Simple Brake System)

**Configuration**:
```bash
# On PX4
param set ARV_AUTO_MODE 0
param set RLG_ENABLE 1
param save

rover_lidar_guard stop
rover_lidar_guard start
rover_lidar_guard status
```

**Test Procedure**:
1. Clear path → State should be: **DRIVE**
2. Place obstacle < 150cm center → State should transition to: **BRAKE**
3. Remove obstacle → Wait ~250ms (debounce) → State should return to: **DRIVE**

**Expected Behavior**:
- No steering control (front motor inactive)
- Only rear PWM control (MAIN6)
- Simple DRIVE ↔ BRAKE transitions
- Uses RLG_STOP_CM_CNT (150cm) threshold

### Test 4B: Autonomous Mode (Full Navigation)

**Configuration**:
```bash
# On PX4
param set ARV_AUTO_MODE 1
param set RLG_ENABLE 1
param save

rover_lidar_guard stop
rover_lidar_guard start

# Arm the vehicle
commander arm
```

**Test Procedure**:
1. **IDLE → CRUISE**: Vehicle armed, no obstacles
   - State: CRUISE
   - Front steering: Should be at 0° (center)
   - Rear motor: Low speed (ARV_CRUISE_SPEED = 0.3 m/s)

2. **Obstacle Detection**: Place obstacle at center, 80cm away
   - State: OBSTACLE_DETECT → TURN_LEFT or TURN_RIGHT (depends on side clearance)
   - Front steering: Should turn to ARV_MNV_ANGLE (30°)
   - Rear motor: Reduced speed (ARV_MNV_SPEED = 0.2 m/s)

3. **Return to Center**: Remove obstacle, wait ~2 seconds
   - State: FORWARD_CLEAR → RETURN_CENTER → CRUISE
   - Front steering: Gradually returns to 0°
   - Rear motor: Returns to cruise speed

4. **Emergency Stop**: Disarm vehicle
   - State: EMERGENCY_STOP
   - All motors stop

**Expected Behavior**:
- Front steering actively controlled (AUX1/AUX4 GPIO)
- Rear motor speed controlled via PID
- Uses ARV_SAFE_DIST (120cm), ARV_SIDE_DIST (80cm)
- Encoder feedback for closed-loop control

### Pass Criteria (Legacy):
✅ State transitions: DISABLED → DRIVE → BRAKE
✅ No steering control attempted
✅ PWM changes based on state

### Pass Criteria (Autonomous):
✅ Full state machine: IDLE → CRUISE → TURN → RETURN_CENTER
✅ Steering angle controlled via encoders
✅ Speed controlled via PID
✅ Uses ARV_* parameters (not RLG_*)

---

## TEST 5: ROS 2 DDS Bridge

**Objective**: Verify wheel_encoders topic is bridged to ROS 2

### Setup:
```bash
# Terminal 1: Start DDS Agent (companion computer)
cd ~/px4_lidar_slam_ws/src/enelsis_px4_bridge/config
MicroXRCEAgent udp4 -p 8888 -r dds_topics.yaml

# Terminal 2: Source ROS 2 workspace
cd ~/px4_lidar_slam_ws
source install/setup.bash
```

### Test Procedure:
```bash
# Check topic exists
ros2 topic list | grep wheel_encoders
# Expected: /fmu/out/wheel_encoders

# Check topic type
ros2 topic info /fmu/out/wheel_encoders
# Expected: Type: px4_msgs/msg/WheelEncoders

# Monitor raw data
ros2 topic echo /fmu/out/wheel_encoders

# Run monitor node (formatted output)
ros2 run enelsis_px4_bridge wheel_encoders_monitor

# Check publish rate
ros2 topic hz /fmu/out/wheel_encoders
# Expected: ~20 Hz (50ms interval)
```

### Expected Output (Monitor Node):
```
Wheel Encoders Monitor started
Waiting for /fmu/out/wheel_encoders...
Encoders #1: Front=+0.00° | Rear: +0.000 m/s, +0.000 m
Encoders #2: Front=+5.23° | Rear: +0.150 m/s, +0.823 m
Encoders #3: Front=+12.45° | Rear: +0.280 m/s, +1.456 m
```

### Pass Criteria:
✅ Topic `/fmu/out/wheel_encoders` exists in ROS 2
✅ Data updates at ~20 Hz
✅ Front angle matches manual steering
✅ Rear speed/distance accumulates correctly
✅ No message drops or delays

---

## TEST 6: Parameter Consistency Check

**Objective**: Verify correct parameter separation between legacy and autonomous modes

### Parameter Checklist:

**Autonomous Mode (ARV_AUTO_MODE=1) should use**:
```bash
param show ARV_SAFE_DIST     # 120 cm (obstacle ahead threshold)
param show ARV_SIDE_DIST     # 80 cm (side clearance threshold)
param show ARV_MAX_STEER     # 45.0° (steering limit)
param show ARV_MNV_ANGLE     # 30.0° (maneuver angle)
param show ARV_CRUISE_SPEED  # 0.3 m/s
param show ARV_MNV_SPEED     # 0.2 m/s
param show ARV_SPEED_KP      # 200.0 (PID)
```

**Legacy Mode (ARV_AUTO_MODE=0) should use**:
```bash
param show RLG_STOP_CM_CNT   # 150 cm (brake threshold)
param show RLG_CLR_CM_CNT    # 180 cm (clear threshold)
param show RLG_PWM_DRIVE_US  # 900 µs (drive PWM)
param show RLG_PWM_STOP_US   # 800 µs (stop PWM)
```

**Both modes use** (Lidar processing):
```bash
param show RLG_FOV_DEG       # 180° (full FOV)
param show RLG_CNTR_HALF_AN  # 30° (center window)
```

### Pass Criteria:
✅ Autonomous mode does NOT use RLG_STOP_CM_CNT for decisions
✅ Legacy mode does NOT use ARV_* parameters
✅ FOV parameters are consistent (180°)

---

## TEST 7: Integration Test (Full System)

**Objective**: Run complete autonomous navigation test

### Setup:
1. Clear test area (3m × 3m minimum)
2. Place test obstacles:
   - Obstacle A: 1.5m ahead, center
   - Obstacle B: 2.0m ahead, 30° left
   - Clear path on right side

### Test Sequence:
```bash
# 1. Start all systems (companion computer)
cd ~/px4_lidar_slam_ws
ros2 launch enelsis_bringup full_system.launch.py

# 2. Start DDS bridge with config
cd src/enelsis_px4_bridge/config
MicroXRCEAgent udp4 -p 8888 -r dds_topics.yaml

# 3. Configure PX4 (Pixhawk console)
param set ARV_AUTO_MODE 1
param set RLG_ENABLE 1
param save

arduino_enc_i2c start
rover_lidar_guard start

# 4. Arm and test
commander arm
```

### Expected Behavior:
1. **Start**: Vehicle in IDLE, steering at 0°
2. **Cruise**: Begins moving forward at 0.3 m/s
3. **Detect**: Sees Obstacle A at 1.5m
4. **Analyze**: Determines right side is clear
5. **Maneuver**: Turns right 30°, slows to 0.2 m/s
6. **Bypass**: Moves forward with steering
7. **Return**: Gradually returns to 0° steering
8. **Resume**: Returns to cruise at 0.3 m/s

### Success Criteria:
✅ Vehicle navigates around obstacle autonomously
✅ Steering angle stays within ±45° limits
✅ Speed control is smooth (no jerking)
✅ Returns to center steering after bypass
✅ No collisions or emergency stops
✅ ROS 2 topics active and updating

---

## Troubleshooting Common Issues

### Issue: "State stuck in OBSTACLE_DETECT"
**Cause**: Maneuver analysis sees no clear path
**Fix**: Check ARV_SIDE_DIST (increase if too strict), verify Lidar data

### Issue: "Steering exceeds ±45° limit"
**Cause**: Encoder not homed correctly
**Fix**: Reset Arduino (sends 'H' via serial to re-home)

### Issue: "No wheel_encoders topic in ROS 2"
**Cause**: DDS agent not using config file
**Fix**: Restart agent with `-r dds_topics.yaml` flag

### Issue: "Speed oscillating"
**Cause**: PID gains too aggressive
**Fix**: Reduce ARV_SPEED_KP, increase ARV_SPEED_KD

### Issue: "Lidar only seeing ±30°"
**Cause**: RLG_FOV_DEG not updated
**Fix**: `param set RLG_FOV_DEG 180`, `param save`, restart module

---

## Test Results Summary

Fill this out after testing:

| Test | Status | Notes |
|------|--------|-------|
| 1. Arduino I2C | ⬜ Pass ⬜ Fail | |
| 2A. Front Encoder | ⬜ Pass ⬜ Fail | |
| 2B. Rear Encoder | ⬜ Pass ⬜ Fail | |
| 3. Lidar FOV | ⬜ Pass ⬜ Fail | |
| 4A. Legacy Mode | ⬜ Pass ⬜ Fail | |
| 4B. Autonomous Mode | ⬜ Pass ⬜ Fail | |
| 5. ROS 2 Bridge | ⬜ Pass ⬜ Fail | |
| 6. Parameters | ⬜ Pass ⬜ Fail | |
| 7. Integration | ⬜ Pass ⬜ Fail | |

**Overall System Status**: ⬜ Ready for Production ⬜ Needs Tuning ⬜ Major Issues

**Next Steps**:
- [ ] Wheelbase measurement and Ackermann kinematics
- [ ] Full odometry publisher (wheel + IMU fusion)
- [ ] Waypoint navigation
- [ ] SLAM integration



