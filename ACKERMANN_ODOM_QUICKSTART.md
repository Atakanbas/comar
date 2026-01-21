# Ackermann Wheel Odometry - Hızlı Başlangıç Kılavuzu

## 🎯 Özet

Wheelbase = **90cm** ölçümü ile Ackermann kinematik modeli eklendi. Artık:
- ✅ Encoder verileri ROS 2'de `/wheel_odom` topic'i olarak yayınlanıyor
- ✅ EKF, 3 kaynağı birleştiriyor: RF2O (Lidar) + IMU + Wheel Odom
- ✅ Ackermann kinematics ile doğru yaw hesaplaması yapılıyor

---

## 🔧 Yapılan Değişiklikler

### 1. PX4 Parametreleri (Ackermann Geometry)

**Dosya**: `/home/ati/.cursor/worktrees/PX4-Autopilot/mcj/src/modules/arduino_enc_i2c/module.yaml`

```yaml
AENC_WHEELBASE:
    default: 0.9  # 90cm measured
    unit: m

AENC_TRACK_WIDTH:
    default: 0.5  # 50cm measured
    unit: m
```

**Kullanım** (PX4'te):
```bash
param show AENC_WHEELBASE   # Should show 0.9
param show AENC_TRACK_WIDTH # Should show 0.5
```

---

### 2. ROS 2 Wheel Odometry Publisher

**Dosya**: `src/enelsis_px4_bridge/enelsis_px4_bridge/wheel_odometry_publisher.py`

**Özellikler**:
- `/fmu/out/wheel_encoders` → `/wheel_odom` dönüşümü
- Ackermann kinematics ile doğru hesaplama:
  - Dönüş yarıçapı: `R = L / tan(δ)`
  - Angular velocity: `ω = v * tan(δ) / L`
  - Position integration (arc motion)
- TF broadcast: `odom → base_link`

**Parametreler**:
```yaml
wheelbase: 0.9        # meters (90cm)
track_width: 0.5      # meters (50cm)
publish_tf: true      # Publish odom→base_link TF
odom_frame: 'odom'
base_frame: 'base_link'
debug: false          # Set to true for verbose output
```

---

### 3. EKF Configuration Update

**Dosya**: `src/enelsis_bringup/config/ekf.yaml`

**Yeni Eklenen**:
```yaml
# Wheel Odometry (3rd sensor source)
odom1: /wheel_odom
odom1_config: [
  true,  true,  false,   # x, y - Position (medium strength)
  false, false, true,    # yaw - Heading (medium strength)
  true,  false, false,   # vx - Linear velocity (strong)
  false, false, true,    # vyaw - Angular velocity (strong)
  false, false, false    # Unused
]
```

**Sensor Fusion Strategy**:
| Sensor | Position (x,y) | Heading (yaw) | Linear Vel (vx) | Angular Vel (vyaw) |
|--------|---------------|---------------|-----------------|-------------------|
| RF2O (Lidar) | ✅ Strong | ❌ Off | ✅ Strong | ❌ Off |
| IMU | ❌ Off | ❌ Off | ❌ Off | ✅ Strong |
| Wheel Odom | ✅ Medium | ✅ Medium | ✅ Strong | ✅ Strong |

**Sonuç**: 3 sensor complement edilir, drift azalır, doğruluk artar

---

## 🚀 Build & Run

### Step 1: Build ROS 2 Package
```bash
cd ~/px4_lidar_slam_ws
colcon build --packages-select enelsis_px4_bridge
source install/setup.bash
```

### Step 2: PX4 Rebuild (Opsiyonel - Sadece Parameter Değişikliği Varsa)
```bash
cd /home/ati/.cursor/worktrees/PX4-Autopilot/mcj
make px4_fmu-v6x
# Flash to Pixhawk if needed
```

### Step 3: Start System

**Terminal 1: DDS Agent**
```bash
cd ~/px4_lidar_slam_ws/src/enelsis_px4_bridge/config
MicroXRCEAgent udp4 -p 8888 -r dds_topics.yaml
```

**Terminal 2: ROS 2 System**
```bash
cd ~/px4_lidar_slam_ws
source install/setup.bash
ros2 launch enelsis_bringup full_system.launch.py
```

**Terminal 3: Wheel Odometry Publisher**
```bash
cd ~/px4_lidar_slam_ws
source install/setup.bash
ros2 run enelsis_px4_bridge wheel_odometry_publisher
```

**PX4 Console**:
```bash
# Start encoder reader
arduino_enc_i2c start

# Start autonomous rover
rover_lidar_guard start

# Arm vehicle
commander arm
```

---

## 🔍 Verification & Testing

### Test 1: Verify Wheel Encoders Topic
```bash
# Check if topic exists
ros2 topic list | grep wheel_encoders
# Expected: /fmu/out/wheel_encoders

# Check data
ros2 topic echo /fmu/out/wheel_encoders --once
```

### Test 2: Verify Wheel Odometry
```bash
# Check wheel_odom topic
ros2 topic list | grep wheel_odom
# Expected: /wheel_odom

# Monitor odometry
ros2 topic echo /wheel_odom
# Expected: Position (x,y), heading (quaternion), velocities
```

### Test 3: Verify EKF Fusion
```bash
# Check EKF output
ros2 topic echo /odometry/filtered
# Expected: Fused odometry from RF2O + IMU + Wheel

# Check TF tree
ros2 run tf2_tools view_frames
# Expected: map → odom → base_link chain
```

### Test 4: Manual Drive Test
1. **Straight Line**: Sürün 2m ileri, wheel_odom ile RF2O karşılaştır
   - Wheel odom doğrudan encoder'dan gelir (kayma yoksa doğru)
   - RF2O Lidar scan matching kullanır (feature-rich ortamda doğru)
   - EKF ikisini birleştirir

2. **Turning**: 90° dönün (manual steering)
   - Wheel odom: Ackermann kinematics ile yaw hesaplar
   - IMU: Gyro ile doğrudan yaw rate verir
   - EKF ikisini birleştirir

3. **Slippery Surface**: Kaygan zeminde test
   - Wheel odom drift'e girebilir (kayma)
   - RF2O drift'e girmez (Lidar optik)
   - EKF RF2O'ya daha çok ağırlık verir

---

## 📊 Performance Monitoring

### RViz Visualization
```bash
ros2 run rviz2 rviz2
```

**Eklenecek Topic'ler**:
- `/wheel_odom` → Odometry (axes, pose)
- `/rf2o/odom_cov` → Odometry (axes, pose)
- `/odometry/filtered` → Odometry (axes, pose)
- `/scan` → LaserScan
- `/tf` → TF (odom→base_link)

**Beklenen Görüntü**:
- 3 odom pose'u birbirine yakın (iyi fusion)
- Smooth trajectory (no jumps)
- Wheel odom ve RF2O arasında küçük farklar (normal)

---

## 🐛 Troubleshooting

### Problem: /wheel_odom topic yok
**Sebep**: `wheel_odometry_publisher` node çalışmıyor

**Çözüm**:
```bash
# Node'u manuel başlat
ros2 run enelsis_px4_bridge wheel_odometry_publisher

# Log kontrolü
ros2 node info /wheel_odometry_publisher
```

---

### Problem: Wheel odom çok hızlı drift'e giriyor
**Sebep**: Kayma (wheel slip) veya yanlış parametreler

**Çözüm 1**: Wheelbase/track width kontrolü
```bash
# PX4'te
param show AENC_WHEELBASE   # 0.9 olmalı
param show AENC_TRACK_WIDTH # 0.5 olmalı
```

**Çözüm 2**: EKF covariance'ları ayarla
```yaml
# ekf.yaml içinde
odom1_config: [...] # wheel odom güvenini düşür
odom0_config: [...] # RF2O güvenini artır
```

---

### Problem: EKF wheel odom'u kabul etmiyor (reject ediyor)
**Sebep**: Rejection threshold çok düşük

**Çözüm**:
```yaml
# ekf.yaml içinde
odom1_pose_rejection_threshold: 20.0  # 10.0'dan artır
odom1_twist_rejection_threshold: 3.0   # 2.0'dan artır
```

---

### Problem: Steering angle yanlış hesaplanıyor
**Sebep**: Encoder home position yanlış

**Çözüm**:
```bash
# Arduino'yu reset et (front wheel'i merkeze getir, reset)
# veya PX4'ten encoder home ayarla (gelecek özellik)
```

---

## 📈 Performance Expectations

### Straight Line Motion (No Slip)
- **Wheel Odom**: ±1-2cm error (encoder resolution)
- **RF2O**: ±2-5cm error (scan matching)
- **EKF Fused**: ±1-3cm error (best of both)

### Turning Motion (Ackermann)
- **Wheel Odom Yaw**: ±2-5° error (cumulative)
- **IMU Yaw Rate**: ±1-2° error (gyro)
- **EKF Fused**: ±1-3° error (best of both)

### Slippery Surface
- **Wheel Odom**: Drift ↑↑ (kayma nedeniyle)
- **RF2O**: Stable (optik)
- **EKF**: Otomatik RF2O'ya ağırlık verir

---

## 🎯 Sonraki Adımlar

### Kısa Vadeli (1-2 Hafta)
1. **Kalibrasyon**: Wheelbase/track width fine-tune
2. **Test**: Farklı zeminlerde test (kaygan, kuru, engebeli)
3. **Tuning**: EKF covariance'ları optimize et

### Orta Vadeli (1 Ay)
1. **DWA Planner**: Dynamic Window Approach ekle
2. **Waypoint Nav**: GPS/map-based waypoint takibi
3. **Recovery**: Takılma durumlarında kurtarma

### Uzun Vadeli (2-3 Ay)
1. **SLAM**: Cartographer/SLAM Toolbox ile haritalama
2. **Path Planning**: A* ile global planner
3. **Exploration**: Otonom keşif

**Detaylı Roadmap**: Bkz. `ADVANCED_FEATURES_ROADMAP.md`

---

## 📚 Referanslar

- [Ackermann Steering Geometry](https://en.wikipedia.org/wiki/Ackermann_steering_geometry)
- [ROS 2 robot_localization](http://docs.ros.org/en/noetic/api/robot_localization/html/index.html)
- [Nav2 Documentation](https://navigation.ros.org/)
- PX4 Implementation: `arduino_enc_i2c` module
- ROS 2 Implementation: `wheel_odometry_publisher.py`

---

**Oluşturulma Tarihi**: 2026-01-21
**Durum**: ✅ Aktif ve Test Edilmeye Hazır
**Versiyon**: 1.0

**Sonraki Güncelleme**: Test sonuçlarına göre kalibrasyon değerleri eklenecek


