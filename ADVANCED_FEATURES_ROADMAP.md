# Gelişmiş Otonom Navigasyon Özellikleri - Yol Haritası

## 📍 Mevcut Durum (v1.0 - TAMAMLANDI ✅)

### Temel Sistem Bileşenleri
- ✅ Arduino I2C Encoder (Ön: steering, Arka: drive)
- ✅ Lidar Obstacle Detection (180° FOV)
- ✅ State Machine (Legacy + Autonomous modes)
- ✅ GPIO Steering Control (AUX1/4)
- ✅ PWM Rear Motor Control (MAIN6 + PID)
- ✅ DDS Bridge (PX4 ↔ ROS 2)
- ✅ Wheel Odometry Publisher (Ackermann kinematics)
- ✅ EKF Fusion (RF2O + IMU + Wheel Odom)

### Mevcut Yetenekler
1. **Obstacle Avoidance**: Basit engel tespit ve bypass
2. **Encoder Feedback**: Steering angle ve rear speed ölçümü
3. **Lidar Mapping**: 180° FOV ile çevre algılama
4. **Multi-Sensor Fusion**: 3 kaynak (Lidar, IMU, Wheel) EKF ile birleştirme

---

## 🚀 Phase 2: Gelişmiş Obstacle Avoidance (v1.1)

### 2.1 Dynamic Window Approach (DWA)
**Hedef**: Gerçek zamanlı trajectory optimization

**Özellikler**:
- Hız ve steering açısı uzayında optimal yol seçimi
- Engellere çarpma riski hesaplama
- Hedefe yakınlık optimizasyonu
- Ackermann kısıtlamaları ile uyumlu

**İmplementasyon**:
```python
# Yeni ROS 2 node: dwa_local_planner.py
# Input: /wheel_odom, /obstacle_distance, /goal
# Output: /cmd_vel (PX4'e gönderilecek)
```

**Parametreler**:
- `max_speed`: 0.5 m/s
- `max_angular_vel`: 0.8 rad/s
- `max_acceleration`: 0.3 m/s²
- `predict_time`: 2.0 s
- `obstacle_cost_weight`: 2.0
- `goal_cost_weight`: 1.0

**Timeline**: ~3-5 gün

---

### 2.2 Cost Map Generation
**Hedef**: 2D occupancy grid + inflation layer

**Katmanlar**:
1. **Static Layer**: Lidar scan'den oluşturulan engel haritası
2. **Inflation Layer**: Engellerin etrafında güvenlik bölgesi
3. **Dynamic Layer**: Hareketli engeller (opsiyonel)

**İmplementasyon**:
```bash
# ROS 2 package: nav2_costmap_2d (zaten mevcut)
# Config: costmap_params.yaml
```

**Parametreler**:
- `resolution`: 0.05 m/cell (5cm)
- `width`: 40 cells (2m) × `height`: 40 cells
- `inflation_radius`: 0.4 m (araç genişliği + güvenlik)
- `cost_scaling_factor`: 5.0

**Timeline**: ~2-3 gün

---

### 2.3 Recovery Behaviors
**Hedef**: Takılma durumlarında kurtarma maneuvraları

**Davranışlar**:
1. **Rotate Recovery**: 360° dönüş, yeni yol ara
2. **Back Up Recovery**: 0.5m geri git, tekrar dene
3. **Clear Costmap Recovery**: Costmap'i temizle, yeniden başlat
4. **Wait Recovery**: 10s bekle, engelin hareket etmesini bekle

**İmplementasyon**:
```python
# PX4 module: rover_lidar_guard.cpp içine yeni state'ler
# RECOVERY_ROTATE, RECOVERY_BACKUP, RECOVERY_WAIT
```

**Timeline**: ~2-3 gün

---

## 🗺️ Phase 3: Waypoint Navigation (v1.2)

### 3.1 Waypoint Manager
**Hedef**: GPS veya map-based waypoint'lere gitme

**Özellikler**:
- Waypoint listesi yönetimi
- Sıralı waypoint takibi
- Waypoint'e ulaşma kontrolü (tolerance)
- Başarısız waypoint'i atlama / tekrar deneme

**İmplementasyon**:
```python
# Yeni node: waypoint_manager.py
# Input: /goal_pose, /wheel_odom
# Output: /current_goal, /waypoint_reached
```

**Kullanım**:
```bash
# Waypoint tanımlama (YAML dosyası)
waypoints:
  - {x: 2.0, y: 0.0, yaw: 0.0}
  - {x: 2.0, y: 2.0, yaw: 1.57}
  - {x: 0.0, y: 2.0, yaw: 3.14}
  - {x: 0.0, y: 0.0, yaw: 0.0}
```

**Timeline**: ~3-4 gün

---

### 3.2 Pure Pursuit Controller
**Hedef**: Smooth trajectory following (waypoint'ler arası yumuşak geçiş)

**Özellikler**:
- Lookahead distance ile gelecekteki hedef seçimi
- Ackermann steering için curvature hesaplama
- Hız profili (yavaşlama/hızlanma)

**İmplementasyon**:
```python
# Yeni node: pure_pursuit_controller.py
# Input: /path (nav_msgs/Path), /wheel_odom
# Output: /cmd_vel
```

**Parametreler**:
- `lookahead_distance`: 0.5 m
- `lookahead_time`: 1.0 s
- `min_lookahead`: 0.3 m
- `max_lookahead`: 1.5 m

**Timeline**: ~4-5 gün

---

## 🧠 Phase 4: Path Planning (v1.3)

### 4.1 Global Planner (A*)
**Hedef**: Harita üzerinde optimal yol bulma

**Özellikler**:
- A* algoritması ile grid-based path planning
- Cost map'i kullanarak engel kaçınma
- Heuristic: Euclidean distance
- Path smoothing (Douglas-Peucker)

**İmplementasyon**:
```bash
# ROS 2 package: nav2_navfn_planner (A* implementation)
# Config: planner_params.yaml
```

**Timeline**: ~2-3 gün (nav2 kullanılırsa)

---

### 4.2 Dynamic Replanning
**Hedef**: Engel değiştiğinde yeniden planlama

**Özellikler**:
- Costmap update'lerini dinle
- Path invalid olursa yeniden planla
- Replanning trigger thresholds

**İmplementasyon**:
```python
# Mevcut nav2_planner'a replanning logic ekle
# replanning_rate: 1.0 Hz
# replanning_threshold: 0.5 m (deviation)
```

**Timeline**: ~1-2 gün

---

## 🌐 Phase 5: SLAM Integration (v2.0)

### 5.1 Cartographer SLAM
**Hedef**: Bilinmeyen ortamda harita oluşturma + lokalizasyon

**Özellikler**:
- 2D Lidar SLAM
- Loop closure (kapanış tespiti)
- Map persistence (harita kaydetme/yükleme)
- Relocalization (kayıp olursa map'te kendini bulma)

**İmplementasyon**:
```bash
# ROS 2 package: cartographer_ros
# Config: cartographer_config.lua
```

**Sensör Fusion**:
- **Lidar**: `/scan` (YDLIDAR G2)
- **IMU**: `/imu/data` (PX4 IMU)
- **Wheel Odom**: `/wheel_odom` (Encoder-based)

**Timeline**: ~1 hafta

---

### 5.2 SLAM Toolbox (Alternative)
**Hedef**: Daha hafif ve ROS 2 native SLAM

**Özellikler**:
- Online + offline mapping
- Localization mode (bilinen map'te lokalize)
- Serialization (map save/load)

**İmplementasyon**:
```bash
# ROS 2 package: slam_toolbox
# Zaten workspace'de kurulu (enelsis_bringup içinde kullanılıyor)
```

**Timeline**: ~3-5 gün

---

## 📡 Phase 6: Advanced Features (v2.1+)

### 6.1 Multi-Robot Coordination
**Hedef**: Birden fazla rover ile çalışma

**Özellikler**:
- Fleet management
- Task allocation
- Collision avoidance (inter-robot)
- Map merging

**Timeline**: ~2-3 hafta

---

### 6.2 Autonomous Exploration
**Hedef**: Bilinmeyen alanları otomatik keşfetme

**Özellikler**:
- Frontier detection (keşfedilmemiş alanlar)
- Exploration strategy (en yakın/en büyük frontier)
- Coverage path planning

**İmplementasyon**:
```bash
# ROS 2 package: explore_lite veya custom implementation
```

**Timeline**: ~1-2 hafta

---

### 6.3 Semantic Mapping
**Hedef**: Objeleri tanıma ve kategorize etme

**Özellikler**:
- Camera integration (ZED, RealSense, vb.)
- Object detection (YOLO, MobileNet)
- Semantic labels (duvar, kapı, engel, vb.)
- Semantic cost map

**Timeline**: ~3-4 hafta

---

### 6.4 GPS Integration (Outdoor Navigation)
**Hedef**: Açık alanda GPS ile navigasyon

**Özellikler**:
- GPS waypoint navigation
- GPS + Lidar + Wheel odom fusion
- Geographic coordinate system (lat/lon)
- AMCL alternative: GPS-based localization

**İmplementasyon**:
```python
# PX4 side: GPS module zaten var (GPS_0)
# ROS 2 side: navsat_transform_node (robot_localization)
```

**Timeline**: ~1 hafta

---

## 🛠️ Önerilen Geliştirme Sırası

### 1. Yakın Dönem (1-2 Ay)
**Öncelik: Temel autonomy'yi stabilize et**

1. ✅ **Week 1**: Ackermann parameters + Wheel odometry (TAMAMLANDI)
2. 🔄 **Week 2**: Dynamic Window Approach (DWA) planner
3. 🔄 **Week 3**: Cost map + Recovery behaviors
4. 🔄 **Week 4**: Waypoint navigation + Pure Pursuit
5. 🔄 **Week 5-6**: Test, tune, optimize

**Hedef**: Robotic rover capable of autonomous navigation with waypoints

---

### 2. Orta Dönem (3-4 Ay)
**Öncelik: SLAM ve path planning**

1. 🔄 **Month 2**: Global planner (A*) + Dynamic replanning
2. 🔄 **Month 3**: Cartographer / SLAM Toolbox integration
3. 🔄 **Month 4**: Autonomous exploration + Coverage planning

**Hedef**: Self-mapping rover for unknown environments

---

### 3. Uzun Dönem (5-12 Ay)
**Öncelik: Gelişmiş özellikler**

1. 🔄 **Month 5-6**: GPS integration (outdoor nav)
2. 🔄 **Month 7-8**: Camera + Semantic mapping
3. 🔄 **Month 9-10**: Multi-robot coordination
4. 🔄 **Month 11-12**: Production hardening + Real-world deployment

**Hedef**: Industrial-grade autonomous rover system

---

## 📚 Gerekli Araçlar ve Teknolojiler

### ROS 2 Packages (Navigation Stack)
```bash
sudo apt install ros-humble-navigation2 \
                 ros-humble-nav2-bringup \
                 ros-humble-slam-toolbox \
                 ros-humble-robot-localization \
                 ros-humble-cartographer-ros \
                 ros-humble-rtabmap-ros
```

### Python Libraries
```bash
pip3 install numpy scipy matplotlib \
             opencv-python scikit-learn \
             torch torchvision  # For deep learning (semantic mapping)
```

### Simulation Tools (Testing)
```bash
sudo apt install ros-humble-gazebo-ros-pkgs \
                 ros-humble-turtlebot3-gazebo
```

---

## 📊 Performance Metrics & Benchmarks

### Current System (v1.0)
- **Obstacle Detection Range**: 0.1-16m (Lidar range)
- **Steering Accuracy**: ±2° (encoder resolution)
- **Speed Control**: ±0.05 m/s (PID accuracy)
- **Odometry Drift**: ~2-5% (wheel slip dependent)
- **Update Rate**: 20 Hz (encoder), 10 Hz (Lidar)

### Target Performance (v2.0)
- **Path Planning Time**: < 100ms (A* on 2m×2m area)
- **Replanning Rate**: 1-5 Hz (depending on complexity)
- **Waypoint Accuracy**: ±0.1 m (with EKF fusion)
- **Max Speed**: 0.8 m/s (with safe obstacle avoidance)
- **SLAM Loop Closure**: < 0.5m error (Cartographer)

---

## 🎯 Başarı Kriterleri

### Phase 2 (Obstacle Avoidance)
- ✅ 0.5 m/s hızda 0.5m genişliğindeki geçişten geçebilme
- ✅ Dar alanda (2m×2m) takılmadan hareket
- ✅ Recovery behaviors'lar %95+ başarı ile çalışıyor

### Phase 3 (Waypoint Navigation)
- ✅ 10 waypoint'lik rotayı ±0.2m hata ile tamamlama
- ✅ Engel varsa waypoint'e alternatif yol bulma
- ✅ Smooth transitions (ani dönüşler yok)

### Phase 4 (Path Planning)
- ✅ Complex haritada (20+ engel) optimal yol bulma
- ✅ Dynamic replanning < 500ms
- ✅ Path following error < 0.15m (RMS)

### Phase 5 (SLAM)
- ✅ 100m²+ alan haritalama
- ✅ Loop closure error < 0.5m
- ✅ Relocalization başarısı > %90

---

## 🔬 Test Senaryoları

### Senaryo 1: Labirent Navigasyonu
- **Ortam**: 5m × 5m, 10+ engel
- **Hedef**: Başlangıç → Bitiş (2 waypoint)
- **Başarı**: Çarpışma yok, süre < 2 dakika

### Senaryo 2: Dinamik Engeller
- **Ortam**: 3m × 3m, 2 hareketli engel (insan)
- **Hedef**: 4 köşe waypoint turu
- **Başarı**: Hareketli engellere çarpmadan tamamlama

### Senaryo 3: Otonom Keşif
- **Ortam**: 10m × 10m, bilinmeyen layout
- **Hedef**: %90+ alan coverage
- **Başarı**: Tüm alanı haritala, takılma yok

### Senaryo 4: GPS Outdoor Nav
- **Ortam**: 50m × 50m açık alan
- **Hedef**: GPS waypoint'lere gitme
- **Başarı**: Waypoint accuracy < 1m

---

## 💡 İpuçları & Best Practices

### Parametre Tuning
1. **Başlangıç**: Konservatif değerler (düşük hız, yüksek safety margins)
2. **Test**: Her parametreyi tek tek değiştir, sonuçları logla
3. **Optimize**: Pareto frontier bul (hız vs güvenlik)

### Debug Stratejisi
1. **Visualization**: RViz'de tüm topic'leri görselleştir
2. **Logging**: rosbag ile veri kaydet, offline analiz
3. **Simulation**: Gerçek testten önce Gazebo'da dene

### Güvenlik
1. **Emergency Stop**: RC kumanda ile her zaman dur diyebilme
2. **Watchdog**: Timeout'larda otomatik dur
3. **Speed Limits**: Test aşamasında max hız düşük tut

---

## 📖 Kaynaklar & Referanslar

### ROS 2 Navigation
- [Nav2 Documentation](https://navigation.ros.org/)
- [Nav2 Tutorials](https://navigation.ros.org/tutorials/)
- [Ackermann Steering](https://www.coursera.org/lecture/intro-self-driving-cars/lesson-2-the-kinematic-bicycle-model-Bi8yE)

### SLAM
- [Cartographer Docs](https://google-cartographer-ros.readthedocs.io/)
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox)

### Path Planning
- [A* Algorithm](http://theory.stanford.edu/~amitp/GameProgramming/AStarComparison.html)
- [DWA Planner](http://ais.informatik.uni-freiburg.de/teaching/ss11/robotics/slides/18-robot-motion-planning-II.pdf)

### Ackermann Kinematics
- [Ackermann Steering Geometry](https://en.wikipedia.org/wiki/Ackermann_steering_geometry)
- [Bicycle Model](https://thomasfermi.github.io/Algorithms-for-Automated-Driving/Control/BicycleModel.html)

---

**Güncellenme**: 2026-01-21
**Versiyon**: 1.0
**Durum**: Aktif Geliştirme


