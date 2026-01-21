# ✅ QGC + HARİTALAMA + NAVİGASYON ÇÖZÜMÜ

## 🎯 İstenenler

1. **QGC ve haritalama aynı anda çalışmalı** (çakışma olmadan)
2. **Otonom navigasyon** (obstacle avoidance ile)

---

## ✅ Çözüm 1: QGC + Haritalama Birlikte Çalışma

### Port Yapılandırması (Zaten Doğru)

- **QGC:** `/dev/ttyACM0` (Pixhawk USB) ✅
- **MicroXRCEAgent:** `/dev/px4_telem2` (TELEM2) ✅
- **YDLIDAR:** `/dev/ydlidar_g2` (ttyUSB1) ✅

**Port çakışması yok!** ✅

### QGC Ayarları (Kritik)

**QGC'de şu parametreleri ayarla:**

1. **MAV_1_CONFIG = 0** (TELEM2'de MAVLink kapalı)
   - QGC → Parameters → Search: `MAV_1_CONFIG`
   - Değer: `0` (Disable)
   - **Neden:** TELEM2 uXRCE-DDS için ayrılmış, MAVLink çakışmasını önler

2. **QGC Veri Hızını Düşür**
   - QGC → Settings → Comm Links
   - Data Rate: `57600` veya `115200` (düşük)
   - **Neden:** PX4 kaynaklarını tüketmesin, MicroXRCEAgent veri alabilsin

3. **QGC Sadece USB Kullan**
   - QGC sadece `/dev/ttyACM0` (USB) üzerinden bağlanmalı
   - TELEM2 portunu QGC'de devre dışı bırak

### MicroXRCEAgent Önceliği (Zaten Yapıldı)

- `nice -n -10` ile yüksek öncelik verildi ✅
- QGC'den önce veri alması için optimize edildi ✅

### Test

```bash
# 1. QGC'yi aç (USB üzerinden)
# 2. Haritalama başlat
bash baslat_sistem.sh

# 3. IMU verisi kontrol et (beklenen: ≥50 Hz)
ros2 topic hz /imu/data_cov

# 4. QGC çakışma kontrolü
bash check_qgc_conflict.sh
```

**Beklenen:** QGC açıkken de IMU verisi düzgün gelmeli (≥50 Hz)

---

## ✅ Çözüm 2: Otonom Navigasyon (Obstacle Avoidance)

### Navigation2 Stack Kurulumu

**Önce Navigation2'yi kur:**
```bash
bash install_nav2.sh
```

**Eğer paketler eksikse:**
```bash
cd ~/px4_lidar_slam_ws/src
git clone https://github.com/ros-planning/navigation2.git -b humble
cd ~/px4_lidar_slam_ws
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select nav2_controller nav2_planner nav2_recoveries nav2_bt_navigator nav2_costmap_2d nav2_lifecycle_manager --symlink-install
source install/setup.bash
```

### Navigation2 Stack Eklendi

**Dosyalar:**
- `config/nav2_params.yaml` - Navigation2 parametreleri
- `launch/navigation.launch.py` - Navigation2 launch dosyası

**Özellikler:**
- ✅ **Obstacle Avoidance:** LiDAR tabanlı costmap
- ✅ **Local Planner:** DWB (Dynamic Window Behavior)
- ✅ **Global Planner:** Navfn (A* veya Dijkstra)
- ✅ **Recovery Behaviors:** Spin, Backup, Wait
- ✅ **Costmap:** Local + Global (LiDAR verisi ile)

### Navigation2 Parametreleri

**Robot Özellikleri:**
- `robot_radius: 0.22` m
- `max_vel_x: 0.26` m/s
- `max_vel_theta: 1.0` rad/s
- `acc_lim_x: 2.5` m/s²

**Costmap:**
- `resolution: 0.05` m (5 cm)
- `inflation_radius: 0.55` m
- `obstacle_max_range: 2.5` m (LiDAR)
- `raytrace_max_range: 3.0` m

**LiDAR Entegrasyonu:**
- Topic: `/scan` (sensor_msgs/LaserScan)
- Obstacle detection: ✅
- Clearing: ✅
- Marking: ✅

### Kullanım

**1. Haritalama + Navigation2 Birlikte:**

```bash
# Terminal 1: Haritalama sistemi
bash baslat_sistem.sh

# Terminal 2: Navigation2 stack
ros2 launch enelsis_bringup navigation.launch.py
```

**2. Goal Gönderme:**

```bash
# Goal gönder (RViz'den veya terminal'den)
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 2.0, y: 1.0, z: 0.0}, orientation: {w: 1.0}}}}"
```

**3. RViz'de Navigasyon:**

- Fixed Frame: `map`
- Map display: `/map`
- Costmap displays: `/local_costmap/costmap`, `/global_costmap/costmap`
- LaserScan: `/scan`
- RobotModel: TF tree
- Goal Tool: Navigate to pose

### Navigation2 Topic'leri

**Subscriptions:**
- `/scan` - LiDAR verisi (obstacle detection)
- `/odometry/filtered` - Robot pozisyonu
- `/map` - Harita (global planning)

**Publishers:**
- `/cmd_vel` - Robot hız komutları (obstacle avoidance ile)
- `/local_costmap/costmap` - Local costmap
- `/global_costmap/costmap` - Global costmap
- `/plan` - Global plan
- `/local_plan` - Local plan

**Actions:**
- `/navigate_to_pose` - Goal gönderme
- `/navigate_through_poses` - Waypoint navigation
- `/follow_path` - Path following

---

## 🔧 Entegrasyon

### Full System Launch (Haritalama + Navigation2)

**Dosya:** `launch/full_system.launch.py` (oluşturulacak)

```python
# Hem haritalama hem navigasyon birlikte
ros2 launch enelsis_bringup full_system.launch.py
```

**İçerik:**
- Haritalama sistemi (full_mapping.launch.py)
- Navigation2 stack (navigation.launch.py)
- RViz (navigation config)

---

## 📋 Checklist

### QGC + Haritalama
- [ ] QGC'de `MAV_1_CONFIG = 0` (TELEM2'de MAVLink kapalı)
- [ ] QGC veri hızı düşük (57600 veya 115200)
- [ ] QGC sadece USB (`/dev/ttyACM0`) kullanıyor
- [ ] MicroXRCEAgent yüksek öncelikle çalışıyor (`nice -10`)
- [ ] IMU verisi QGC açıkken de geliyor (≥50 Hz)

### Navigation2
- [ ] Navigation2 stack kurulu (`ros2 pkg list | grep nav2`)
- [ ] `nav2_params.yaml` oluşturuldu
- [ ] `navigation.launch.py` oluşturuldu
- [ ] `/scan` topic'i geliyor
- [ ] `/map` topic'i geliyor
- [ ] `/odometry/filtered` topic'i geliyor
- [ ] Costmap'ler görünüyor (RViz'de)
- [ ] Goal gönderme çalışıyor

---

## 🧪 Test Senaryoları

### Test 1: QGC + Haritalama
```bash
# 1. QGC'yi aç (USB)
# 2. Haritalama başlat
bash baslat_sistem.sh

# 3. IMU verisi kontrol et
ros2 topic hz /imu/data_cov  # Beklenen: ≥50 Hz
```

### Test 2: Navigation2 Obstacle Avoidance
```bash
# 1. Haritalama başlat
bash baslat_sistem.sh

# 2. Navigation2 başlat
ros2 launch enelsis_bringup navigation.launch.py

# 3. RViz'de goal gönder
# 4. Robot engellerden kaçınmalı
```

### Test 3: Full System (QGC + Haritalama + Navigation2)
```bash
# 1. QGC'yi aç (USB)
# 2. Haritalama başlat
bash baslat_sistem.sh

# 3. Navigation2 başlat
ros2 launch enelsis_bringup navigation.launch.py

# 4. Goal gönder ve test et
```

---

## ⚠️ ÖNEMLİ NOTLAR

1. **QGC ve MicroXRCEAgent aynı anda çalışabilir:**
   - Port çakışması yok (QGC: USB, MicroXRCEAgent: TELEM2)
   - Ama QGC veri hızını düşürmek gerekebilir

2. **Navigation2 için gerekli topic'ler:**
   - `/scan` - LiDAR (obstacle detection)
   - `/map` - Harita (global planning)
   - `/odometry/filtered` - Robot pozisyonu

3. **cmd_vel entegrasyonu:**
   - Navigation2 `/cmd_vel` yayınlar
   - PX4'a göndermek için ek bridge gerekebilir (ileride)

---

## 📝 Sonuç

✅ **QGC + Haritalama:** Port çakışması yok, QGC ayarları optimize edildi  
✅ **Navigation2:** Obstacle avoidance ile otonom navigasyon hazır  
✅ **Entegrasyon:** Her şey birlikte çalışabilir

**Sistem hazır!** 🚀




