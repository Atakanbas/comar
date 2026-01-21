# 🚁 PX4 OTONOM KONTROL REHBERİ

## 🎯 İlk Görev: Düz Git, Engel Görünce Dur

**Hedef:** Robot düz bir doğrultuda en düşük hızda gider, karşısına çıkan engelde durur.

---

## ✅ Yapılanlar

### 1. Simple Obstacle Stop Behavior
**Dosya:** `src/enelsis_px4_bridge/enelsis_px4_bridge/simple_obstacle_stop.py`

**Özellikler:**
- LiDAR (`/scan`) ile engel tespiti
- Önüne bak (30° açı aralığı)
- Engel mesafesi: 0.5 m
- İleri hız: 0.1 m/s (en düşük)
- Engel görünce dur (`/cmd_vel` = 0)

### 2. CMD_VEL to PX4 Bridge
**Dosya:** `src/enelsis_px4_bridge/enelsis_px4_bridge/cmd_vel_to_px4_bridge.py`

**Özellikler:**
- ROS2 `/cmd_vel` → PX4 `TrajectorySetpoint` dönüşümü
- Offboard mode otomatik aktivasyonu
- PX4 arm komutu
- ENU → NED frame dönüşümü
- Velocity control mode

### 3. Launch Dosyası
**Dosya:** `src/enelsis_bringup/launch/autonomous_obstacle_stop.launch.py`

**İçerik:**
- Simple Obstacle Stop node
- CMD_VEL to PX4 Bridge node

---

## 📋 Kullanım Adımları

### 1. PX4 Parametreleri (QGC'de)

**QGC → Parameters → Search:**

1. **COM_RCL_EXCEPT** = `0` (RC loss exception - offboard için)
2. **COM_OBL_ACT** = `0` (Offboard loss action - dur)
3. **COM_OBL_RC_ACT** = `0` (Offboard loss RC action - dur)
4. **NAV_RCL_ACT** = `0` (RC loss navigation action - dur)

**ÖNEMLİ:** Offboard mode için RC loss exception'ı kapat!

### 2. PX4 Offboard Mode Hazırlığı

**QGC'de:**
- Flight Mode: **OFFBOARD** seçilebilir olmalı
- RC kumanda bağlı olmalı (safety için)
- PX4 arm edilmiş olmalı

### 3. Sistemi Başlat

**Terminal 1: Haritalama Sistemi**
```bash
bash baslat_sistem.sh
```

**Terminal 2: Otonom Kontrol**
```bash
cd ~/px4_lidar_slam_ws
source install/setup.bash
ros2 launch enelsis_bringup autonomous_obstacle_stop.launch.py
```

### 4. PX4'ü Offboard Mode'a Geçir

**QGC'de:**
1. Flight Mode'u **OFFBOARD** seç
2. PX4 arm et (eğer arm edilmemişse)
3. Robot otomatik olarak ileri gitmeye başlar

**VEYA Terminal'den:**
```bash
# PX4'ü arm et ve offboard mode'a geç
ros2 topic pub /fmu/in/vehicle_command px4_msgs/msg/VehicleCommand "{command: 400, param1: 1.0}" --once
ros2 topic pub /fmu/in/vehicle_command px4_msgs/msg/VehicleCommand "{command: 176, param1: 1, param2: 6}" --once
```

---

## 🔍 Test Senaryoları

### Test 1: Engel Yok
1. Robot başlat
2. Offboard mode'a geç
3. **Beklenen:** Robot düz ileri gider (0.1 m/s)

### Test 2: Engel Var
1. Robot başlat
2. Offboard mode'a geç
3. Robotun önüne engel koy (0.5 m mesafede)
4. **Beklenen:** Robot durur

### Test 3: Engel Kaldırıldı
1. Robot durmuş durumda
2. Engeli kaldır
3. **Beklenen:** Robot tekrar ileri gitmeye başlar

---

## ⚙️ Parametreler

### Simple Obstacle Stop

**Launch dosyasında veya runtime'da değiştirilebilir:**

```bash
# İleri hızı değiştir (daha yavaş)
ros2 param set /simple_obstacle_stop forward_speed 0.05

# Engel mesafesini değiştir (daha erken dur)
ros2 param set /simple_obstacle_stop obstacle_distance 0.8

# İleri açı aralığını değiştir (daha geniş)
ros2 param set /simple_obstacle_stop forward_angle_range 45.0
```

### CMD_VEL to PX4 Bridge

**Launch dosyasında veya runtime'da değiştirilebilir:**

```bash
# Minimum ileri hız
ros2 param set /cmd_vel_to_px4_bridge min_forward_speed 0.05

# Maximum ileri hız
ros2 param set /cmd_vel_to_px4_bridge max_forward_speed 0.3

# Offboard mode otomatik aktivasyonu
ros2 param set /cmd_vel_to_px4_bridge enable_offboard true
```

---

## 🔧 Sorun Giderme

### 1. PX4 Offboard Mode'a Geçmiyor

**Kontrol:**
```bash
# Offboard control mode yayınlanıyor mu?
ros2 topic echo /fmu/in/offboard_control_mode

# Trajectory setpoint yayınlanıyor mu?
ros2 topic echo /fmu/in/trajectory_setpoint

# Vehicle command yayınlanıyor mu?
ros2 topic echo /fmu/in/vehicle_command
```

**Çözüm:**
- PX4 parametrelerini kontrol et (COM_RCL_EXCEPT = 0)
- RC kumanda bağlı mı kontrol et
- PX4 arm edilmiş mi kontrol et

### 2. Robot Hareket Etmiyor

**Kontrol:**
```bash
# CMD_VEL yayınlanıyor mu?
ros2 topic echo /cmd_vel

# Scan geliyor mu?
ros2 topic echo /scan --once
```

**Çözüm:**
- LiDAR çalışıyor mu kontrol et
- Simple obstacle stop node çalışıyor mu kontrol et
- Engel tespiti yapılıyor mu kontrol et

### 3. Robot Engel Görünce Durmuyor

**Kontrol:**
```bash
# Scan mesafelerini kontrol et
ros2 topic echo /scan | grep ranges

# Obstacle detection log'larını kontrol et
ros2 topic echo /rosout | grep obstacle
```

**Çözüm:**
- Engel mesafesini artır (`obstacle_distance` parametresi)
- İleri açı aralığını genişlet (`forward_angle_range` parametresi)
- LiDAR kalibrasyonunu kontrol et

---

## 📊 Topic Akışı

```
LiDAR (/scan)
    ↓
Simple Obstacle Stop
    ↓
CMD_VEL (/cmd_vel)
    ↓
CMD_VEL to PX4 Bridge
    ↓
PX4 Topics:
  - /fmu/in/offboard_control_mode
  - /fmu/in/trajectory_setpoint
  - /fmu/in/vehicle_command
    ↓
PX4 Autopilot
    ↓
Robot Hareketi
```

---

## ⚠️ GÜVENLİK NOTLARI

1. **İlk test için:**
   - Robotu yüksek bir yere koyma
   - Engel mesafesini yüksek tut (0.8-1.0 m)
   - İleri hızı düşük tut (0.05-0.1 m/s)

2. **RC Kumanda:**
   - Her zaman RC kumanda bağlı olsun
   - Acil durumda RC ile kontrol edebilirsin
   - RC loss exception'ı kapat (COM_RCL_EXCEPT = 0)

3. **Offboard Mode:**
   - Offboard mode'da robot otomatik hareket eder
   - Her zaman gözlem altında tut
   - Acil durumda RC ile kontrol et

---

## 📝 Sonraki Adımlar

1. ✅ **Basit engel durdurma** (şu an)
2. ⏭️ **Engel etrafından dolaşma** (Navigation2 ile)
3. ⏭️ **Waypoint navigation** (hedef noktalara gitme)
4. ⏭️ **Return to launch** (başlangıç noktasına dönme)

---

## 🎯 Sonuç

✅ **Simple Obstacle Stop:** Düz git, engel görünce dur  
✅ **CMD_VEL to PX4 Bridge:** ROS2 komutlarını PX4'a gönder  
✅ **Launch Dosyası:** Tek komutla başlat

**Sistem hazır!** Build et ve test et:

```bash
cd ~/px4_lidar_slam_ws
colcon build --packages-select enelsis_px4_bridge enelsis_bringup --symlink-install
source install/setup.bash
ros2 launch enelsis_bringup autonomous_obstacle_stop.launch.py
```




