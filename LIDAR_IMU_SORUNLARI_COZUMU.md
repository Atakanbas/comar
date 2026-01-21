# 🔧 Lidar ve IMU Sorunları Çözümü

**Tarih:** 2025-12-17  
**Sorunlar:**
1. Lidar çöküyor - "Device is not open" hatası
2. Script durunca lidar process'i durmuyor
3. IMU bağlantısı yok

---

## ✅ YAPILAN DEĞİŞİKLİKLER

### 1. Script Cleanup İyileştirildi

**Önceki Durum:**
- `pkill -f` kullanılıyordu (yumuşak kill)
- Bazı process'ler durmuyordu
- Port'lar temizlenmiyordu

**Yeni Durum:**
- `pkill -9 -f` kullanılıyor (hard kill - tüm process'ler kesinlikle duruyor)
- Tüm ROS2 node'ları öldürülüyor:
  - `ydlidar_ros2_driver_node`
  - `rf2o_laser_odometry`
  - `px4_to_imu_bridge`
  - `ekf_filter_node`
  - `slam_toolbox`
  - `robot_state_publisher`
  - `rviz2`
- Port'lar temizleniyor: `fuser -k`

**Dosyalar:**
- `baslat_sistem.sh` - `cleanup()` fonksiyonu
- `durdur_sistem.sh` - Tüm node'ları öldürme

### 2. IMU Bağlantı Kontrolü Eklendi

**Önceki Durum:**
- MicroXRCEAgent başlatılıyordu ama PX4 bağlantısı kontrol edilmiyordu
- IMU bağlantısı yoksa sessizce çalışmaya devam ediyordu

**Yeni Durum:**
- MicroXRCEAgent başladıktan sonra 5 saniye bekleniyor
- PX4 topic'leri kontrol ediliyor (`/fmu/out/*`, `/imu/*`)
- Topic'ler yoksa uyarı veriliyor ve çözüm önerileri sunuluyor

**Kontrol:**
```bash
PX4_TOPICS=$(timeout 2 ros2 topic list 2>/dev/null | grep -E "fmu/out|imu" || echo "")
```

---

## 🔍 SORUN GİDERME

### 1. Lidar Çöküyor - "Device is not open"

**Neden:**
- Port başka bir process tarafından kullanılıyor
- Lidar fiziksel olarak bağlı değil
- UDEV kuralları yanlış

**Çözüm:**
```bash
# 1. Port'u kontrol et
ls -l /dev/ydlidar_g2

# 2. Port'u kullanan process'leri öldür
sudo fuser -k /dev/ydlidar_g2

# 3. Lidar'ı fiziksel olarak çıkar-tak yap

# 4. UDEV kurallarını kontrol et
bash udev_olustur_manuel.sh
```

**Auto-reconnect:**
- `ydlidar_g2.yaml` içinde `auto_reconnect: true` zaten var
- Lidar çökerse otomatik olarak yeniden bağlanmaya çalışır

### 2. Script Durunca Lidar Durmuyor

**Önceki Sorun:**
- `pkill -f` yumuşak kill - bazı process'ler durmuyordu
- Child process'ler öldürülmüyordu

**Çözüm:**
- `pkill -9 -f` hard kill kullanılıyor
- Tüm ROS2 node'ları ayrı ayrı öldürülüyor
- Port'lar temizleniyor

**Manuel Durdurma:**
```bash
# Script ile
bash durdur_sistem.sh

# Veya manuel
pkill -9 -f "ydlidar_ros2_driver_node"
pkill -9 -f "ros2 launch"
sudo fuser -k /dev/ydlidar_g2
```

### 3. IMU Bağlantısı Yok

**Neden:**
- MicroXRCEAgent çalışmıyor
- PX4 parametreleri yanlış
- PX4 reboot edilmemiş
- Serial port bağlantısı yok

**Çözüm:**
```bash
# 1. MicroXRCEAgent çalışıyor mu?
ps aux | grep MicroXRCEAgent

# 2. PX4 topic'leri var mı?
ros2 topic list | grep fmu

# 3. MicroXRCEAgent log'unu kontrol et
tail -f ~/px4_lidar_slam_ws/logs/microxrce_agent.log

# 4. PX4 parametrelerini kontrol et (QGroundControl)
#    - UXRCE_DDS_CFG = 102 (TELEM2)
#    - SER_TEL2_BAUD = 921600
#    - MAV_1_CONFIG = 0 (Disable)
#    - UXRCE_DDS_DOM_ID = 0

# 5. Pixhawk'ı reboot et (QGroundControl'den veya fiziksel olarak)
```

**Test:**
```bash
# MicroXRCEAgent'ı manuel başlat
sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6

# Başka bir terminal'de topic'leri kontrol et
ros2 topic list | grep fmu
ros2 topic echo /fmu/out/sensor_combined --once
```

---

## 🚀 KULLANIM

### Başlatma
```bash
cd ~/px4_lidar_slam_ws
bash baslat_sistem.sh
```

**Beklenen Çıktı:**
- ✓ /dev/ydlidar_g2 bulundu
- ✓ /dev/px4_telem2 bulundu
- ✓ MicroXRCEAgent başlatıldı
- ✓ PX4 topic'leri bulundu (veya uyarı)
- ✓ ROS2 Launch başlatıldı

### Durdurma
```bash
# Script ile (önerilen)
bash durdur_sistem.sh

# Veya Ctrl+C (script içinde)
```

**Beklenen Çıktı:**
- ✓ MicroXRCEAgent durduruldu
- ✓ ROS2 launch durduruldu
- ✓ YDLIDAR driver durduruldu
- ✓ Port'lar temizlendi

---

## ⚠️ ÖNEMLİ NOTLAR

1. **Lidar Port'u:**
   - `/dev/ydlidar_g2` SABİT - değiştirilmeyecek!
   - UDEV kuralı ile `/dev/ttyUSB1`'e symlink

2. **PX4 TELEM2 Port'u:**
   - `/dev/px4_telem2` SABİT - değiştirilmeyecek!
   - UDEV kuralı ile `/dev/ttyUSB0`'a symlink

3. **IMU Bağlantısı:**
   - MicroXRCEAgent çalışmalı
   - PX4 parametreleri doğru olmalı
   - Pixhawk reboot edilmeli

4. **Script Cleanup:**
   - Ctrl+C ile durdurulduğunda tüm process'ler temizleniyor
   - Port'lar serbest bırakılıyor

---

**Son Güncelleme:** 2025-12-17  
**Durum:** ✅ Düzeltildi, test edilmeyi bekliyor

