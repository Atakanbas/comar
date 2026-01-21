# 🔧 IMU Verisi Sorunu - Final Çözüm

**Tarih:** 2025-12-25  
**Sorun:** PX4 bağlantısı var ama IMU verisi gelmiyor, RViz'de araç hareket etmiyor

---

## 🔍 SORUN TESPİTİ

### Mevcut Durum:
```
PX4 uxrce_dds_client: ✅ Connected
Veri alışverişi: ✅ TX: 2358 B/s, RX: 1508 B/s
MicroXRCEAgent: ❌ Çok fazla process (hepsi T - stopped)
ROS2 topic'leri: ❌ /fmu/out/* topic'leri yok
IMU verisi: ❌ /imu/data topic'i yok
RViz: ❌ Araç hareket etmiyor
```

**Sorun:** Çok fazla Agent process'i var ve hepsi durdurulmuş (stopped) durumda!

---

## ✅ ÇÖZÜM

### Yöntem 1: Otomatik Script (Önerilen)

```bash
cd ~/px4_lidar_slam_ws
bash temizle_ve_baslat.sh
```

Bu script:
1. Tüm Agent process'lerini durdurur
2. ROS2 launch'ı durdurur
3. Port'ları temizler
4. Sistemi yeniden başlatır (`baslat_sistem.sh`)

---

### Yöntem 2: Manuel Temizleme

```bash
# 1. Tüm Agent'ları durdur
sudo pkill -9 -f MicroXRCEAgent
sudo killall -9 MicroXRCEAgent 2>/dev/null || true
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sleep 2

# 2. ROS2 launch'ı durdur
pkill -f "ros2 launch"
pkill -f "ydlidar_ros2_driver_node"
pkill -f "px4_to_imu_bridge"
sleep 2

# 3. Port'ları temizle
sudo fuser -k /dev/ydlidar_g2 2>/dev/null || true
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sleep 2

# 4. Sistemi yeniden başlat
cd ~/px4_lidar_slam_ws
bash baslat_sistem.sh
```

---

## 🧪 KONTROL

### 1. Agent Durumu
```bash
ps aux | grep MicroXRCEAgent | grep -v grep
```

**Beklenen:**
- Sadece 1 Agent process görünmeli ✅
- Durum "R" (running) olmalı ✅
- Durum "T" (stopped) olmamalı ❌

---

### 2. PX4 Topic'leri
```bash
source /opt/ros/humble/setup.bash
source ~/px4_lidar_slam_ws/install/setup.bash
ros2 topic list | grep fmu/out
```

**Beklenen:**
- En az 5-10 PX4 topic'i görünmeli ✅
- `/fmu/out/sensor_combined` olmalı ✅
- `/fmu/out/vehicle_attitude` olmalı ✅

---

### 3. IMU Verisi
```bash
ros2 topic hz /imu/data
```

**Beklenen:** ≥50 Hz

---

### 4. RViz'de Araç Hareketi
- Pixhawk'ı oynat
- RViz'de araç hareket etmeli ✅

---

## ⚠️ ÖNEMLİ NOTLAR

1. **Agent Process Sayısı:**
   - Sadece 1 Agent process olmalı ✅
   - Birden fazla Agent process çakışmaya neden olur ❌

2. **Agent Durumu:**
   - "R" (running) → Topic'ler gelir ✅
   - "T" (stopped) → Topic'ler gelmez ❌

3. **Handshake Süresi:**
   - Agent başlatıldıktan sonra 20-30 saniye bekle
   - Bu süre içinde PX4 ile handshake tamamlanır

4. **PX4 Parametreleri:**
   - `UXRCE_DDS_CFG = 102` (TELEM2)
   - `SER_TEL2_BAUD = 921600`
   - `MAV_1_CONFIG = 0` (TELEM2'de MAVLink kapalı)
   - `UXRCE_DDS_DOM_ID = 0`

---

## 🎯 SONUÇ

**Sorun:** Çok fazla Agent process'i (hepsi stopped)  
**Çözüm:** Tüm agent'ları temizle ve yeniden başlat

**Adımlar:**
1. `bash temizle_ve_baslat.sh` (otomatik)
2. VEYA manuel temizleme (yukarıdaki komutlar)
3. 30 saniye bekle (handshake + discovery)
4. Topic'leri kontrol et: `ros2 topic list | grep fmu/out`

---

**Son Güncelleme:** 2025-12-25  
**Durum:** IMU verisi sorunu final çözüm rehberi hazır
