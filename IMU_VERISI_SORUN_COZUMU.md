# 🔧 IMU VERİSİ SORUNU ÇÖZÜMÜ

**Tarih:** 2025-12-25  
**Sorun:** IMU verisi gelmiyor, RViz'de araç hareket etmiyor, QGC'de IMU kilitlenmiş

---

## 🔍 SORUN TESPİTİ

### Mevcut Durum:
- ✅ uxrce_dds_client: **connected** (QGC'de)
- ✅ IMU bridge node: **çalışıyor** (`/px4_to_imu_bridge`)
- ✅ IMU bridge topic'lere subscribe oluyor
- ❌ **PX4 topic'lerinden veri gelmiyor!**
  - `/fmu/out/sensor_combined` → Veri gelmiyor
  - `/fmu/out/vehicle_attitude` → Veri gelmiyor
- ❌ `/imu/data` → Veri gelmiyor (PX4'ten veri gelmediği için)

---

## 🎯 OLASI NEDENLER

### 1. MicroXRCEAgent-PX4 Bağlantı Sorunu
**Neden:** Agent "connected" görünüyor ama topic'ler gelmiyor.

**Kontrol:**
```bash
# Agent çalışıyor mu?
ps aux | grep MicroXRCEAgent

# Agent log'larında hata var mı?
tail -30 ~/px4_lidar_slam_ws/logs/microxrce_agent.log
```

**Çözüm:** Agent'ı yeniden başlatmak

---

### 2. QoS Uyumsuzluğu
**Neden:** IMU bridge BEST_EFFORT kullanıyor ama PX4 topic'leri farklı QoS'te olabilir.

**Kontrol:**
```bash
# PX4 topic QoS kontrolü
ros2 topic info /fmu/out/sensor_combined -v
```

**Çözüm:** QoS profillerini eşleştirmek

---

### 3. PX4 Topic Yayınlamıyor
**Neden:** PX4 tarafında topic'ler yayınlanmıyor olabilir.

**Kontrol (QGC'de):**
```bash
# PX4'te topic durumu
uxrce_dds_client status
# Publications: 13 (outgoing) görünmeli
```

**Çözüm:** PX4'ü reboot etmek

---

## ✅ ÇÖZÜMLER

### Çözüm 1: Agent'ı Yeniden Başlat (Öncelikli)

```bash
cd ~/px4_lidar_slam_ws

# Agent'ı durdur
sudo pkill -f MicroXRCEAgent
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sleep 2

# Agent'ı yeniden başlat
bash baslat_sistem.sh
```

**VEYA sadece agent'ı:**
```bash
cd ~/px4_lidar_slam_ws
sudo nice -n -10 env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6 > logs/microxrce_agent.log 2>&1 &
sleep 20
```

---

### Çözüm 2: PX4'ü Reboot Et

**QGC → MAVLink Console → nsh:**
```bash
reboot
```

**30-60 saniye bekle** (reboot tamamlanana kadar)

**Kontrol:**
```bash
uxrce_dds_client status
# Beklenen: "Status: connected"
```

---

### Çözüm 3: QoS Kontrolü

**IMU bridge zaten BEST_EFFORT kullanıyor** (doğru).

**Kontrol:**
```bash
# PX4 topic QoS
ros2 topic info /fmu/out/sensor_combined -v

# Beklenen: BEST_EFFORT
```

**Eğer farklıysa:** IMU bridge QoS'ini güncelle (ama genelde BEST_EFFORT olmalı)

---

### Çözüm 4: Topic Yayın Kontrolü

**QGC'de kontrol:**
```bash
uxrce_dds_client status
```

**Beklenen:**
```
Topics:
  Publications: 13 (outgoing) ✅
  Subscriptions: 13 (incoming) ✅
Data rates:
  TX: >0 B/s ✅
  RX: >0 B/s ✅
```

**Eğer TX: 0 B/s ise:** PX4 topic'leri yayınlamıyor, reboot gerekli

---

## 🧪 TEST

### Test 1: PX4 Topic Kontrolü
```bash
source /opt/ros/humble/setup.bash
source ~/px4_lidar_slam_ws/install/setup.bash

# PX4 topic'leri geliyor mu?
ros2 topic list | grep fmu/out

# sensor_combined verisi geliyor mu?
timeout 3 ros2 topic hz /fmu/out/sensor_combined
```

**Beklenen:** ≥50 Hz

---

### Test 2: IMU Bridge Kontrolü
```bash
# IMU bridge çalışıyor mu?
ros2 node list | grep px4_to_imu_bridge

# /imu/data verisi geliyor mu?
timeout 3 ros2 topic hz /imu/data
```

**Beklenen:** ≥50 Hz

---

### Test 3: Agent Log Kontrolü
```bash
# Agent log'larında hata var mı?
tail -30 ~/px4_lidar_slam_ws/logs/microxrce_agent.log | grep -i "error\|fail\|timeout"
```

**Beklenen:** Hata yok

---

## 📋 CHECKLIST

- [ ] **MicroXRCEAgent çalışıyor** ✅
- [ ] **Agent log'larında hata yok** ✅
- [ ] **PX4 topic'leri geliyor** (`/fmu/out/sensor_combined`) ❌
- [ ] **IMU bridge çalışıyor** ✅
- [ ] **/imu/data topic'i yayınlanıyor** ❌
- [ ] **QGC'de uxrce_dds_client connected** ✅

---

## ⚠️ ÖNEMLİ NOTLAR

1. **uxrce_dds_client "connected" ama topic'ler gelmiyor:**
   - Agent-PX4 handshake tamamlanmamış olabilir
   - Agent'ı yeniden başlatmak gerekebilir

2. **PX4 topic'leri gelmiyor:**
   - PX4'ü reboot etmek gerekebilir
   - Agent'ı yeniden başlatmak gerekebilir

3. **IMU bridge çalışıyor ama veri yok:**
   - PX4 topic'lerinden veri gelmediği için
   - Önce PX4 topic'lerini düzeltmek gerekli

---

## 🎯 SONUÇ

**Sorun:** PX4 topic'lerinden veri gelmiyor!

**Çözüm:**
1. Agent'ı yeniden başlat
2. PX4'ü reboot et
3. Topic'leri kontrol et

---

**Son Güncelleme:** 2025-12-25  
**Durum:** IMU verisi sorunu çözüm rehberi hazır
