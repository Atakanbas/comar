# 🔧 IMU VERİSİ SORUNU - PUBLISHER COUNT: 0

**Tarih:** 2025-12-25  
**Sorun:** PX4 topic'lerinde Publisher count: 0, IMU verisi gelmiyor

---

## 🔍 SORUN TESPİTİ

### Mevcut Durum:
- ✅ uxrce_dds_client: **connected** (QGC'de)
- ✅ MicroXRCEAgent: **çalışıyor**
- ✅ Agent log'larında veri alışverişi var (send_message, recv_message)
- ❌ **PX4 topic'lerinde Publisher count: 0**
- ❌ **sensor_combined verisi gelmiyor**
- ❌ **/imu/data verisi gelmiyor**

### Sorun:
**Agent PX4 ile haberleşiyor ama ROS2 DDS domain'ine topic'leri yayınlamıyor!**

Bu, Agent'ın PX4'ten veri aldığı ama ROS2 DDS domain'ine yayınlamadığı anlamına geliyor.

---

## 🎯 OLASI NEDENLER

### 1. Agent-PX4 Handshake Tamamlanmamış
**Neden:** Agent PX4 ile bağlantı kurmuş ama topic discovery tamamlanmamış.

**Kontrol:**
```bash
# QGC → MAVLink Console → nsh
uxrce_dds_client status
```

**Beklenen:**
```
Status: connected
Publications: 13 (outgoing)  ✅
TX: >0 B/s  ✅
```

**Eğer TX: 0 B/s ise:** PX4 topic'leri yayınlamıyor, reboot gerekli

---

### 2. Agent ROS2 DDS Domain'ine Bağlanamıyor
**Neden:** Agent ROS2 DDS domain'ini algılayamıyor veya bağlanamıyor.

**Kontrol:**
```bash
# ROS_DOMAIN_ID kontrolü
echo $ROS_DOMAIN_ID
# Beklenen: Ayarlanmamış (varsayılan: 0) veya 0

# PX4 UXRCE_DDS_DOM_ID kontrolü (QGC'de)
# QGC → Parameters → UXRCE_DDS_DOM_ID = 0 olmalı
```

**Çözüm:** Domain ID'lerin eşleştiğinden emin olun (0)

---

### 3. Agent Topic Discovery Çalışmıyor
**Neden:** Agent PX4'ten topic'leri keşfedemiyor veya ROS2'ye yayınlamıyor.

**Kontrol:**
```bash
# Agent log'larında topic discovery mesajları var mı?
tail -50 ~/px4_lidar_slam_ws/logs/microxrce_agent.log | grep -i "topic\|discovery"
```

**Çözüm:** Agent'ı yeniden başlatmak

---

### 4. PX4 Topic'leri Yayınlanmıyor
**Neden:** PX4 tarafında topic'ler yayınlanmıyor.

**Kontrol:**
```bash
# QGC → MAVLink Console → nsh
uxrce_dds_client status
```

**Beklenen:**
```
Publications: 13 (outgoing)  ✅
TX: >0 B/s  ✅
```

**Eğer TX: 0 B/s ise:** PX4'ü reboot etmek gerekli

---

## ✅ ÇÖZÜMLER

### Çözüm 1: Agent'ı Yeniden Başlat (Öncelikli)

```bash
cd ~/px4_lidar_slam_ws

# 1. Agent'ı durdur
sudo pkill -9 -f MicroXRCEAgent
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sleep 3

# 2. Agent'ı yeniden başlat
bash baslat_sistem.sh
```

**VEYA sadece agent'ı:**
```bash
cd ~/px4_lidar_slam_ws
sudo nice -n -10 env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6 > logs/microxrce_agent.log 2>&1 &
sleep 30  # Handshake için daha uzun bekle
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
# Beklenen: "Status: connected", "Publications: 13", "TX: >0 B/s"
```

---

### Çözüm 3: Domain ID Kontrolü

**ROS2 tarafı:**
```bash
# ROS_DOMAIN_ID kontrolü (varsayılan: 0)
echo $ROS_DOMAIN_ID
```

**PX4 tarafı (QGC'de):**
```
QGC → Parameters → UXRCE_DDS_DOM_ID = 0
```

**Eşleşmeli!** (0 = 0)

---

### Çözüm 4: Agent Log Kontrolü

```bash
# Agent log'larında hata var mı?
tail -50 ~/px4_lidar_slam_ws/logs/microxrce_agent.log | grep -iE "error|fail|timeout|disconnect"
```

**Beklenen:** Hata yok

---

## 🧪 TEST

### Test 1: Publisher Kontrolü
```bash
source /opt/ros/humble/setup.bash
source ~/px4_lidar_slam_ws/install/setup.bash

# Publisher count kontrolü
ros2 topic info /fmu/out/sensor_combined
```

**Beklenen:** `Publisher count: 1` (veya >0)

---

### Test 2: Veri Kontrolü
```bash
# sensor_combined verisi geliyor mu?
timeout 3 ros2 topic hz /fmu/out/sensor_combined
```

**Beklenen:** ≥50 Hz

---

### Test 3: IMU Verisi
```bash
# /imu/data verisi geliyor mu?
timeout 3 ros2 topic hz /imu/data
```

**Beklenen:** ≥50 Hz

---

## 📋 CHECKLIST

- [ ] **MicroXRCEAgent çalışıyor** ✅
- [ ] **Agent log'larında hata yok** ✅
- [ ] **PX4 uxrce_dds_client: connected** ✅
- [ ] **PX4 Publications: 13 (outgoing)** ❓
- [ ] **PX4 TX: >0 B/s** ❓
- [ ] **ROS2 Publisher count > 0** ❌
- [ ] **sensor_combined verisi geliyor** ❌
- [ ] **/imu/data verisi geliyor** ❌

---

## ⚠️ ÖNEMLİ NOTLAR

1. **Publisher count: 0 = Agent topic'leri yayınlamıyor**
   - Agent PX4 ile haberleşiyor ama ROS2'ye yayınlamıyor
   - Agent'ı yeniden başlatmak gerekebilir

2. **PX4 TX: 0 B/s = PX4 topic'leri yayınlamıyor**
   - PX4'ü reboot etmek gerekebilir

3. **Domain ID eşleşmeli:**
   - ROS2: ROS_DOMAIN_ID (varsayılan: 0)
   - PX4: UXRCE_DDS_DOM_ID = 0

4. **Handshake süresi:**
   - Agent başlatıldıktan sonra 30 saniye beklemek gerekebilir
   - Topic discovery zaman alabilir

---

## 🎯 SONUÇ

**Sorun:** Agent PX4 ile haberleşiyor ama ROS2 DDS domain'ine topic'leri yayınlamıyor!

**Çözüm:**
1. Agent'ı yeniden başlat
2. PX4'ü reboot et
3. 30 saniye bekle (handshake için)
4. Publisher kontrolü yap

---

**Son Güncelleme:** 2025-12-25  
**Durum:** Publisher count: 0 sorunu çözüm rehberi hazır

