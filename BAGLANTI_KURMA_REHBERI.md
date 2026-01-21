# 🔧 PX4-MicroXRCEAgent Bağlantı Kurma Rehberi

**Tarih:** 2025-12-23  
**Durum:** Her iki taraf çalışıyor ama bağlantı kurulmuyor

---

## 🔍 MEVCUT DURUM

### QGC Durumu:
```
INFO  [uxrce_dds_client] init serial /dev/ttyS2 @ 921600 baud  ✅
INFO  [uxrce_dds_client] Running, disconnected  ❌
INFO  [uxrce_dds_client] Using transport:     serial  ✅
```

### PC Durumu:
```
MicroXRCEAgent running (fd: 3)  ✅
Port: /dev/ttyUSB2  ✅
Baudrate: 921600  ✅
```

**Sorun:** İki taraf da çalışıyor ama bağlantı kurulmuyor!

---

## ✅ DOĞRU BAŞLATMA SIRASI

### 1. Her İki Tarafı da Durdur

**QGC'de:**
```bash
nsh
uxrce_dds_client stop
```

**PC'de:**
```bash
sudo pkill -9 -f MicroXRCEAgent
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sleep 2
```

### 2. Port'u Temizle

```bash
sudo fuser -k /dev/ttyUSB2 2>/dev/null || true
sleep 2
```

### 3. PX4 Tarafını Başlat (ÖNCE!)

**QGC → MAVLink Console → nsh:**
```bash
uxrce_dds_client start -t serial -d /dev/ttyS2 -b 921600
uxrce_dds_client status
```

**Beklenen:**
```
INFO  [uxrce_dds_client] init serial /dev/ttyS2 @ 921600 baud
INFO  [uxrce_dds_client] Using transport:     serial  ✅
```

### 4. PC Tarafını Başlat (SONRA!)

**PC'de:**
```bash
cd ~/px4_lidar_slam_ws
export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6
```

**VEYA script ile:**
```bash
bash agent_baglanti_coz.sh
```

### 5. Bekle ve Kontrol Et

**15-20 saniye bekle** (bağlantı kurulması için)

**QGC'de kontrol:**
```bash
uxrce_dds_client status
# Beklenen: "Running, connected" ✅
```

**PC'de kontrol:**
```bash
ros2 topic list | grep fmu
# Topic'ler gelmeli ✅
```

---

## 🔧 SORUN GİDERME

### Sorun 1: Hala "disconnected"

**Kontrol Listesi:**
1. ✅ Her iki taraf da çalışıyor mu?
2. ✅ Port'lar doğru mu? (QGC: `/dev/ttyS2`, PC: `/dev/ttyUSB2`)
3. ✅ Baudrate'ler aynı mı? (her ikisi de `921600`)
4. ✅ Başlatma sırası doğru mu? (PX4 önce, PC sonra)

**Çözüm:**
```bash
# 1. Her iki tarafı durdur
# QGC: uxrce_dds_client stop
# PC: sudo pkill -9 -f MicroXRCEAgent

# 2. Port'u temizle
sudo fuser -k /dev/ttyUSB2

# 3. PX4'ü önce başlat (QGC'de)
uxrce_dds_client start -t serial -d /dev/ttyS2 -b 921600

# 4. 5 saniye bekle

# 5. PC'yi sonra başlat
bash agent_baglanti_coz.sh
```

### Sorun 2: "Using transport: udp"

**Neden:** Yanlış komut kullanılmış

**Çözüm:**
```bash
# QGC'de:
uxrce_dds_client stop
uxrce_dds_client start -t serial -d /dev/ttyS2 -b 921600
# -t serial parametresi MUTLAKA olmalı!
```

### Sorun 3: Agent T (stopped) Durumunda

**Neden:** Port erişim sorunu

**Çözüm:**
```bash
# Port izinlerini kontrol et
ls -la /dev/ttyUSB2

# Kullanıcıyı dialout grubuna ekle
sudo usermod -a -G dialout $USER
newgrp dialout

# Agent'ı yeniden başlat
bash test_agent_manuel.sh
```

---

## 📋 HIZLI ÇÖZÜM SCRIPT'İ

```bash
cd ~/px4_lidar_slam_ws
bash baglanti_kurma_coz.sh
```

Bu script:
1. Her iki tarafı durdurur
2. Port'u temizler
3. QGC'de başlatmanızı ister
4. PC'de başlatır
5. Bağlantıyı kontrol eder

---

## 🎯 ÖNEMLİ NOTLAR

1. **Başlatma Sırası:** PX4 önce, PC sonra başlatılmalı
2. **Bekleme Süresi:** Bağlantı kurulması için 15-20 saniye bekleyin
3. **Port Uyumu:** QGC: `/dev/ttyS2`, PC: `/dev/ttyUSB2` (aynı fiziksel bağlantı)
4. **Baudrate Uyumu:** Her ikisi de `921600` olmalı

---

## 📊 DOĞRULAMA

### QGC'de:
```bash
uxrce_dds_client status
# Beklenen:
#   Running, connected  ✅
#   Using transport:     serial  ✅
#   timesync converged: true  ✅
```

### PC'de:
```bash
# Agent çalışıyor mu?
ps aux | grep MicroXRCEAgent
# Process görünmeli, "T" (stopped) OLMAMALI

# PX4 topic'leri geliyor mu?
ros2 topic list | grep fmu
# Topic'ler görünmeli: /fmu/out/vehicle_attitude, /fmu/out/sensor_combined vb.
```

---

**Son Güncelleme:** 2025-12-23  
**Durum:** ✅ Rehber hazır


