# 🔧 MicroXRCEAgent Bağlantı Sorunu - "disconnected" Durumu

**Tarih:** 2025-12-23  
**Sorun:** QGC'de "Running, disconnected", PC'de process'ler T (stopped) durumunda

---

## 🔍 SORUN TESPİTİ

### QGC Durumu:
```
INFO  [uxrce_dds_client] Running, disconnected  ❌
INFO  [uxrce_dds_client] Using transport:     serial  ✅
INFO  [uxrce_dds_client] timesync converged: false  ❌
```

**Analiz:**
- ✅ PX4 SERIAL modunda çalışıyor (doğru)
- ❌ PC'den bağlantı kurulamıyor
- ❌ Process'ler T (stopped) durumunda

### PC Durumu:
- Port: `/dev/px4_telem2` → `/dev/ttyUSB2` ✅
- Komut syntax: Doğru ✅
- Process'ler: T (stopped) ❌

---

## ✅ ÇÖZÜM ADIMLARI

### 1. Eski Process'leri Temizle

```bash
sudo pkill -9 -f MicroXRCEAgent
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sudo fuser -k /dev/ttyUSB2 2>/dev/null || true
sleep 2
```

### 2. Port Kontrolü

```bash
# Port'u kontrol et
ls -la /dev/px4_telem2
readlink -f /dev/px4_telem2
# Beklenen: /dev/ttyUSB2

# Port erişim testi
sudo stty -F /dev/ttyUSB2 921600
# Hata yoksa port erişilebilir
```

### 3. Agent'ı Manuel Test Et (Foreground)

**Hataları görmek için foreground'da çalıştır:**

```bash
cd ~/px4_lidar_slam_ws
bash test_agent_manuel.sh
```

**VEYA direkt komut:**
```bash
sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6
```

**Beklenen:** Hata mesajı yok, "running..." görünmeli

### 4. Agent'ı Otomatik Başlat

```bash
cd ~/px4_lidar_slam_ws
bash agent_baglanti_coz.sh
```

Bu script:
- Process'leri temizler
- Port'u kontrol eder
- Agent'ı başlatır
- Log'u gösterir
- Bağlantıyı kontrol eder

---

## 🔍 OLASI SORUNLAR VE ÇÖZÜMLERİ

### Sorun 1: Process'ler T (stopped) Durumunda

**Neden:**
- Port'a erişim sorunu
- Port başka process tarafından kullanılıyor
- Sudo izinleri yetersiz

**Çözüm:**
```bash
# Port'u kontrol et
lsof /dev/ttyUSB2

# Port'u temizle
sudo fuser -k /dev/ttyUSB2

# Agent'ı yeniden başlat
sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6
```

### Sorun 2: "Permission denied" Hatası

**Çözüm:**
```bash
# Kullanıcıyı dialout grubuna ekle
sudo usermod -a -G dialout $USER

# Logout/login yap veya:
newgrp dialout

# Port izinlerini kontrol et
ls -la /dev/ttyUSB2
# Beklenen: crw-rw-rw- veya crw-rw----
```

### Sorun 3: Port Bulunamıyor

**Çözüm:**
```bash
# Tüm USB port'larını listele
ls -la /dev/ttyUSB*

# Symlink'i kontrol et
ls -la /dev/px4_telem2
readlink -f /dev/px4_telem2

# UDEV kurallarını yeniden yükle
sudo udevadm control --reload-rules
sudo udevadm trigger
```

### Sorun 4: Komut Çalışmıyor

**Kontrol:**
```bash
# MicroXRCEAgent bulunuyor mu?
which MicroXRCEAgent

# Komut syntax'ı doğru mu?
MicroXRCEAgent --help

# Library path doğru mu?
export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6
```

---

## 📋 DOĞRU KOMUT FORMATI

### Temel Komut:
```bash
sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6
```

### Library Path ile:
```bash
sudo env LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6
```

### Arka Planda (Log ile):
```bash
sudo env LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6 > /tmp/agent.log 2>&1 &
```

### Direkt Port ile (Symlink çalışmıyorsa):
```bash
sudo MicroXRCEAgent serial --dev /dev/ttyUSB2 -b 921600 -v 6
```

---

## 🚀 HIZLI ÇÖZÜM

```bash
cd ~/px4_lidar_slam_ws

# 1. Temizlik
sudo pkill -9 -f MicroXRCEAgent
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sleep 2

# 2. Port kontrolü
ls -la /dev/px4_telem2
readlink -f /dev/px4_telem2

# 3. Agent'ı başlat (foreground - hataları görmek için)
export LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH"
sudo env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6
```

**VEYA otomatik script:**
```bash
bash agent_baglanti_coz.sh
```

---

## 🔍 DOĞRULAMA

### 1. Agent Çalışıyor mu?
```bash
ps aux | grep MicroXRCEAgent
# Process görünmeli, "T" (stopped) OLMAMALI
```

### 2. Port Kullanılıyor mu?
```bash
lsof /dev/ttyUSB2
# MicroXRCEAgent görünmeli
```

### 3. PX4 Topic'leri Geliyor mu?
```bash
ros2 topic list | grep fmu
# Topic'ler görünmeli
```

### 4. QGC Durumu
```bash
# QGC → MAVLink Console → nsh
uxrce_dds_client status
# Beklenen: "Running, connected"
```

---

## ⚠️ ÖNEMLİ NOTLAR

1. **Sudo Gerekli:** MicroXRCEAgent port'a erişmek için sudo gerektirir
2. **Library Path:** Bazen `LD_LIBRARY_PATH` ayarlanması gerekir
3. **Port Erişimi:** Port'un başka bir process tarafından kullanılmadığından emin olun
4. **Process State:** Process "T" (stopped) durumunda OLMAMALI, "S" (sleeping) veya "R" (running) olmalı

---

**Son Güncelleme:** 2025-12-23  
**Durum:** ✅ Çözüm script'leri hazır


