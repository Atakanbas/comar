# 🔧 QGC ÇAKIŞMASI ÇÖZÜMÜ - FİNAL

**Tarih:** 2025-12-25  
**Sorun:** QGC açılınca sistem bozuluyor, veriler sarı/kırmızı geliyor, QGC kapanıyor

---

## 🔍 SORUN ANALİZİ

### Port Durumu (ÇAKIŞMA YOK!)
- **QGC:** `/dev/ttyACM0` (Pixhawk USB) ✅
- **MicroXRCEAgent:** `/dev/px4_telem2` → `/dev/ttyUSB1` (TTL) ✅
- **YDLIDAR:** `/dev/ydlidar_g2` → `/dev/ttyUSB1` (USB) ✅

**Port çakışması YOK!** Ama kaynak çakışması var.

---

## 🎯 OLASI NEDENLER

### 1. PX4 Kaynak Tükenmesi
**Neden:** QGC PX4'ten çok fazla veri çekiyor → MicroXRCEAgent veri alamıyor

**Belirtiler:**
- QGC açılınca veriler sarı/kırmızı geliyor
- PX4 topic'leri gelmiyor veya düşük Hz
- TTL LED mavi yanıp sönüyor (handshake tamamlanmamış)

### 2. MAV_1_CONFIG Yanlış
**Neden:** TELEM2'de MAVLink açıksa QGC TELEM2'ye bağlanmaya çalışabilir

**Çözüm:** `MAV_1_CONFIG = 0` (TELEM2'de MAVLink kapalı)

### 3. QGC Veri Hızı Çok Yüksek
**Neden:** QGC çok fazla veri çekerse PX4 kaynakları tükenir

**Çözüm:** QGC veri hızını düşürmek

---

## ✅ ÇÖZÜMLER

### Çözüm 1: QGC Parametreleri (KRİTİK!)

**QGC → Parameters:**

1. **MAV_1_CONFIG = 0** ✅
   - TELEM2'de MAVLink kapalı
   - QGC TELEM2'ye bağlanmaya çalışmaz

2. **UXRCE_DDS_CFG = 102** ✅
   - TELEM2 portu
   - uXRCE-DDS için ayrılmış

3. **SER_TEL2_BAUD = 921600** ✅
   - MicroXRCEAgent ile aynı baudrate

---

### Çözüm 2: QGC Veri Hızını Düşür

**QGC → Settings → Comm Links:**

1. **Data Rate:** `57600` veya `115200` (düşük)
2. **Heartbeat Rate:** `1 Hz` (düşük)
3. **Auto Connect:** Açık (yeniden bağlanma için)

**Neden:** QGC çok fazla veri çekerse PX4 kaynakları tükenir, MicroXRCEAgent veri alamaz.

---

### Çözüm 3: QGC Sadece USB Kullan

**QGC → Settings → Comm Links:**

- QGC **sadece** `/dev/ttyACM0` (USB) üzerinden bağlanmalı
- TELEM2 portunu QGC'de **devre dışı bırak**

**Kontrol:**
```bash
# QGC açıkken port kullanımını kontrol et
lsof /dev/ttyACM0 /dev/px4_telem2 2>&1

# QGC sadece ttyACM0 kullanmalı, px4_telem2 kullanmamalı
```

---

### Çözüm 4: Agent Handshake Süresini Artır

**baslat_sistem.sh güncellendi:**
- Agent bekleme süresi: 15 → 20 saniye
- Topic kontrolü için ek 5 saniye bekleme
- Toplam: 25 saniye (handshake tamamlanması için)

---

## 🧪 TEST

### Test 1: QGC Kapalı
```bash
# QGC'yi kapat
pkill -f QGroundControl

# Sistem başlat
bash baslat_sistem.sh

# IMU verisi kontrol
ros2 topic hz /imu/data_cov
```

**Beklenen:** IMU verisi düzgün gelmeli (≥50 Hz), beyaz renkte

---

### Test 2: QGC Açık (Doğru Ayarlarla)
```bash
# 1. QGC'yi aç (USB bağlantısı)
# 2. QGC → Parameters → MAV_1_CONFIG = 0
# 3. QGC → Settings → Comm Links → Data Rate: 57600
# 4. Sistem başlat
bash baslat_sistem.sh

# 5. IMU verisi kontrol
ros2 topic hz /imu/data_cov
```

**Beklenen:** IMU verisi düzgün gelmeli (≥50 Hz), beyaz renkte (sarı/kırmızı değil)

---

## 📋 CHECKLIST

- [ ] **MAV_1_CONFIG = 0** (TELEM2'de MAVLink kapalı)
- [ ] **UXRCE_DDS_CFG = 102** (TELEM2)
- [ ] **SER_TEL2_BAUD = 921600**
- [ ] **QGC Data Rate:** 57600 (düşük)
- [ ] **QGC Heartbeat Rate:** 1 Hz (düşük)
- [ ] **QGC sadece USB kullanıyor** (TELEM2 değil)
- [ ] **Agent handshake süresi:** 20 saniye (artırıldı)

---

## ⚠️ ÖNEMLİ NOTLAR

1. **Port çakışması yok:** QGC `/dev/ttyACM0`, MicroXRCEAgent `/dev/px4_telem2` kullanıyor
2. **Ama kaynak çakışması var:** QGC PX4'ten veri çekerken MicroXRCEAgent veri alamayabilir
3. **Çözüm:** QGC veri hızını düşür, MAV_1_CONFIG = 0

---

**Son Güncelleme:** 2025-12-25  
**Durum:** QGC çakışması çözüm rehberi hazır

