# 🔧 QGC KAPANMA SORUNU ÇÖZÜMÜ

## 🔍 Sorun Analizi

**Problem:** `uxrce_dds_client` başlatılınca QGroundControl kapanıyor.

**Belirtiler:**
- TTL'in mavi ışığı yanıp sönüyor (veri alışverişi var)
- QGC aniden kapanıyor
- Port çakışması yok (QGC: `/dev/ttyACM0`, uxrce: `/dev/ttyS4`)

---

## 🎯 Olası Nedenler

### 1. PX4 USB Portu Resetleniyor
**Neden:** `uxrce_dds_client` başlatılınca PX4'ün USB portu resetlenebilir.

**Çözüm:** QGC'nin USB bağlantısını korumak için:
- QGC'yi **yeniden bağlanmaya** zorlamak yerine **bağlantıyı korumak**
- USB portunu resetlememek

### 2. QGC Heartbeat Timeout
**Neden:** PX4 kaynakları tükenince QGC heartbeat alamıyor ve timeout'tan kapanıyor.

**Çözüm:**
- QGC heartbeat timeout'unu artırmak
- PX4 kaynak kullanımını azaltmak

### 3. MAV_1_CONFIG Yanlış Ayarlı
**Neden:** TELEM2'de MAVLink açıksa (`MAV_1_CONFIG != 0`), QGC TELEM2'ye bağlanmaya çalışabilir ve çakışma olur.

**Çözüm:**
- `MAV_1_CONFIG = 0` (TELEM2'de MAVLink kapalı)
- QGC sadece USB kullanmalı

### 4. PX4 Kaynak Tükenmesi
**Neden:** `uxrce_dds_client` çok fazla CPU/RAM kullanıyor, QGC veri alamıyor.

**Çözüm:**
- QGC veri hızını düşürmek
- uxrce_dds_client önceliğini ayarlamak

---

## ✅ ÇÖZÜMLER

### Çözüm 1: QGC Bağlantı Ayarları (Öncelikli)

**QGC → Settings → Comm Links:**

1. **Auto Connect:** Kapalı (manuel bağlantı)
2. **Heartbeat Timeout:** Artır (örn. 10 saniye)
3. **Data Rate:** Düşük (örn. 57600 veya 115200)
4. **Heartbeat Rate:** Düşük (örn. 1 Hz)

**QGC → Parameters:**

1. **MAV_1_CONFIG = 0** (TELEM2'de MAVLink kapalı) ✅
2. **UXRCE_DDS_CFG = 102** (TELEM2) ✅
3. **SER_TEL2_BAUD = 921600** ✅

---

### Çözüm 2: QGC'yi Yeniden Bağlanmaya Zorlamak

**QGC açıkken uxrce_dds_client başlat:**

1. QGC'yi aç (USB bağlantısı)
2. QGC → **Settings → Comm Links → Disconnect**
3. PX4'te `uxrce_dds_client start` komutunu çalıştır
4. QGC → **Settings → Comm Links → Connect** (yeniden bağlan)

**Veya otomatik:**

QGC'nin **Auto Reconnect** özelliğini aç:
- QGC → Settings → Comm Links → **Auto Reconnect:** Açık

---

### Çözüm 3: QGC'yi Arka Planda Çalıştırmak

QGC'yi arka planda çalıştırarak kaynak kullanımını azalt:

```bash
# QGC'yi arka planda başlat
nohup /home/ati/Downloads/QGroundControl.AppImage > /dev/null 2>&1 &
```

---

### Çözüm 4: PX4 Parametrelerini Kontrol Et

**QGC → Parameters → Search:**

1. **MAV_1_CONFIG = 0** ✅ (TELEM2'de MAVLink kapalı)
2. **UXRCE_DDS_CFG = 102** ✅ (TELEM2)
3. **SER_TEL2_BAUD = 921600** ✅
4. **UXRCE_DDS_DOM_ID = 0** ✅

**Kontrol:**
```bash
# QGC'de (MAVLink Console):
param show MAV_1_CONFIG
param show UXRCE_DDS_CFG
param show SER_TEL2_BAUD
```

---

## 🧪 TEST SENARYOLARI

### Test 1: QGC Açıkken uxrce Başlat

1. QGC'yi aç (USB bağlantısı)
2. QGC → **Settings → Comm Links → Auto Reconnect:** Açık
3. PX4'te: `uxrce_dds_client start -t serial -d /dev/ttyS4 -b 921600`
4. QGC'nin kapanıp kapanmadığını kontrol et

**Beklenen:** QGC kapanmamalı, bağlantı korunmalı

### Test 2: QGC Kapalıyken uxrce Başlat

1. QGC'yi kapat
2. PX4'te: `uxrce_dds_client start -t serial -d /dev/ttyS4 -b 921600`
3. QGC'yi aç
4. QGC'nin bağlanıp bağlanmadığını kontrol et

**Beklenen:** QGC bağlanmalı, çakışma olmamalı

---

## 📋 HIZLI ÇÖZÜM CHECKLIST

- [ ] **MAV_1_CONFIG = 0** (TELEM2'de MAVLink kapalı)
- [ ] **QGC Auto Reconnect:** Açık
- [ ] **QGC Heartbeat Timeout:** Artırıldı (10 saniye)
- [ ] **QGC Data Rate:** Düşük (57600 veya 115200)
- [ ] **QGC sadece USB kullanıyor** (TELEM2 değil)
- [ ] **uxrce_dds_client doğru portta** (`/dev/ttyS4`)

---

## 🎯 ÖNERİLEN ÇÖZÜM

**En pratik çözüm:**

1. **QGC → Settings → Comm Links:**
   - **Auto Reconnect:** Açık ✅
   - **Heartbeat Timeout:** 10 saniye ✅
   - **Data Rate:** 57600 ✅

2. **QGC → Parameters:**
   - **MAV_1_CONFIG = 0** ✅

3. **PX4'te uxrce_dds_client başlat:**
   ```bash
   uxrce_dds_client start -t serial -d /dev/ttyS4 -b 921600
   ```

4. **QGC'nin otomatik yeniden bağlanmasını bekle**

---

## ⚠️ ÖNEMLİ NOTLAR

1. **Port çakışması yok:** QGC `/dev/ttyACM0`, uxrce `/dev/ttyS4` kullanıyor
2. **Ama kaynak çakışması olabilir:** PX4 kaynakları tükenince QGC veri alamayabilir
3. **Çözüm:** QGC veri hızını düşür, Auto Reconnect aç

---

**Son Güncelleme:** 2025-12-25  
**Durum:** Rehber hazır

