# 🔧 Bağlantı Sorunu Çözümü - "disconnected" Durumu

**Tarih:** 2025-12-23  
**Sorun:** QGC'de "Running, disconnected", PC'de agent çalışıyor ama bağlantı kurulmuyor

---

## 🔍 MEVCUT DURUM

### QGC Çıktısı:
```
INFO  [uxrce_dds_client] init serial /dev/ttyS2 @ 921600 baud  ✅
INFO  [uxrce_dds_client] Running, disconnected  ❌
INFO  [uxrce_dds_client] Using transport:     serial  ✅
INFO  [uxrce_dds_client] timesync converged: false  ❌
uxrce_dds_client: cycle: 0 events  ❌ (hiç veri alışverişi yok!)
```

### PC Durumu:
```
MicroXRCEAgent running (fd: 3)  ✅
Port: /dev/ttyUSB2  ✅
Baudrate: 921600  ✅
Log: Çok kısa (sadece init mesajları)  ❌
```

**Sorun:** İki taraf da çalışıyor ama bağlantı kurulmuyor!

---

## 🎯 OLASI NEDENLER

1. **PX4 Reboot Gerekli**
   - "timeout, forcing stop" hatası
   - Parametreler değişti ama reboot edilmedi
   - `uxrce_dds_client` eski konfigürasyonla çalışıyor olabilir

2. **Port Çakışması**
   - Başka bir process port'u kullanıyor
   - QGC ve agent aynı anda port'a erişmeye çalışıyor

3. **Timing Sorunu**
   - Agent ve PX4 aynı anda başlatılıyor
   - PX4 önce, agent sonra başlatılmalı

4. **Agent Log Eksik**
   - Log'lar stderr'e gidiyor olabilir
   - Verbose log'lar görünmüyor

---

## ✅ ÇÖZÜM ADIMLARI

### Yöntem 1: PX4 Reboot (ÖNERİLEN)

**1. Her iki tarafı durdur:**
```bash
# QGC'de:
nsh
uxrce_dds_client stop

# PC'de:
sudo pkill -9 -f MicroXRCEAgent
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
```

**2. PX4'ü REBOOT et:**
```bash
# QGC'de:
nsh
reboot
```

**3. 30-60 saniye bekle** (reboot tamamlanana kadar)

**4. QGC'de kontrol et:**
```bash
nsh
uxrce_dds_client status
# Beklenen: "Using transport: serial" (otomatik başlamış olmalı)
```

**5. PC'de agent'ı başlat:**
```bash
cd ~/px4_lidar_slam_ws
bash agent_hemen_baslat.sh
```

**6. 20 saniye bekle ve kontrol et:**
```bash
# QGC'de:
uxrce_dds_client status
# Beklenen: "Running, connected" ✅

# PC'de:
ros2 topic list | grep fmu
# Topic'ler gelmeli ✅
```

---

### Yöntem 2: Manuel Başlatma (Reboot Olmadan)

**1. Her iki tarafı durdur:**
```bash
# QGC'de:
nsh
uxrce_dds_client stop

# PC'de:
sudo pkill -9 -f MicroXRCEAgent
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sleep 3
```

**2. Port'u temizle:**
```bash
sudo fuser -k /dev/ttyUSB2 2>/dev/null || true
sleep 2
```

**3. PX4'ü başlat (QGC'de - ÖNCE!):**
```bash
nsh
uxrce_dds_client start -t serial -d /dev/ttyS2 -b 921600
uxrce_dds_client status
# Beklenen: "Using transport: serial"
```

**4. 5 saniye bekle** (PX4'in hazır olması için)

**5. PC'de agent'ı başlat (SONRA!):**
```bash
cd ~/px4_lidar_slam_ws
bash agent_hemen_baslat.sh
```

**6. 20 saniye bekle ve kontrol et:**
```bash
# QGC'de:
uxrce_dds_client status
# Beklenen: "Running, connected" ✅

# PC'de:
ros2 topic list | grep fmu
# Topic'ler gelmeli ✅
```

---

## 🔧 SORUN GİDERME

### Sorun 1: Hala "disconnected"

**Kontrol Listesi:**
1. ✅ PX4 reboot edildi mi?
2. ✅ Parametreler doğru mu? (`UXRCE_DDS_CFG = 102`, `SER_TEL2_BAUD = 921600`)
3. ✅ Port doğru mu? (QGC: `/dev/ttyS2`, PC: `/dev/ttyUSB2`)
4. ✅ Baudrate uyumlu mu? (her ikisi de 921600)
5. ✅ Başlatma sırası doğru mu? (PX4 önce, PC sonra)

**Çözüm:**
```bash
# 1. Her iki tarafı durdur
# 2. Port'u temizle
# 3. PX4'ü reboot et (önerilen)
# 4. Agent'ı başlat
```

### Sorun 2: "timeout, forcing stop" Hatası

**Neden:** `uxrce_dds_client` düzgün durmuyor

**Çözüm:**
```bash
# QGC'de:
nsh
uxrce_dds_client stop
# 2 saniye bekle
uxrce_dds_client stop  # Tekrar dene
# Hala çalışıyorsa, PX4'ü reboot et
reboot
```

### Sorun 3: Agent Log Çok Kısa

**Neden:** Log'lar stderr'e gidiyor veya verbose log'lar görünmüyor

**Çözüm:**
```bash
# Agent'ı foreground'da test et:
bash agent_detayli_test.sh

# Veya log'u canlı takip et:
tail -f logs/microxrce_agent_*.log
```

### Sorun 4: "cycle: 0 events"

**Neden:** Hiç veri alışverişi yok - bağlantı kurulmamış

**Çözüm:**
1. PX4 reboot et
2. Başlatma sırasını kontrol et (PX4 önce, PC sonra)
3. Port çakışmasını kontrol et

---

## 📋 HIZLI ÇÖZÜM SCRIPT'LERİ

### 1. Agent Hemen Başlat (QGC Hazır):
```bash
bash agent_hemen_baslat.sh
```

### 2. Detaylı Test (Foreground):
```bash
bash agent_detayli_test.sh
```

### 3. Sorun Çözme (Otomatik):
```bash
bash baglanti_sorun_coz.sh
```

---

## 🎯 ÖNEMLİ NOTLAR

1. **PX4 Reboot Önerilir:**
   - Parametre değişikliklerinden sonra mutlaka reboot edin
   - `uxrce_dds_client` otomatik olarak doğru konfigürasyonla başlar

2. **Başlatma Sırası:**
   - PX4 önce, PC sonra başlatılmalı
   - 5 saniye bekleme süresi önemli

3. **Port Temizliği:**
   - Her başlatmadan önce port'u temizleyin
   - Çakışmaları önlemek için eski process'leri durdurun

4. **Log Kontrolü:**
   - Agent log'larını kontrol edin
   - "cycle: 0 events" = bağlantı yok

---

**Son Güncelleme:** 2025-12-23  
**Durum:** ✅ Rehber hazır


