# 🔍 PX4 Port Bulma Rehberi

**Tarih:** 2025-12-23  
**Sorun:** PX4 içinde TELEM2 port numarası değişebilir (`/dev/ttyS2`, `/dev/ttyS4` vb.)

---

## 🎯 PORT NUMARASI NEDEN DEĞİŞİR?

PX4 içinde (NuttX OS) port numaraları şu faktörlere bağlıdır:
- Firmware versiyonu
- Board konfigürasyonu
- Diğer serial port'ların kullanımı
- Boot sırası

**Örnek:**
- Bazı sistemlerde: TELEM2 → `/dev/ttyS2`
- Bazı sistemlerde: TELEM2 → `/dev/ttyS4`
- GPS portu varsa: GPS → `/dev/ttyS0`

---

## ✅ PORT BULMA YÖNTEMLERİ

### Yöntem 1: Boot Log'una Bak (ÖNERİLEN)

**QGC → MAVLink Console → nsh:**
```bash
dmesg | grep UXRCE-DDS
```

**Beklenen Çıktı:**
```
Starting UXRCE-DDS Client on /dev/ttyS4
INFO  [uxrce_dds_client] init serial /dev/ttyS4 @ 921600 baud
```

**Port:** `/dev/ttyS4` ✅

---

### Yöntem 2: Parametrelerden Kontrol Et

**QGC → MAVLink Console → nsh:**
```bash
param show UXRCE_DDS_CFG
```

**Değerler:**
- `101` → TELEM1 → `/dev/ttyS1`
- `102` → TELEM2 → `/dev/ttyS2` veya `/dev/ttyS4` (board'a göre)

**NOT:** Parametre port'u belirtir ama tam numarayı değil!

---

### Yöntem 3: Manuel Test

**QGC → MAVLink Console → nsh:**
```bash
# Durdur
uxrce_dds_client stop

# Farklı port'ları dene:
uxrce_dds_client start -t serial -d /dev/ttyS2 -b 921600
uxrce_dds_client status
# Eğer "disconnected" ise, başka port dene:

uxrce_dds_client stop
uxrce_dds_client start -t serial -d /dev/ttyS4 -b 921600
uxrce_dds_client status
# "connected" görünene kadar dene
```

---

## 📋 MEVCUT DURUM

**Sizin Sisteminizde:**
- **TELEM2 Port:** `/dev/ttyS4` ✅
- **PC Port:** `/dev/px4_telem2` → `/dev/ttyUSB2` ✅
- **Baudrate:** 921600 ✅

**Doğru Komut:**
```bash
# QGC'de:
uxrce_dds_client start -t serial -d /dev/ttyS4 -b 921600
```

---

## 🔧 PORT DEĞİŞTİĞİNDE NE YAPMALI?

### 1. Yeni Port'u Tespit Et
```bash
dmesg | grep UXRCE-DDS
```

### 2. Komutları Güncelle
- QGC komutlarında port numarasını değiştir
- Script'lerdeki port numaralarını güncelle (opsiyonel - PC tarafı değişmez)

### 3. Parametreleri Kontrol Et
```bash
param show UXRCE_DDS_CFG      # 102 olmalı (TELEM2)
param show SER_TEL2_BAUD     # 921600 olmalı
```

---

## ⚠️ ÖNEMLİ NOTLAR

1. **PC Tarafı Değişmez:**
   - PC tarafında `/dev/px4_telem2` symlink'i kullanılır
   - Bu symlink her zaman doğru port'a işaret eder
   - Port numarası değişse bile PC tarafı çalışır

2. **QGC Tarafı Değişir:**
   - PX4 içinde port numarası değişebilir
   - Her seferinde boot log'una bakın
   - Manuel komutlarda doğru port'u kullanın

3. **Otomatik Başlatma:**
   - PX4 reboot sonrası otomatik başlar
   - Parametreler doğruysa (`UXRCE_DDS_CFG=102`), doğru port'u kullanır
   - Manuel başlatmada port'u kontrol edin

---

## 📊 PORT EŞLEMESİ ÖRNEKLERİ

| PX4 Model | TELEM2 Port | GPS Port | Notlar |
|-----------|------------|----------|--------|
| Pixhawk 6X (bazı) | `/dev/ttyS2` | `/dev/ttyS0` | Standart |
| Pixhawk 6X (bazı) | `/dev/ttyS4` | `/dev/ttyS0` | GPS kullanılıyorsa |
| Pixhawk 4 | `/dev/ttyS1` | `/dev/ttyS0` | Farklı mapping |

**Çözüm:** Her zaman boot log'una bakın!

---

**Son Güncelleme:** 2025-12-23  
**Mevcut Port:** `/dev/ttyS4` (TELEM2)


