# 🔧 TTL Port Düzeltmesi - /dev/ttyUSB0

**Sorun:** TTL bağlantısı `/dev/ttyUSB0` üzerinden, `/dev/px4_telem2` UDEV symlink'i çalışmıyor.

**Çözüm:** Tüm script'ler `/dev/ttyUSB0`'ı da kontrol edecek şekilde güncellendi.

---

## ✅ Yapılan Değişiklikler

### 1. `baslat_sistem.sh`
- Önce `/dev/ttyUSB0` kontrol ediliyor
- Yoksa `/dev/px4_telem2` kontrol ediliyor
- MicroXRCEAgent doğru port'u kullanıyor

### 2. `hizli_duzelt.sh`
- Port kontrolü güncellendi
- `/dev/ttyUSB0` öncelikli

### 3. `fix_px4_connection.sh`
- Port kontrolü güncellendi
- `/dev/ttyUSB0` öncelikli

### 4. `check_px4_bridge.sh`
- Port kontrolü güncellendi
- Her iki port'u da kontrol ediyor

---

## 🚀 Kullanım

Artık direkt çalıştırabilirsin:

```bash
bash baslat_sistem.sh
```

**Script otomatik olarak:**
1. Önce `/dev/ttyUSB0`'ı kontrol eder
2. Yoksa `/dev/px4_telem2`'yi kontrol eder
3. Bulduğu port'u kullanır

---

## 🔍 Port Kontrolü

```bash
# Hangi port'lar mevcut?
ls -la /dev/ttyUSB* /dev/px4_telem2 2>&1

# Port kullanımı
lsof /dev/ttyUSB0 2>&1
```

---

## ⚠️ Not

**Eğer `/dev/ttyUSB0` kullanıyorsan:**
- UDEV symlink gerekmez
- Direkt `/dev/ttyUSB0` kullanılır
- Port numarası değişirse (`ttyUSB1`, `ttyUSB2` vs.) script'i güncelle

**Port numarası değişirse:**
```bash
# baslat_sistem.sh içinde ttyUSB0'ı değiştir
# VEYA UDEV kuralı oluştur: bash udev_olustur_manuel.sh
```

---

## ✅ Test

```bash
# Sistemi başlat
bash baslat_sistem.sh

# Port kontrolü
bash check_px4_bridge.sh

# PX4 topic'leri
ros2 topic hz /fmu/out/vehicle_attitude
```
