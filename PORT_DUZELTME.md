# 🔧 PORT DÜZELTME: ttyUSB0 Kullanımı

**Sorun:** `/dev/px4_telem2` yerine `/dev/ttyUSB0` kullanılıyor

**Çözüm:** Tüm script'ler `/dev/ttyUSB0`'ı öncelikli olarak kullanacak şekilde güncellendi.

---

## ✅ Güncellenen Dosyalar

1. **`baslat_sistem.sh`** - Otomatik port tespiti (ttyUSB0 öncelikli)
2. **`hizli_duzelt.sh`** - Port temizleme ve başlatma
3. **`fix_px4_connection.sh`** - PX4 bağlantı düzeltme
4. **`check_px4_bridge.sh`** - Durum kontrolü

---

## 🔍 Port Tespiti

Script'ler şu sırayla port arar:
1. `/dev/ttyUSB0` (öncelikli)
2. `/dev/px4_telem2` (yedek)

**Hangi port kullanılıyor?**
```bash
ls -la /dev/ttyUSB*
```

---

## 🚀 Kullanım

Artık direkt çalıştırabilirsin:

```bash
bash baslat_sistem.sh
```

Script otomatik olarak `/dev/ttyUSB0`'ı bulup kullanacak.

---

## ⚠️ Manuel Başlatma

Eğer manuel başlatmak istersen:

```bash
# Port'u temizle
sudo fuser -k /dev/ttyUSB0 2>/dev/null || true

# MicroXRCEAgent'ı başlat
sudo nice -n -10 env LD_LIBRARY_PATH=/usr/local/lib:$LD_LIBRARY_PATH \
  MicroXRCEAgent serial --dev /dev/ttyUSB0 -b 921600 -v 6 > logs/microxrce_agent.log 2>&1 &

# 10 saniye bekle
sleep 10

# Topic'leri kontrol et
ros2 topic hz /fmu/out/vehicle_attitude
ros2 topic hz /fmu/out/sensor_combined
```

---

## ✅ Doğrulama

```bash
# Port kullanımı
lsof /dev/ttyUSB0

# MicroXRCEAgent çalışıyor mu?
ps aux | grep "MicroXRCEAgent.*ttyUSB0"

# PX4 topic'leri geliyor mu?
ros2 topic list | grep "/fmu"
```

---

**Artık `/dev/ttyUSB0` üzerinden çalışacak!** 🚀


