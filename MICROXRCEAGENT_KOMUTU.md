# 🔧 MicroXRCEAgent Doğru Komut

**Tarih:** 2025-12-17  
**Durum:** ✅ Test edildi ve çalışıyor!

---

## ✅ DOĞRU KOMUT

```bash
# Eski process'leri temizle
sudo pkill -f MicroXRCEAgent || true

# MicroXRCEAgent'ı başlat (verbose level 6 ile)
sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6
```

---

## 📋 Parametreler

| Parametre | Değer | Açıklama |
|-----------|-------|----------|
| `serial` | - | Serial port modu |
| `--dev` | `/dev/px4_telem2` | Port (UDEV symlink) |
| `-b` | `921600` | Baudrate (PX4 SER_TEL2_BAUD ile aynı) |
| `-v` | `6` | Verbose level 6 (detaylı log) |

---

## 🔍 Önemli Notlar

1. **`-v 6` ÖNEMLİ:** Bu parametre olmadan bağlantı kurulmuyor!
   - Verbose level 6 detaylı log sağlar
   - Bağlantı sorunlarını tespit etmeye yardımcı olur

2. **Port:** `/dev/px4_telem2` (UDEV symlink → `/dev/ttyUSB0`)

3. **Baudrate:** `921600` (PX4 `SER_TEL2_BAUD` parametresi ile aynı olmalı)

4. **LD_LIBRARY_PATH:** Bazen gerekli olabilir:
   ```bash
   sudo env LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6
   ```

---

## 📝 Güncellenen Scriptler

Tüm scriptler bu komutu kullanıyor:

- ✅ `baslat_sistem.sh` - Ana başlatma scripti
- ✅ `test_microxrce_agent.sh` - Test scripti
- ✅ `baglanti_yeniden_baslat.sh` - Yeniden başlatma scripti
- ✅ `baglanti_sorunu_cozumu.sh` - Sorun çözüm scripti

---

## 🚀 Kullanım

### Direkt Komut:
```bash
sudo pkill -f MicroXRCEAgent || true
sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6
```

### Script ile:
```bash
cd ~/px4_lidar_slam_ws
bash test_microxrce_agent.sh
```

### Ana Sistem Başlatma:
```bash
cd ~/px4_lidar_slam_ws
bash baslat_sistem.sh
```

---

## ✅ Başarı Kriterleri

MicroXRCEAgent başarıyla başladığında:
- Hata mesajı yok
- Process çalışıyor: `ps aux | grep MicroXRCEAgent`
- ROS2 topic'leri geliyor: `ros2 topic list | grep fmu`
- QGC'de: `uxrce_dds_client status` → `connected`

---

**Son Güncelleme:** 2025-12-17  
**Test Durumu:** ✅ Çalışıyor

