# 🔧 MicroXRCEAgent Troubleshooting

**Durum:** MicroXRCEAgent çalışıyor ama Pixhawk "disconnected" gösteriyor

---

## 📋 Mevcut Durum

```
INFO  [uxrce_dds_client] Running, disconnected
INFO  [uxrce_dds_client] Using transport:     serial
INFO  [uxrce_dds_client] timesync converged: false
```

**Sorun:** Pixhawk MicroXRCEAgent'a bağlanamıyor.

---

## ✅ Kontrol Listesi

### 1. MicroXRCEAgent Çalışıyor mu?

```bash
ps aux | grep MicroXRCEAgent
```

**Beklenen:** MicroXRCEAgent process'i görünmeli.

---

### 2. PX4 Parametreleri Doğru mu?

QGroundControl'de kontrol edin:

| Parametre | Değer | Açıklama |
|-----------|-------|----------|
| `UXRCE_DDS_CFG` | `102` | TELEM2 portu (102 = TELEM2) |
| `SER_TEL2_BAUD` | `921600` | TELEM2 baudrate (MicroXRCEAgent ile aynı olmalı) |
| `MAV_1_CONFIG` | `0` | TELEM2'de MAVLink kapalı |
| `UXRCE_DDS_DOM_ID` | `0` | DDS domain ID |

**Kontrol:**
```bash
# QGroundControl'de Parameters sekmesinde kontrol edin
# Veya Pixhawk NSH shell'de:
nsh> param show UXRCE_DDS_CFG
nsh> param show SER_TEL2_BAUD
nsh> param show MAV_1_CONFIG
```

---

### 3. Port ve Baudrate Uyumu

**MicroXRCEAgent:** `/dev/px4_telem2 -b 921600`  
**PX4 SER_TEL2_BAUD:** `921600` (aynı olmalı!)

**Kontrol:**
```bash
# Port'u kontrol et
ls -la /dev/px4_telem2

# Port baudrate'ini kontrol et (opsiyonel)
stty -F /dev/px4_telem2
```

---

### 4. ROS2 Topic'leri Geliyor mu?

MicroXRCEAgent bağlantı kurduktan sonra ROS2 topic'leri görünmeli:

```bash
source /opt/ros/humble/setup.bash
ros2 topic list | grep fmu
```

**Beklenen topic'ler:**
- `/fmu/out/vehicle_attitude`
- `/fmu/out/sensor_combined`
- `/fmu/out/vehicle_odometry`
- vb.

**Eğer topic'ler yoksa:** Bağlantı kurulmamış demektir.

---

### 5. MicroXRCEAgent Log Çıktısı

MicroXRCEAgent'ı başka bir terminal'de çalıştırıp log'ları kontrol edin:

```bash
sudo env LD_LIBRARY_PATH="/usr/local/lib:$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600
```

**Beklenen:** Hata mesajı olmamalı, "running..." gibi mesajlar görünmeli.

---

## 🔧 Çözüm Adımları

### Adım 1: PX4 Parametrelerini Kontrol Et

1. QGroundControl'i açın
2. Parameters sekmesine gidin
3. Şu parametreleri kontrol edin:
   - `UXRCE_DDS_CFG = 102` (TELEM2)
   - `SER_TEL2_BAUD = 921600`
   - `MAV_1_CONFIG = 0` (TELEM2'de MAVLink kapalı)
   - `UXRCE_DDS_DOM_ID = 0`

4. **ÖNEMLİ:** Parametreleri değiştirdikten sonra Pixhawk'ı **REBOOT** edin!

### Adım 2: MicroXRCEAgent'ı Yeniden Başlat

```bash
# Eski process'i durdur
sudo pkill -f MicroXRCEAgent

# Yeniden başlat
cd ~/px4_lidar_slam_ws
bash test_microxrce_agent.sh
```

### Adım 3: Pixhawk'ta Bağlantıyı Kontrol Et

Pixhawk NSH shell'de:
```bash
nsh> uxrce_dds_client status
```

**Beklenen:**
```
INFO  [uxrce_dds_client] Running, connected  # ✅ "connected" olmalı!
INFO  [uxrce_dds_client] Using transport:     serial
INFO  [uxrce_dds_client] timesync converged: true  # ✅ "true" olmalı!
```

### Adım 4: ROS2 Topic'lerini Kontrol Et

```bash
source /opt/ros/humble/setup.bash
ros2 topic list | grep fmu
ros2 topic echo /fmu/out/vehicle_attitude --once
```

---

## ⚠️ Yaygın Hatalar

### Hata 1: "disconnected" Durumu

**Neden:** 
- PX4 parametreleri yanlış
- Baudrate uyumsuzluğu
- Port çakışması

**Çözüm:**
- PX4 parametrelerini kontrol edin ve REBOOT edin
- Baudrate'lerin aynı olduğundan emin olun (921600)
- Port'un başka bir process tarafından kullanılmadığından emin olun

### Hata 2: "timesync converged: false"

**Neden:** Bağlantı henüz tam kurulmamış

**Çözüm:** Birkaç saniye bekleyin, genellikle otomatik olarak `true` olur.

### Hata 3: ROS2 Topic'leri Görünmüyor

**Neden:** MicroXRCEAgent bağlantı kuramamış

**Çözüm:**
- PX4 parametrelerini kontrol edin
- Pixhawk'ı REBOOT edin
- MicroXRCEAgent'ı yeniden başlatın

---

## 📝 Notlar

1. **REBOOT Önemli:** PX4 parametrelerini değiştirdikten sonra mutlaka REBOOT edin!
2. **Baudrate Uyumu:** MicroXRCEAgent ve PX4 baudrate'leri aynı olmalı (921600)
3. **Port Çakışması:** QGroundControl TELEM2'yi kullanmamalı (MAV_1_CONFIG = 0)
4. **Domain ID:** UXRCE_DDS_DOM_ID = 0 (varsayılan)

---

**Son Güncelleme:** 2025-12-17

