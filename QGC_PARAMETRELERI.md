# QGroundControl Parametreleri - Hızlı Rehber

## 🎯 Ayarlanacak Parametreler

QGroundControl'ü açın ve şu parametreleri ayarlayın:

### 1. UXRCE_DDS_CFG
- **QGC → Parameters → Search:** `UXRCE_DDS_CFG`
- **Değer:** `102` (TELEM2 portu)
- **Açıklama:** uXRCE-DDS'nin hangi portta çalışacağını belirler (102 = TELEM2)

### 2. SER_TEL2_BAUD
- **QGC → Parameters → Search:** `SER_TEL2_BAUD`
- **Değer:** `921600`
- **Açıklama:** TELEM2 portunun baud rate'i

### 3. MAV_1_CONFIG
- **QGC → Parameters → Search:** `MAV_1_CONFIG`
- **Değer:** `0` (Disable)
- **Açıklama:** TELEM2'de MAVLink'i kapatır (uXRCE-DDS ile çakışmayı önler)

### 4. UXRCE_DDS_DOM_ID
- **QGC → Parameters → Search:** `UXRCE_DDS_DOM_ID`
- **Değer:** `0`
- **Açıklama:** DDS Domain ID (varsayılan 0)

---

## 📝 Adım Adım

1. **QGroundControl'ü açın**
2. **Pixhawk'a bağlanın** (USB veya başka bir port - **TELEM2 değil!**)
3. **Parameters** sekmesine gidin
4. **Search** kutusuna parametre adını yazın
5. **Değeri** girin
6. **Apply** butonuna tıklayın
7. **Tüm parametreleri** ayarladıktan sonra:
   - **Pixhawk'ı reboot edin** (QGC'den veya fiziksel olarak)

---

## ⚠️ ÖNEMLİ NOTLAR

1. **QGC Bağlantısı:** QGroundControl **TELEM2'den bağlanmayacak**! 
   - USB veya başka bir telemetry portu (TELEM1, vb.) kullanın
   - TELEM2 uXRCE-DDS için ayrılmıştır

2. **Reboot:** Parametreleri ayarladıktan sonra **mutlaka reboot edin**

3. **Doğrulama:** Reboot sonrası MicroXRCEAgent'ı başlatıp bağlantıyı test edin

---

## 🔧 Terminal Alternatifi

Eğer terminalden yapmak isterseniz:
```bash
bash ~/px4_lidar_slam_ws/px4_parametreleri_ayarla.sh
```

**NOT:** Bu script MAVLink araçları gerektirir. QGC GUI kullanmak daha kolaydır.

---

## ✅ Doğrulama

Parametreleri ayarladıktan ve reboot ettikten sonra:

1. **MicroXRCEAgent'ı başlatın:**
   ```bash
   sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600
   ```

2. **ROS2 topic'lerini kontrol edin:**
   ```bash
   ros2 topic list | grep fmu
   # /fmu/out/sensor_combined, /fmu/out/vehicle_attitude vb. görmelisiniz
   ```

3. **IMU verisini kontrol edin:**
   ```bash
   ros2 topic echo /imu/data --once
   ```

---

**İyi çalışmalar! 🚀**

