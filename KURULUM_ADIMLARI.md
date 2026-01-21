# Kurulum Adımları - Yeni Dokümana Göre

## 🚀 Hızlı Başlangıç

### Adım 1: Ana Kurulum Scriptini Çalıştırın

```bash
cd ~/px4_lidar_slam_ws
bash kurulum_scripti.sh
```

Bu script şunları yapacak:
- ✅ Ubuntu 22.04 güncelleme ve temel paketler
- ✅ ROS 2 Humble Desktop kurulumu (tüm ek paketlerle)
- ✅ YDLIDAR SDK ve driver
- ✅ RF2O (humble-devel branch)
- ✅ px4_msgs
- ✅ MicroXRCEAgent (kaynaktan derleme)
- ✅ Custom paketlerin iskeletini oluşturma

**Not:** Script sudo şifresi isteyecektir. Kurulum yaklaşık 20-40 dakika sürebilir.

### Adım 2: Custom Paket Dosyalarını Oluşturun

```bash
cd ~/px4_lidar_slam_ws
bash setup_paketler.sh
```

Bu script şunları oluşturacak:
- ✅ `enelsis_robot_description/urdf/enelsis.urdf`
- ✅ `enelsis_px4_bridge/enelsis_px4_bridge/px4_to_imu_bridge.py`
- ✅ `enelsis_bringup/config/ydlidar_g2.yaml`
- ✅ `enelsis_bringup/config/ekf.yaml`
- ✅ `enelsis_bringup/config/slam_toolbox.yaml`
- ✅ `enelsis_bringup/launch/full_mapping.launch.py`
- ✅ Tüm paketleri build edecek

### Adım 3: UDEV Kurallarını Oluşturun

**Önce cihazları bağlayın:**
- YDLIDAR G2'yi USB'ye bağlayın
- Pixhawk TELEM2 USB-Seri adaptörünü bağlayın

**Sonra scripti çalıştırın:**
```bash
cd ~/px4_lidar_slam_ws
bash udev_kurallari_template.sh
```

**VEYA manuel olarak:**

```bash
# USB cihazlarını listele
lsusb

# YDLIDAR için (örnek ID'ler, sizinkini kullanın)
UDEV_TTY="/dev/ttyUSB0"   # sende hangisiyse değiştir
udevadm info -a -n "$UDEV_TTY" | egrep -m 1 -n 'idVendor|idProduct|serial|manufacturer|product'

sudo nano /etc/udev/rules.d/99-ydlidar-g2.rules
# İçerik: SUBSYSTEM=="tty", ATTRS{idVendor}=="XXXX", ATTRS{idProduct}=="YYYY", SYMLINK+="ydlidar_g2", MODE="0666"

# Pixhawk TELEM2 için
UDEV_TTY="/dev/ttyUSB1"   # sende hangisiyse
udevadm info -a -n "$UDEV_TTY" | egrep -m 1 -n 'idVendor|idProduct|serial|manufacturer|product'

sudo nano /etc/udev/rules.d/99-px4-telem2.rules
# İçerik: SUBSYSTEM=="tty", ATTRS{idVendor}=="XXXX", ATTRS{idProduct}=="YYYY", SYMLINK+="px4_telem2", MODE="0666"

# Kuralları yükle
sudo udevadm control --reload-rules
sudo udevadm trigger

# Doğrula
ls -l /dev/ydlidar_g2
ls -l /dev/px4_telem2
```

### Adım 4: PX4/QGC Parametrelerini Ayarlayın

QGroundControl'de şu parametreleri ayarlayın:

1. **UXRCE_DDS_CFG** = `102` (TELEM2)
2. **SER_TEL2_BAUD** = `921600`
3. **MAV_1_CONFIG** = `0` (Disable - TELEM2'de MAVLink çakışmasını önlemek için)
4. **UXRCE_DDS_DOM_ID** = `0`

Parametreleri ayarladıktan sonra **Pixhawk'ı reboot edin**.

**ÖNEMLİ:** QGroundControl TELEM2'den bağlanmayacak! USB veya başka bir port kullanın.

### Adım 5: Çalıştırma

**Terminal 1: MicroXRCEAgent**
```bash
cd ~/px4_lidar_slam_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
sudo MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600
```

**Terminal 2: ROS2 Launch**
```bash
cd ~/px4_lidar_slam_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch enelsis_bringup full_mapping.launch.py
```

### Adım 6: Doğrulama

**Lidar scan geliyor mu?**
```bash
ros2 topic list | egrep "scan|ydlidar"
ros2 topic echo /scan --once
```

**RF2O odom üretiyor mu?**
```bash
ros2 topic echo /rf2o/odom --once
```

**IMU geliyor mu?**
```bash
ros2 topic echo /imu/data --once
```

**EKF filtered odom var mı?**
```bash
ros2 topic echo /odometry/filtered --once
```

**TF ağacı var mı?**
```bash
ros2 run tf2_tools view_frames
# çıktı: frames.pdf oluşturur, map->odom, odom->base_link, base_link->laser_frame, base_link->imu_link görmelisin
```

**RViz2'de:**
- Fixed Frame: `map`
- TF display aç
- RobotModel display aç
- LaserScan display: topic `/scan`

## 📋 Dosya Yapısı

```
~/px4_lidar_slam_ws/
├── kurulum_scripti.sh          # Ana kurulum scripti (sudo gerektirir)
├── setup_paketler.sh           # Custom paket dosyalarını oluşturur
├── udev_kurallari_template.sh  # UDEV kuralları oluşturma scripti
├── KURULUM_ADIMLARI.md         # Bu dosya
└── src/
    ├── YDLidar-SDK/            # (kurulum sonrası)
    ├── ydlidar_ros2_driver/    # (kurulum sonrası)
    ├── rf2o_laser_odometry/    # (kurulum sonrası, humble-devel branch)
    ├── px4_msgs/               # (kurulum sonrası)
    ├── Micro-XRCE-DDS-Agent/   # (kurulum sonrası)
    ├── enelsis_robot_description/
    │   └── urdf/
    │       └── enelsis.urdf
    ├── enelsis_px4_bridge/
    │   └── enelsis_px4_bridge/
    │       └── px4_to_imu_bridge.py
    └── enelsis_bringup/
        ├── config/
        │   ├── ydlidar_g2.yaml
        │   ├── ekf.yaml
        │   └── slam_toolbox.yaml
        └── launch/
            └── full_mapping.launch.py
```

## ⚠️ Önemli Notlar

1. **QoS BEST_EFFORT:** PX4 DDS publisher'ları BEST_EFFORT kullanır. `px4_to_imu_bridge.py` bunu doğru şekilde handle eder.

2. **Frame ID'ler:** URDF'deki link adları (`laser_frame`, `imu_link`) driver config'lerindeki `frame_id` ile **birebir aynı** olmalı.

3. **RF2O Output:** RF2O `/rf2o/odom` topic'ini yayınlar (remap ile garanti edilir).

4. **EKF Output:** EKF `/odometry/filtered` topic'ini yayınlar.

5. **TELEM2 MAVLink:** TELEM2'yi uXRCE-DDS'e almak için `MAV_1_CONFIG=0` ile MAVLink'i kapatman gerekir.

## 🔧 Sorun Giderme

Eğer sorun yaşarsanız:

1. **"QoS incompatible RELIABILITY" hatası:**
   - `px4_to_imu_bridge.py` BEST_EFFORT QoS kullanıyor, kontrol edin

2. **"No transform from [base_link] to [laser_frame]":**
   - URDF'deki link adı ile driver config'deki `frame_id` eşleşiyor mu kontrol edin

3. **"Fixed frame [map] does not exist":**
   - RViz2'de Fixed Frame'i `odom` veya `base_link` yapın, SLAM başladıktan sonra `map` oluşur

4. **Lidar scan gelmiyor:**
   - `/dev/ydlidar_g2` var mı kontrol edin: `ls -l /dev/ydlidar_g2`
   - YDLIDAR node çalışıyor mu: `ros2 node list | grep ydlidar`

5. **IMU gelmiyor:**
   - MicroXRCEAgent çalışıyor mu kontrol edin
   - PX4 topic'leri var mı: `ros2 topic list | grep fmu`

---

**İyi çalışmalar! 🚀**

