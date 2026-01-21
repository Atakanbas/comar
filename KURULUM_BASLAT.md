# Kurulum Başlatma Talimatları

Kurulum rehberini okudum ve kurulum scriptlerini hazırladım. Aşağıdaki adımları takip edin:

## 🚀 Hızlı Başlangıç

### 1. Ana Kurulum Scriptini Çalıştırın

```bash
cd ~/px4_lidar_slam_ws
bash kurulum_scripti.sh
```

Bu script şunları yapacak:
- ✅ OS hazırlık ve temel paketler
- ✅ ROS 2 Humble Desktop kurulumu
- ✅ YDLIDAR SDK ve driver
- ✅ RF2O paketi
- ✅ px4_msgs paketi
- ✅ MicroXRCEAgent
- ✅ Tüm paketleri build etme

**Not:** Script sudo şifresi isteyecektir. Kurulum yaklaşık 15-30 dakika sürebilir.

### 2. UDEV Kurallarını Oluşturun (Fiziksel Cihazlar Gerektirir)

**Önce cihazları bağlayın:**
- YDLIDAR G2'yi USB'ye bağlayın
- Pixhawk TELEM2 USB-Seri adaptörünü bağlayın

**Sonra scripti çalıştırın:**
```bash
cd ~/px4_lidar_slam_ws
bash udev_kurallari_template.sh
```

Script size USB ID'lerini soracak. `lsusb` komutunu çalıştırıp cihazların ID'lerini bulun.

**Manuel olarak da yapabilirsiniz:**
```bash
# USB cihazlarını listele
lsusb

# YDLIDAR için (örnek ID'ler, sizinkini kullanın)
sudo nano /etc/udev/rules.d/99-ydlidar.rules
# İçerik: SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", SYMLINK+="ydlidar_g2", MODE="0666", GROUP="dialout"

# Pixhawk TELEM2 için
sudo nano /etc/udev/rules.d/99-px4_telem2.rules
# İçerik: SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", SYMLINK+="px4_telem2", MODE="0666", GROUP="dialout"

# Kuralları yükle
sudo udevadm control --reload-rules
sudo udevadm trigger
```

### 3. PX4/QGC Parametrelerini Ayarlayın

QGroundControl'de şu parametreleri ayarlayın:

1. **UXRCE_DDS_CFG** = `102` (TELEM2)
2. **SER_TEL2_BAUD** = `921600`
3. **MAV_1_CONFIG** = `0` (Disable - TELEM2'de MAVLink çakışmasını önlemek için)
4. **UXRCE_DDS_DOM_ID** = `0`

Parametreleri ayarladıktan sonra Pixhawk'ı reboot edin.

**ÖNEMLİ:** QGroundControl TELEM2'den bağlanmayacak! USB veya başka bir port kullanın.

### 4. Çalıştırma

**Terminal 1: MicroXRCEAgent**
```bash
cd ~/px4_lidar_slam_ws
source install/setup.bash
MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600
```

**Terminal 2: ROS2 Launch**
```bash
cd ~/px4_lidar_slam_ws
source install/setup.bash
ros2 launch enelsis_bringup bringup.launch.py
```

**Terminal 3: RViz2 (İsteğe bağlı)**
```bash
cd ~/px4_lidar_slam_ws
source install/setup.bash
rviz2
```

### 5. Doğrulama

Kurulum rehberindeki "13) 5 Dakikalık Doğrulama Checklist'i" bölümünü takip edin:

```bash
# Topic'leri kontrol et
ros2 topic list

# YDLIDAR verilerini kontrol et
ros2 topic echo /scan --once

# RF2O odometri verilerini kontrol et
ros2 topic echo /odom --once

# IMU verilerini kontrol et
ros2 topic echo /imu/data --once

# EKF çıktısını kontrol et
ros2 topic echo /odom_combined --once

# TF tree'yi kontrol et
ros2 run tf2_tools view_frames
```

## 📋 Dosya Yapısı

```
~/px4_lidar_slam_ws/
├── kurulum_scripti.sh          # Ana kurulum scripti
├── udev_kurallari_template.sh   # UDEV kuralları oluşturma scripti
├── KURULUM_REHBERI.md          # Detaylı kurulum rehberi
├── KURULUM_BASLAT.md           # Bu dosya
└── src/
    ├── YDLidar-SDK/            # (kurulum sonrası)
    ├── ydlidar_ros2_driver/    # (kurulum sonrası)
    ├── rf2o_laser_odometry/    # (kurulum sonrası)
    ├── px4_msgs/               # (kurulum sonrası)
    ├── Micro-XRCE-DDS-Agent/   # (kurulum sonrası)
    ├── enelsis_robot_description/
    ├── enelsis_px4_bridge/
    └── enelsis_bringup/
```

## ⚠️ Sorun Giderme

Eğer sorun yaşarsanız:

1. **KURULUM_REHBERI.md** dosyasındaki "15) Robot RViz'de Neden Oynamıyor?" bölümüne bakın
2. Log çıktılarını kontrol edin
3. `ros2 node list` ve `ros2 topic list` komutlarını çalıştırın
4. TF tree'yi kontrol edin: `ros2 run tf2_tools view_frames`

## 📚 Kaynak Linkler

- ROS2 Humble: https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debians.html
- YDLidar SDK: https://github.com/YDLIDAR/YDLidar-SDK
- RF2O: https://github.com/Adlink-ROS/rf2o_laser_odometry
- PX4 uXRCE-DDS: https://docs.px4.io/v1.14/en/middleware/uxrce_dds.html
- MicroXRCEAgent: https://github.com/eProsima/Micro-XRCE-DDS-Agent

---

**İyi çalışmalar! 🚀**

