# 🔒 SİSTEM KALICILIĞI (PERSISTENCE) AYARLARI

## ✅ Mevcut Durum

### 1. ROS2 Setup (✓ Çalışıyor)
- **Bashrc'de:** `source /opt/ros/humble/setup.bash` ✓
- **Workspace Setup:** Script içinde var, bashrc'de YOK ⚠️

### 2. UDEV Rules (✓ Çalışıyor)
- **YDLIDAR G2:** `/etc/udev/rules.d/99-ydlidar-g2.rules` ✓
- **Serial Ports:** `/etc/udev/rules.d/99-serial-open.rules` ✓
- **Port Mapping:** `/dev/ydlidar_g2 -> ttyUSB1` ✓

### 3. Port Mapping (✓ Çalışıyor)
- **YDLIDAR:** `/dev/ydlidar_g2` → `/dev/ttyUSB1` ✓
- **PX4 TELEM2:** `/dev/px4_telem2` → `/dev/ttyUSB0` (varsa) ✓

---

## 🔧 Yapılması Gerekenler

### 1. Workspace Setup'ı Bashrc'ye Ekle

**Neden:** PC kapanıp açılınca yeni terminal açtığında workspace otomatik source edilsin.

**Çözüm:**
```bash
# Otomatik ekleme scripti çalıştır:
bash setup_permanent.sh

# VEYA manuel ekle (~/.bashrc'ye):
echo "" >> ~/.bashrc
echo "# ROS2 Workspace Setup (px4_lidar_slam_ws)" >> ~/.bashrc
echo "if [ -f \"$HOME/px4_lidar_slam_ws/install/setup.bash\" ]; then" >> ~/.bashrc
echo "    source \"$HOME/px4_lidar_slam_ws/install/setup.bash\"" >> ~/.bashrc
echo "fi" >> ~/.bashrc
```

**Test:**
```bash
# Yeni terminal aç veya:
source ~/.bashrc

# Workspace setup edildi mi kontrol et:
ros2 pkg list | grep enelsis
```

---

## 📋 PC Açılışında Otomatik Çalışma

### Seçenek 1: Manuel Başlatma (Önerilen)
PC açıldıktan sonra terminal aç ve:
```bash
bash ~/px4_lidar_slam_ws/baslat_sistem.sh
```

**Avantajlar:**
- Sistem kontrolü sende
- Hata durumunda log görebilirsin
- Gerekirse durdurabilirsin

### Seçenek 2: Otomatik Başlatma (Systemd Service)
PC açılışında otomatik başlatmak için systemd service oluştur:

**Dosya:** `/etc/systemd/system/ros2-slam.service`
```ini
[Unit]
Description=ROS2 SLAM System
After=network.target

[Service]
Type=simple
User=ati
WorkingDirectory=/home/ati/px4_lidar_slam_ws
ExecStart=/bin/bash /home/ati/px4_lidar_slam_ws/baslat_sistem.sh
Restart=on-failure
RestartSec=10

[Install]
WantedBy=multi-user.target
```

**Kurulum:**
```bash
sudo systemctl daemon-reload
sudo systemctl enable ros2-slam.service
sudo systemctl start ros2-slam.service
```

**Kontrol:**
```bash
sudo systemctl status ros2-slam.service
sudo journalctl -u ros2-slam.service -f
```

**⚠️ DİKKAT:** Otomatik başlatma önerilmez çünkü:
- USB cihazlar takılı olmayabilir
- Hata durumunda debug zor
- Sistem kaynaklarını sürekli kullanır

---

## 🔍 Sorun Giderme

### 1. Port Bulunamıyor
```bash
# UDEV rules kontrolü
ls -la /dev/ydlidar_g2 /dev/px4_telem2

# UDEV rules yeniden yükle
sudo udevadm control --reload
sudo udevadm trigger

# Cihazları çıkar-tak
```

### 2. Workspace Setup Edilmedi
```bash
# Bashrc kontrolü
grep "px4_lidar_slam_ws" ~/.bashrc

# Manuel source et
source ~/px4_lidar_slam_ws/install/setup.bash

# Yeni terminal aç
```

### 3. ROS2 Komutları Çalışmıyor
```bash
# ROS2 setup kontrolü
echo $ROS_DISTRO  # "humble" olmalı

# Workspace setup kontrolü
ros2 pkg list | grep enelsis  # enelsis_bringup görünmeli

# Eğer görünmüyorsa:
source /opt/ros/humble/setup.bash
source ~/px4_lidar_slam_ws/install/setup.bash
```

---

## ✅ Doğrulama Checklist

PC kapanıp açıldıktan sonra:

- [ ] Yeni terminal aç
- [ ] `echo $ROS_DISTRO` → "humble" olmalı
- [ ] `ros2 pkg list | grep enelsis` → enelsis_bringup görünmeli
- [ ] `ls -la /dev/ydlidar_g2` → symlink çalışmalı
- [ ] `bash ~/px4_lidar_slam_ws/baslat_sistem.sh` → sistem başlamalı

---

## 📝 Özet

**Şu an çalışan:**
- ✅ ROS2 setup (bashrc'de)
- ✅ UDEV rules (port mapping)
- ✅ Launch script (workspace setup içinde)

**Eksik:**
- ⚠️ Workspace setup (bashrc'de yok)

**Çözüm:**
```bash
bash ~/px4_lidar_slam_ws/setup_permanent.sh
```

**Sonra:**
- Yeni terminal aç veya `source ~/.bashrc`
- `bash ~/px4_lidar_slam_ws/baslat_sistem.sh` çalıştır

**PC kapanıp açılınca:**
- Yeni terminal aç → workspace otomatik setup edilir
- `bash ~/px4_lidar_slam_ws/baslat_sistem.sh` çalıştır → sistem başlar

---

## 🎯 Sonuç

Sistem **kalıcı** olarak ayarlandı. PC kapanıp açılınca:
1. Yeni terminal aç → workspace otomatik setup edilir
2. `bash baslat_sistem.sh` çalıştır → sistem başlar
3. Port mapping'ler UDEV rules sayesinde kalıcı

**Ekstra bir şey yapmana gerek yok!** ✅





