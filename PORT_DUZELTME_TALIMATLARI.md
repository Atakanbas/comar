# 🔧 PORT DÜZELTME TALİMATLARI

**Sorun:** `/dev/ydlidar_g2` şu anda `/dev/ttyUSB0`'a işaret ediyor, ama PX4 de `/dev/ttyUSB0` kullanıyor → ÇAKIŞMA!

**Doğru Eşleme (PORT_ESLEMESI.md'ye göre):**
- YDLIDAR: `/dev/ttyUSB1` → `/dev/ydlidar_g2`
- PX4: `/dev/ttyUSB0` (direkt)

---

## ⚡ HIZLI ÇÖZÜM

### Adım 1: Cihazları Çıkar

```bash
# Tüm USB cihazları çıkar (YDLIDAR ve PX4 TTL adaptörü)
```

### Adım 2: Doğru Sırayla Tak (PORT_ESLEMESI.md'ye göre)

1. **İLK:** PX4 TTL adaptörü → `/dev/ttyUSB0` olacak
2. **İKİNCİ:** YDLIDAR G2 → `/dev/ttyUSB1` olacak

### Adım 3: UDEV Kurallarını Yeniden Yükle

```bash
cd ~/px4_lidar_slam_ws
sudo udevadm control --reload-rules
sudo udevadm trigger
```

### Adım 4: Kontrol Et

```bash
# YDLIDAR symlink'i doğru mu? (ttyUSB1 olmalı)
readlink -f /dev/ydlidar_g2
# Beklenen: /dev/ttyUSB1

# PX4 port'u mevcut mu?
ls -la /dev/ttyUSB0
```

---

## 🔧 ALTERNATİF: Manuel UDEV Kuralı Düzeltme

Eğer cihazları çıkarıp takmak istemiyorsan:

```bash
cd ~/px4_lidar_slam_ws
bash duzelt_port_eslemesi.sh
```

**VEYA manuel:**

```bash
# YDLIDAR için UDEV kuralı (ttyUSB1 → ydlidar_g2)
sudo tee /etc/udev/rules.d/99-ydlidar-g2.rules > /dev/null <<'EOF'
SUBSYSTEM=="tty", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", ATTRS{serial}=="0001", SYMLINK+="ydlidar_g2", MODE="0666", GROUP="dialout"
EOF

# UDEV kurallarını yeniden yükle
sudo udevadm control --reload-rules
sudo udevadm trigger

# Cihazları çıkarıp tekrar tak (doğru sırayla!)
```

---

## ✅ DOĞRULAMA

```bash
# YDLIDAR symlink'i
readlink -f /dev/ydlidar_g2
# Beklenen: /dev/ttyUSB1

# PX4 port'u
ls -la /dev/ttyUSB0
# Beklenen: Mevcut

# Port çakışması var mı?
lsof /dev/ttyUSB0 /dev/ttyUSB1
```

---

## 🚀 SİSTEMİ BAŞLAT

Port eşlemesi doğru olduktan sonra:

```bash
bash baslat_sistem.sh
```

**Script otomatik olarak:**
- `/dev/ydlidar_g2` kontrol eder (YDLIDAR - `/dev/ttyUSB1`'e işaret eder)
- `/dev/ttyUSB0` kontrol eder (PX4 - direkt kullanılır)
- MicroXRCEAgent'ı `/dev/ttyUSB0` üzerinden başlatır

---

## ⚠️ ÖNEMLİ

**Sök-Tak Sırası (PORT_ESLEMESI.md'ye göre):**
1. **İLK:** PX4 TTL adaptörü → `/dev/ttyUSB0`
2. **İKİNCİ:** YDLIDAR G2 → `/dev/ttyUSB1`

Bu sıra önemli! Cihazları bu sırayla tak, sonra UDEV kuralları doğru çalışacak.

---

**Port eşlemesi düzeltildikten sonra sistem çalışacak!** 🚀


