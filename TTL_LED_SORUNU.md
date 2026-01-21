# 🔧 TTL LED Sorunu - Mavi Işık Yanıp Sönüyor

## 🔍 Sorun Analizi

### Normal Durum:
- **Bağlanma aşaması:** Mavi LED yanıyor
- **Bağlantı kurulunca:** Mavi LED sönüyor, **2 kırmızı LED** aynı anda yanıyor

### Şu Anki Durum:
- **Mavi LED yanıp sönüyor** → Bağlantı tam kurulmamış!

---

## 🎯 Olası Nedenler

### 1. Handshake Tamamlanmamış
**Neden:** Agent ve PX4 arasında handshake tamamlanmamış.

**Belirtiler:**
- QGC'de: `Running, connected` görünüyor
- Agent log'larında veri alışverişi var
- Ama TTL LED mavi yanıp sönüyor

**Çözüm:** Her iki tarafı da yeniden başlatmak.

### 2. Port/Baudrate Uyumsuzluğu
**Neden:** Agent ve PX4 farklı baudrate'te çalışıyor olabilir.

**Kontrol:**
- Agent: `-b 921600`
- PX4: `SER_TEL2_BAUD = 921600`

### 3. Agent-PX4 Senkronizasyon Sorunu
**Neden:** Agent ve PX4 aynı anda başlatılmamış.

**Çözüm:** Doğru sırayla başlatmak:
1. PX4 tarafını başlat (QGC'de)
2. Agent'ı başlat (PC'de)

---

## ✅ ÇÖZÜM ADIMLARI

### Yöntem 1: Otomatik Script (Önerilen)

```bash
cd ~/px4_lidar_slam_ws
bash ttl_led_duzelt.sh
```

Bu script:
1. Agent'ı durdurur
2. Port'u temizler
3. PX4 tarafını yeniden başlatmanızı ister
4. Agent'ı yeniden başlatır
5. Handshake için bekler (20 saniye)
6. Durumu kontrol eder

---

### Yöntem 2: Manuel Düzeltme

#### Adım 1: Agent'ı Durdur
```bash
sudo pkill -9 -f MicroXRCEAgent
sudo fuser -k /dev/px4_telem2 2>/dev/null || true
sleep 2
```

#### Adım 2: PX4 Tarafını Yeniden Başlat (QGC'de)
**QGC → MAVLink Console → nsh:**
```bash
uxrce_dds_client stop
sleep 2
uxrce_dds_client start -t serial -d /dev/ttyS4 -b 921600
uxrce_dds_client status
```

**Beklenen:**
```
INFO  [uxrce_dds_client] Running, connected
INFO  [uxrce_dds_client] Using transport: serial
```

#### Adım 3: Agent'ı Yeniden Başlat (PC'de)
```bash
cd ~/px4_lidar_slam_ws
bash baslat_sistem.sh
```

**VEYA manuel:**
```bash
sudo nice -n -10 env LD_LIBRARY_PATH="$LD_LIBRARY_PATH" MicroXRCEAgent serial --dev /dev/px4_telem2 -b 921600 -v 6 > logs/microxrce_agent.log 2>&1 &
```

#### Adım 4: Handshake İçin Bekle
**20-30 saniye bekle** (handshake tamamlanması için)

#### Adım 5: Kontrol Et
**QGC'de:**
```bash
uxrce_dds_client status
# Beklenen: "Running, connected"
```

**TTL LED:**
- ✅ **Normal:** Mavi sönmeli, 2 kırmızı yanmalı
- ❌ **Sorun:** Mavi yanıp sönüyorsa → Adım 2-3'ü tekrarla

**ROS2 topic'leri:**
```bash
source /opt/ros/humble/setup.bash
source ~/px4_lidar_slam_ws/install/setup.bash
ros2 topic list | grep fmu/out
# Beklenen: En az 5-10 topic görünmeli
```

---

## 🔍 DOĞRULAMA

### 1. TTL LED Durumu
- ✅ **Normal:** Mavi sönmüş, 2 kırmızı yanıyor
- ❌ **Sorun:** Mavi yanıp sönüyor

### 2. QGC Durumu
```bash
uxrce_dds_client status
```
- ✅ **Beklenen:** `Running, connected`
- ❌ **Sorun:** `Running, disconnected`

### 3. Agent Log
```bash
tail -30 ~/px4_lidar_slam_ws/logs/microxrce_agent.log
```
- ✅ **Beklenen:** `send_message` ve `recv_message` görünmeli
- ❌ **Sorun:** Hata mesajları görünüyor

### 4. ROS2 Topic'leri
```bash
ros2 topic list | grep fmu/out | wc -l
```
- ✅ **Beklenen:** ≥5 topic
- ❌ **Sorun:** 0 topic

---

## ⚠️ ÖNEMLİ NOTLAR

1. **Başlatma Sırası:**
   - **ÖNCE:** PX4 tarafını başlat (QGC'de)
   - **SONRA:** Agent'ı başlat (PC'de)

2. **Handshake Süresi:**
   - Handshake tamamlanması için **20-30 saniye** bekle
   - Bu süre içinde TTL LED mavi yanıp sönebilir (normal)

3. **Port Kontrolü:**
   - PC: `/dev/px4_telem2` → `/dev/ttyUSB1`
   - PX4: `/dev/ttyS4` (TELEM2)
   - Her ikisi de aynı fiziksel portu kullanmalı

4. **Baudrate:**
   - Agent: `-b 921600`
   - PX4: `SER_TEL2_BAUD = 921600`
   - Her ikisi de aynı olmalı

---

## 🎯 SONUÇ

**Mavi LED yanıp sönüyorsa:**
1. Her iki tarafı da yeniden başlat
2. Doğru sırayla başlat (PX4 önce, Agent sonra)
3. Handshake için 20-30 saniye bekle
4. TTL LED kontrol et (mavi sönmeli, 2 kırmızı yanmalı)

**Normal durum:**
- Mavi LED sönmüş
- 2 kırmızı LED yanıyor
- QGC'de: `Running, connected`
- ROS2 topic'leri geliyor

---

**Son Güncelleme:** 2025-12-25  
**Durum:** Rehber hazır

