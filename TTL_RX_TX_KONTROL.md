# 🔌 TTL RX/TX Bağlantı Kontrolü Rehberi

**Tarih:** 2025-12-23  
**Amaç:** TTL-USB adaptörünün RX/TX bağlantılarının doğru olup olmadığını kontrol etmek

---

## 📋 İÇİNDEKİLER

1. [Loopback Test (Önerilen)](#loopback-test-önerilen)
2. [LED Kontrolü](#led-kontrolü)
3. [Serial Port Test Araçları](#serial-port-test-araçları)
4. [Multimetre ile Kontrol](#multimetre-ile-kontrol)
5. [PX4 ile Test](#px4-ile-test)

---

## 🔄 LOOPBACK TEST (ÖNERİLEN)

### Yöntem 1: Basit Loopback Test

**Gereksinimler:**
- TTL-USB adaptörü
- Jumper kablosu veya kısa tel

**Adımlar:**

1. **TTL adaptörünü PC'ye bağlayın** (PX4'e bağlı olmamalı)

2. **Port'u tespit edin:**
   ```bash
   ls -l /dev/serial/by-id/ | grep -i prolific
   # veya
   dmesg | tail -20
   # Port'u bulun (örn: /dev/ttyUSB0)
   ```

3. **Loopback bağlantısı yapın:**
   - TTL adaptörünün **TX** pinini **RX** pinine bağlayın (jumper kablosu ile)
   - **GND** pinini de bağlayın (referans için)

4. **Test script'i çalıştırın:**
   ```bash
   # Test script'i oluştur
   cat > /tmp/ttl_loopback_test.sh << 'EOF'
   #!/bin/bash
   PORT="/dev/ttyUSB0"  # Port'unuzu buraya yazın
   BAUD=921600
   
   echo "TTL Loopback Test"
   echo "Port: $PORT"
   echo "Baudrate: $BAUD"
   echo ""
   echo "TX'i RX'e bağladınız mı? (y/n)"
   read -r answer
   
   if [ "$answer" != "y" ]; then
       echo "Lütfen TX'i RX'e bağlayın ve tekrar deneyin"
       exit 1
   fi
   
   # Port'u ayarla
   stty -F "$PORT" $BAUD cs8 -cstopb -parenb raw
   
   # Test verisi gönder
   echo "Test verisi gönderiliyor..."
   echo "TEST123" > "$PORT"
   
   # Geri al
   echo "Geri alınıyor (3 saniye)..."
   timeout 3 cat < "$PORT" | head -10
   
   echo ""
   echo "Eğer 'TEST123' görürseniz, TX/RX çalışıyor ✅"
   echo "Eğer hiçbir şey görmezseniz, bağlantı yanlış ❌"
   EOF
   
   chmod +x /tmp/ttl_loopback_test.sh
   /tmp/ttl_loopback_test.sh
   ```

5. **Sonuç:**
   - ✅ **"TEST123" görürseniz:** TX/RX doğru bağlı
   - ❌ **Hiçbir şey görmezseniz:** Bağlantı yanlış veya adaptör bozuk

---

### Yöntem 2: Python ile Loopback Test

```bash
# Python script'i oluştur
cat > /tmp/ttl_test.py << 'EOF'
#!/usr/bin/env python3
import serial
import time
import sys

PORT = "/dev/ttyUSB0"  # Port'unuzu buraya yazın
BAUD = 921600

print("TTL Loopback Test")
print(f"Port: {PORT}")
print(f"Baudrate: {BAUD}")
print("")
print("TX'i RX'e bağladınız mı? (y/n)")
answer = input().strip().lower()

if answer != "y":
    print("Lütfen TX'i RX'e bağlayın ve tekrar deneyin")
    sys.exit(1)

try:
    ser = serial.Serial(PORT, BAUD, timeout=1)
    print("Port açıldı")
    print("")
    
    # Test verisi gönder
    test_data = b"TEST123\n"
    print(f"Gönderiliyor: {test_data.decode().strip()}")
    ser.write(test_data)
    time.sleep(0.1)
    
    # Geri al
    print("Geri alınıyor...")
    received = ser.read(len(test_data))
    
    if received == test_data:
        print("✅ BAŞARILI! TX/RX doğru bağlı")
        print(f"Alınan: {received.decode().strip()}")
    else:
        print("❌ BAŞARISIZ! Bağlantı yanlış veya adaptör bozuk")
        print(f"Beklenen: {test_data}")
        print(f"Alınan: {received}")
    
    ser.close()
except Exception as e:
    print(f"❌ HATA: {e}")
EOF

chmod +x /tmp/ttl_test.py
python3 /tmp/ttl_test.py
```

---

## 💡 LED KONTROLÜ

### TTL Adaptörü LED'leri

Çoğu TTL-USB adaptöründe LED'ler vardır:

- **TX LED:** Veri gönderilirken yanar
- **RX LED:** Veri alınırken yanar
- **Power LED:** Adaptör çalışıyorsa yanar

### Test:

1. **TTL adaptörünü PC'ye bağlayın**

2. **Veri gönderin:**
   ```bash
   PORT="/dev/ttyUSB0"  # Port'unuzu buraya yazın
   stty -F "$PORT" 921600 cs8 -cstopb -parenb raw
   
   # Sürekli veri gönder
   while true; do
       echo "TEST" > "$PORT"
       sleep 0.1
   done
   ```

3. **LED'leri gözlemleyin:**
   - ✅ **TX LED yanıyorsa:** TX çalışıyor
   - ✅ **RX LED yanıyorsa:** RX çalışıyor (veri alınıyorsa)
   - ❌ **LED yanmıyorsa:** Adaptör bozuk veya port yanlış

---

## 🔧 SERIAL PORT TEST ARAÇLARI

### Minicom ile Test

```bash
# Minicom kurulumu
sudo apt-get install minicom

# Port'u aç
PORT="/dev/ttyUSB0"  # Port'unuzu buraya yazın
sudo minicom -D "$PORT" -b 921600

# Minicom'da:
# - Yazdığınız karakterler TX üzerinden gider
# - Gelen karakterler RX üzerinden gelir
# - Loopback test için TX'i RX'e bağlayın
```

### Screen ile Test

```bash
# Screen kurulumu
sudo apt-get install screen

# Port'u aç
PORT="/dev/ttyUSB0"  # Port'unuzu buraya yazın
screen "$PORT" 921600

# Screen'de:
# - Yazdığınız karakterler TX üzerinden gider
# - Gelen karakterler RX üzerinden gelir
# - Çıkmak için: Ctrl+A, sonra K, sonra Y
```

---

## 📏 MULTİMETRE İLE KONTROL

### Voltaj Kontrolü

1. **Multimetreyi DC voltaj moduna alın**

2. **TTL adaptörünü PC'ye bağlayın** (PX4'e bağlı olmamalı)

3. **Ölçümler:**
   - **GND → GND:** 0V (referans)
   - **TX → GND:** Veri gönderilirken değişken voltaj (0-3.3V arası)
   - **RX → GND:** Veri alınırken değişken voltaj (0-3.3V arası)

4. **Test:**
   ```bash
   # Veri gönder
   PORT="/dev/ttyUSB0"
   stty -F "$PORT" 921600 cs8 -cstopb -parenb raw
   echo "TEST" > "$PORT"
   ```
   
   - ✅ **TX pininde voltaj değişiyorsa:** TX çalışıyor
   - ❌ **TX pininde voltaj değişmiyorsa:** TX çalışmıyor veya bağlantı yanlış

---

## 🚁 PX4 İLE TEST

### Yöntem: PX4'ten Veri Gönderme

1. **TTL adaptörünü PX4 TELEM2'ye bağlayın**

2. **PC'de port'u dinleyin:**
   ```bash
   PORT="/dev/ttyUSB0"  # veya /dev/px4_telem2
   stty -F "$PORT" 921600 cs8 -cstopb -parenb raw
   
   # Veri dinle
   cat "$PORT"
   ```

3. **QGC'de test komutu gönderin:**
   ```bash
   # QGC → MAVLink Console → nsh
   # PX4'ten veri göndermek için (eğer mümkünse)
   ```

4. **PC'de veri görünüyorsa:**
   - ✅ **RX çalışıyor**
   - ❌ **Veri görünmüyorsa:** RX bağlantısı yanlış veya PX4 veri göndermiyor

---

## 🔍 PX4 TELEM2 PINOUT

### Standart TELEM2 Pinout (Pixhawk 6X):

| Pin | İsim | Açıklama | TTL Adaptörü |
|-----|------|----------|--------------|
| 1 | **GND** | Ground | GND |
| 2 | **5V** | Power (opsiyonel) | - |
| 3 | **TX** | Transmit (PX4 → PC) | **RX** (adaptör tarafında) |
| 4 | **RX** | Receive (PC → PX4) | **TX** (adaptör tarafında) |

**ÖNEMLİ:**
- PX4 **TX** → Adaptör **RX** (veri PX4'ten PC'ye)
- PX4 **RX** → Adaptör **TX** (veri PC'den PX4'e)
- **GND** → **GND** (her zaman bağlı olmalı)

---

## ✅ DOĞRU BAĞLANTI KONTROL LİSTESİ

- [ ] TTL adaptörü PC'ye bağlı
- [ ] Port tespit edildi (`/dev/ttyUSB0` veya `/dev/ttyUSB2`)
- [ ] Loopback test yapıldı (TX → RX)
- [ ] Loopback test'te veri geri alındı ✅
- [ ] LED'ler yanıyor (veri gönderilirken)
- [ ] PX4 TELEM2'ye doğru bağlandı:
  - [ ] PX4 TX → Adaptör RX
  - [ ] PX4 RX → Adaptör TX
  - [ ] GND → GND

---

## 🛠️ SORUN GİDERME

### Sorun 1: Loopback Test'te Veri Geri Alınamıyor

**Nedenler:**
- TX/RX bağlantısı yanlış
- Adaptör bozuk
- Port yanlış

**Çözüm:**
1. Bağlantıyı kontrol edin (TX → RX)
2. Farklı bir adaptör deneyin
3. Port'u kontrol edin (`dmesg | tail -20`)

### Sorun 2: LED'ler Yanmıyor

**Nedenler:**
- Adaptör bozuk
- Port yanlış
- Güç sorunu

**Çözüm:**
1. Adaptörü farklı USB portuna takın
2. Adaptörü farklı bir PC'de deneyin
3. Yeni adaptör alın

### Sorun 3: PX4'ten Veri Gelmiyor

**Nedenler:**
- RX bağlantısı yanlış (PX4 TX → Adaptör RX)
- PX4 veri göndermiyor
- Baudrate uyumsuzluğu

**Çözüm:**
1. Bağlantıyı kontrol edin (PX4 TX → Adaptör RX)
2. QGC'de `uxrce_dds_client status` kontrol edin
3. Baudrate'i kontrol edin (921600)

---

## 📝 HIZLI TEST SCRIPT'İ

```bash
#!/bin/bash
# TTL RX/TX Hızlı Test

PORT="/dev/ttyUSB0"  # Port'unuzu buraya yazın
BAUD=921600

echo "TTL RX/TX Hızlı Test"
echo "Port: $PORT"
echo "Baudrate: $BAUD"
echo ""
echo "1. TTL adaptörünü PC'ye bağlayın (PX4'e bağlı olmamalı)"
echo "2. TX pinini RX pinine bağlayın (loopback)"
echo ""
read -p "Hazır mısınız? (Enter: devam): "

# Port'u ayarla
stty -F "$PORT" $BAUD cs8 -cstopb -parenb raw 2>/dev/null || {
    echo "❌ Port açılamadı: $PORT"
    exit 1
}

# Test verisi gönder
echo "Test verisi gönderiliyor..."
echo "TEST123" > "$PORT"

# Geri al
echo "Geri alınıyor (2 saniye)..."
timeout 2 cat < "$PORT" | head -1

echo ""
echo "Eğer 'TEST123' görürseniz, TX/RX çalışıyor ✅"
```

---

**Son Güncelleme:** 2025-12-23  
**Durum:** ✅ Rehber hazır
