# Arduino Encoder I2C Module - Build Instructions

## Clean Build ve Flash

Modül build sistemine eklendi. Şimdi clean build yapman gerekiyor:

```bash
# Clean build (eski build dosyalarını temizle)
make clean

# Build
make px4_fmu-v6x_default

# Flash
make px4_fmu-v6x_default upload
```

## Test

NSH console'da:

```bash
# Modülü başlat
arduino_enc_i2c start -b 4 -a 0x10 -p 50 -f 100000

# Status kontrol
arduino_enc_i2c status

# uORB mesajını dinle
listener arduino_encoder

# Modülü durdur
arduino_enc_i2c stop
```

## Sorun Giderme

Eğer hala "command not found" hatası alıyorsan:

1. **Build log kontrol**: Build sırasında `arduino_enc_i2c` modülünün build edildiğini kontrol et:
   ```bash
   make px4_fmu-v6x_default 2>&1 | grep arduino_enc_i2c
   ```

2. **Kconfig kontrol**: Modülün enable olduğunu kontrol et:
   ```bash
   grep CONFIG_MODULES_ARDUINO_ENC_I2C build/px4_fmu-v6x_default/.config
   ```
   Çıktı: `CONFIG_MODULES_ARDUINO_ENC_I2C=y` olmalı

3. **Binary kontrol**: Modülün binary'de olduğunu kontrol et:
   ```bash
   strings build/px4_fmu-v6x_default/px4 | grep arduino_enc_i2c
   ```

## Notlar

- Modül adı: `arduino_enc_i2c` (küçük harf, alt çizgi ile)
- I2C bus: 4 (default)
- I2C address: 0x10 (default)
- Poll interval: 50 ms (default)
- I2C frequency: 100000 Hz (default, 400000 de destekleniyor)






