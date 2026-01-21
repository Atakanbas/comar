# Diagnostic: Arduino Encoder I2C Module

## Durum
Modül NSH'de görünmüyor ("command not found").

## Kontrol Edilenler
✅ Board config'de `CONFIG_MODULES_ARDUINO_ENC_I2C=y` var
✅ CMakeLists.txt doğru
✅ Main fonksiyonu `__EXPORT` ile export edilmiş
✅ Kconfig dosyası doğru

## Muhtemel Sorun
**Build yapılmamış veya flash edilmemiş.**

## Çözüm Adımları

### 1. Build Yap
```bash
# Clean build
make clean

# Build
make px4_fmu-v6x_default 2>&1 | tee build.log

# Build log'unda modülü ara
grep -i "arduino_enc" build.log
```

### 2. Kontrol Et
```bash
# Modülün binary'de olduğunu kontrol et
strings build/px4_fmu-v6x_default/px4 | grep arduino_enc_i2c

# Config'de enable olduğunu kontrol et
grep CONFIG_MODULES_ARDUINO_ENC_I2C build/px4_fmu-v6x_default/.config

# Modül build dizinini kontrol et
ls -la build/px4_fmu-v6x_default/src/modules/arduino_enc_i2c/
```

### 3. Flash Et
```bash
make px4_fmu-v6x_default upload
```

### 4. NSH'de Test Et
```bash
arduino_enc_i2c start -b 4 -a 0x10 -p 50 -f 100000
arduino_enc_i2c status
```

## Eğer Hala Görünmüyorsa

### Build hatası var mı?
```bash
grep -i "error.*arduino" build.log
```

### Modül build edilmiş mi?
```bash
ls -la build/px4_fmu-v6x_default/src/modules/arduino_enc_i2c/*.a
```

### Binary'de main fonksiyonu var mı?
```bash
nm build/px4_fmu-v6x_default/px4 | grep arduino_enc_i2c_main
```

## Not
PX4 modülleri **compile-time'da** binary'ye dahil edilir. Runtime'da yüklenmez. Bu yüzden build yapmadan modül NSH'de görünmez.






