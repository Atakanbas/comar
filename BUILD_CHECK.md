# Build Kontrol Listesi

## 1. Clean Build Yap

```bash
# Eski build'i temizle
make clean

# Build et (verbose mode ile hataları görmek için)
make px4_fmu-v6x_default 2>&1 | tee build.log
```

## 2. Build Log'unda Kontrol Et

Build log'unda şunları ara:

```bash
# Modülün build edildiğini kontrol et
grep -i "arduino_enc_i2c" build.log

# Hata var mı kontrol et
grep -i "error.*arduino" build.log

# Kconfig'de enable olduğunu kontrol et
grep "CONFIG_MODULES_ARDUINO_ENC_I2C" build.log
```

## 3. Binary'de Kontrol Et

```bash
# Modülün binary'de olduğunu kontrol et
strings build/px4_fmu-v6x_default/px4 | grep arduino_enc_i2c

# Main fonksiyonunun export edildiğini kontrol et
nm build/px4_fmu-v6x_default/px4 | grep arduino_enc_i2c_main
```

## 4. Flash Et

```bash
make px4_fmu-v6x_default upload
```

## 5. NSH'de Test Et

```bash
arduino_enc_i2c start -b 4 -a 0x10 -p 50 -f 100000
arduino_enc_i2c status
listener arduino_encoder
```

## Olası Sorunlar

### "command not found" hatası:
1. **Build yapılmamış**: `make clean && make px4_fmu-v6x_default`
2. **Modül build edilmemiş**: Build log'unda hata var mı kontrol et
3. **Flash edilmemiş**: `make px4_fmu-v6x_default upload`
4. **Kconfig enable edilmemiş**: `boards/px4/fmu-v6x/default.px4board` dosyasında `CONFIG_MODULES_ARDUINO_ENC_I2C=y` olmalı

### Build hatası:
- Hata mesajını paylaş, birlikte çözelim






