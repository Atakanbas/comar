# Hızlı Build Rehberi

## Problem
Modül build edilmemiş, bu yüzden NSH'de görünmüyor.

## Çözüm: Build Yap

```bash
# 1. Clean (eski build'i temizle)
make clean

# 2. Build (modülü build et)
make px4_fmu-v6x_default

# 3. Kontrol (modülün build edildiğini kontrol et)
ls -la build/px4_fmu-v6x_default/src/modules/arduino_enc_i2c/

# 4. Flash (Pixhawk'a yükle)
make px4_fmu-v6x_default upload
```

## Build Sonrası Kontrol

```bash
# Modülün binary'de olduğunu kontrol et
strings build/px4_fmu-v6x_default/px4 | grep arduino_enc_i2c

# Config'de enable olduğunu kontrol et
grep CONFIG_MODULES_ARDUINO_ENC_I2C build/px4_fmu-v6x_default/.config
```

## NSH'de Test

```bash
arduino_enc_i2c start -b 4 -a 0x10 -p 50 -f 100000
arduino_enc_i2c status
listener arduino_encoder
```

## Not
**Build yapmadan modül NSH'de görünmez!** PX4 modülleri compile-time'da binary'ye dahil edilir.






