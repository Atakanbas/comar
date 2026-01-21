# px4_msgs Build Hatası Çözümü

## 🔴 Sorun

`px4_msgs` paketi build edilirken şu hata oluşuyor:

```
CMake Error at cmake_install.cmake:116 (file):
  file INSTALL cannot copy file
  ".../gimbal_controls__rosidl_typesupport_fastrtps_cpp.hpp"
  to
  ".../install/px4_msgs/include/px4_msgs/px4_msgs/msg/detail/...":
  No such file or directory.
```

## 🔍 Neden

Install dizini yolu (`install/px4_msgs/include/px4_msgs/px4_msgs/...`) nested path sorunu veya dizin yapısı eksik olabilir.

## ✅ Çözümler

### Çözüm 1: Install Dizini Önceden Oluştur (Önerilen)

```bash
# Install dizini yapısını oluştur
mkdir -p install/px4_msgs/include/px4_msgs/px4_msgs/msg/detail
mkdir -p install/px4_msgs/lib
mkdir -p install/px4_msgs/share/px4_msgs

# Build et
colcon build --packages-select px4_msgs
```

### Çözüm 2: Arka Planda Build Et

`px4_msgs` build'i uzun sürer (10-20 dakika). Arka planda çalıştır:

```bash
bash build_px4_msgs_background.sh
```

İlerlemeyi kontrol et:
```bash
tail -f /tmp/px4_msgs_build.log
```

### Çözüm 3: Tam Temizlik ve Yeniden Build

```bash
# Tam temizlik
rm -rf build/px4_msgs install/px4_msgs log/px4_msgs

# Install dizini yapısını oluştur
mkdir -p install/px4_msgs/include/px4_msgs/px4_msgs/msg/detail

# Build et
colcon build --packages-select px4_msgs --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### Çözüm 4: px4_msgs'i Atla (Geçici)

Eğer `px4_msgs` şu an gerekli değilse:

```bash
colcon build --packages-ignore px4_msgs
```

**NOT:** `enelsis_px4_bridge` `px4_msgs`'e bağımlı, bu yüzden bu paket build edilemez.

## 📝 Notlar

- `px4_msgs` build'i **uzun sürer** (10-20 dakika) - sabırlı ol
- Build sırasında CPU kullanımı yüksek olabilir
- Arka planda çalıştırırsan, build tamamlandığında tüm workspace'i build edebilirsin

## 🚀 Build Tamamlandıktan Sonra

```bash
# Tüm workspace'i build et
colcon build

# Veya sadece gerekli paketleri
colcon build --packages-select enelsis_bringup enelsis_px4_bridge
```





