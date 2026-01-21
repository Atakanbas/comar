# PX4 Otomatik uXRCE-DDS Başlatma

## Sorun
PX4 her reboot'ta manuel olarak `uxrce_dds_client start` komutunu çalıştırmak gerekiyor.

## Çözüm: Startup Script'e Ekle

PX4'ün startup script'ine `uxrce_dds_client` komutunu ekleyerek otomatik başlatabilirsiniz.

### Yöntem 1: QGC Parameters (Önerilen)

**QGC → Parameters → Search: `UXRCE_DDS_CFG`**

1. `UXRCE_DDS_CFG = 102` (TELEM2) - Zaten ayarlı olmalı
2. `SER_TEL2_BAUD = 921600` - Zaten ayarlı olmalı
3. `UXRCE_DDS_DOM_ID = 0` - Zaten ayarlı olmalı

**NOT:** Bu parametreler ayarlıysa, PX4 boot'ta otomatik başlatmaya çalışır. Ama bazen manuel başlatmak gerekebilir.

### Yöntem 2: Startup Script (Manuel)

PX4'ün startup script'ine eklemek için:

1. **QGC → MAVLink Console → nsh:**
   ```bash
   # Mevcut startup script'i görüntüle
   cat /etc/init.d/rc.uxrce_dds
   ```

2. **Eğer script yoksa, oluştur:**
   ```bash
   # QGC'de bu komutları çalıştır (nsh console'da)
   # NOT: PX4 reboot'ta bu script çalışacak
   ```

**Alternatif:** PX4 firmware'inde `UXRCE_DDS_CFG` parametresi doğru ayarlıysa otomatik başlamalı.

### Yöntem 3: QGC'de Otomatik Başlatma (Önerilen)

**QGC → Parameters → Search: `UXRCE_DDS_CFG`**

- **Değer:** `102` (TELEM2)
- **Apply** → **Reboot PX4**

PX4 reboot'tan sonra otomatik başlamalı. Kontrol için:
```bash
uxrce_dds_client status
```

---

## Sorun Giderme

### "Running, disconnected" Durumu

**Neden:**
- PX4 tarafında `uxrce_dds_client` çalışmıyor
- VEYA PC tarafında `MicroXRCEAgent` çalışmıyor
- VEYA port eşlemesi yanlış

**Çözüm:**
1. PX4'ü reboot et
2. QGC'de kontrol: `uxrce_dds_client status`
3. PC'de kontrol: `ps aux | grep MicroXRCEAgent`
4. Port'ları kontrol et:
   - PC: `/dev/px4_telem2 → /dev/ttyUSB1`
   - PX4: `/dev/ttyS4` (TELEM2)

### TTL Işığı Yanıp Sönüyor

**Neden:**
- Veri akışı var ama handshake tamamlanmamış
- Agent ve PX4 aynı baudrate'te değil

**Çözüm:**
1. Her iki tarafta da baudrate `921600` olmalı
2. Port'ları kontrol et
3. PX4'ü reboot et

---

**Son Güncelleme:** 2025-12-25  
**Durum:** Rehber hazır

