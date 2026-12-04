[English](README.md) | [Türkçe](README.tr.md)

# ArduPilot Quectel LG290P GNSS Sürücüsü

[Quectel LG290P (03)](https://www.quectel.com/product/gnss-lg290p/) quad-band (L1/L2/L5/E6) multi-constellation RTK GNSS alıcısı için geliştirilmiş yerel (native) **ArduPilot (`AP_GPS`)** sürücüsüdür (`GPS_TYPE = 27`, `QuectelLG290P`).

> **Hedef ArduPilot Sürümü:** `ArduPilot 4.7` (`ArduPilot-4.7` dalı / `Copter-4.7.3` ve `Plane-4.7.3` stable, commit `7881f7523e` tabanlı)  
> **Protokol Referansı:** *Quectel LG290P GNSS Protocol Specification V1.0.0*

---

## Ne İşe Yarar?

Standart NMEA sürücüleri (`GPS_TYPE = 5`) LG290P'nin yüksek hassasiyetli konum/hız hata kestirimlerini, 3B hız vektörünü, tam sayı ölçekli koordinatlarını ve RTK yapılandırmasını kullanamaz. `AP_GPS_QUECTEL` sürücüsü, alıcıyla NMEA 0183 V4.11 + Quectel'in tescilli `$PQTM` komut/mesaj protokolü üzerinden haberleşerek tekli Rover + RTCM3 RTK senaryolarında tam entegrasyon sağlar:

* **Otomatik Algılama (`AUTO` veya `GPS_TYPE = 27`):** Baud taraması sırasında `$PQTMVERNO*58` sorgusu gönderir; `$PQTMVERNO,LG290P...` yanıtı veya açılış `$PQTMVER,1,MODULE,LG290P...` banner'ı ile modülü otomatik tanır. `GPS_TYPE = 27` açıkça seçiliyse herhangi bir NMEA akışında da sürücüyü başlatır.
* **Kalıcı Olmayan (Non-Persistent) Başlangıç Yapılandırması:** `GPS_AUTO_CONFIG != 0` iken ayarları modül flash'ına yazmadan her açılışta RAM'e uygular; böylece modül başka bir sistemle tutarsız durumda bırakılmaz. Modül önceden Base modunda (`mode = 2`) kaydedilmişse otomatik olarak Rover moduna (`mode = 1`) geçirip kaydeder ve resetler.
* **Yüksek Hassasiyetli Epoch Ayrıştırma:**
  * `$PQTMPVT`: Enlem/boylam ($10^{-7}$ derece tam sayı ölçeklemeli, kayan nokta yuvarlama kaybı olmadan), MSL irtifa, geoid ayrımı (`Sep` $\rightarrow$ `undulation`), 3B NED hız (`VelN/E/D`), uydu sayısı, GPS TOW ve HDOP/VDOP.
  * `$--GGA`: RTK durum ayrımı (`RTK Fixed`, `RTK Float`, `DGPS`, `3D`, `2D`, `No Fix`) ve diferansiyel düzeltme yaşı (`<DiffAge>` $\rightarrow$ `state.rtk_age_ms`).
  * `$PQTMEPE`: Yatay (`EPE_2D`) ve dikey (`|EPE_Down|`) konum doğruluk kestirimleri (EKF3 füzyonu için).
  * `$PQTMVEL`: 3B hız doğruluk kestirimi (`SpdAcc` $\rightarrow$ `state.speed_accuracy`).
* **Zaman Damgası ve Jitter Düzeltmesi:** `check_new_itow()` üzerinden ArduPilot `JitterCorrection` ve gecikmeli örnek takibi (`lagged_sample_count`) kullanır (`get_lag() = 0.15 s`).
* **Çakışmasız RTCM3 Enjeksiyonu:** 2048 baytlık `tx_buf` (`ByteBuffer`) kuyruğu sayesinde `$PQTM` yapılandırma komutları ile yer istasyonundan/NTRIP'ten gelen RTCM3 düzeltme çerçeveleri asla birbirinin içine girmez; RTCM çerçeveleri bütün halinde yazılır veya düşürülür.
* **İsteğe Bağlı PPS Desteği:** `GPS_DRV_OPTIONS` bit 9 (`512`) ile modülün PPS çıkış pini açılıp kapatılabilir.
* **Kapsam Notu (Tekli Rover Odağı):** LG290P Protokol Spesifikasyonu V1.0.0'a göre modülün kendisi hareketli baz (moving-base) RTCM mesajları veya dual-antenna heading/baseline mesajları (`HDT`, `THS`, `RELPOS`, `PQTMTAR`) üretmemektedir ve Base modu (`mode = 2`) sabit 1 Hz istasyon modudur. Bu nedenle sürücü **tekli (veya çift bağımsız) Rover + RTCM3 RTK enjeksiyonu** için tasarlanmıştır.

---

## Depo Yapısı

```text
ardupilot-lg290p-driver/
├── README.md                                              # İngilizce dokümantasyon (varsayılan)
├── README.tr.md                                           # Türkçe dokümantasyon
├── LICENSE                                                # GPLv3
├── patches/
│   └── 0001-AP_GPS-add-Quectel-LG290P-GNSS-driver.patch   # ArduPilot-4.7 üzerine tam yama
└── src/
    └── libraries/AP_GPS/
        ├── AP_GPS_QUECTEL.h                               # Sürücü başlık dosyası
        ├── AP_GPS_QUECTEL.cpp                             # Sürücü kaynak dosyası
        └── tests/
            └── test_gps_quectel.cpp                       # GoogleTest birim testleri (11 test)
```

### ArduPilot Ağacında Değiştirilen / Eklenen Dosyalar

| Dosya | Değişiklik Özeti |
| :--- | :--- |
| `libraries/AP_GPS/AP_GPS_QUECTEL.h` | `AP_GPS_QUECTEL` sınıf tanımı ve `QUECTEL_DETECT_SETUP` |
| `libraries/AP_GPS/AP_GPS_QUECTEL.cpp` | Algılama, 14 adımlı yapılandırma, NMEA/`$PQTM` ayrıştırma, RTCM3 kuyruğu |
| `libraries/AP_GPS/tests/test_gps_quectel.cpp` | 11 adet birim testi (`FakeUART` ile uçtan uca doğrulama) |
| `libraries/AP_GPS/AP_GPS.h` | `GPS_TYPE_QUECTEL_LG290P = 27`, `QuectelEnablePPS` (bit 9), `QUECTEL_detect_state` |
| `libraries/AP_GPS/AP_GPS.cpp` | `_initialisation_blob`, algılama mantığı, 2048B RX/TX UART tamponu, parametre dokümantasyonu |
| `libraries/AP_GPS/AP_GPS_Params.cpp` | `GPS_TYPE` `@Values` listesine `27:QuectelLG290P` eklemesi |
| `libraries/AP_GPS/AP_GPS_config.h` | `AP_GPS_QUECTEL_ENABLED` derleme bayrağı |
| `libraries/AP_GPS/GPS_detect_state.h` | `struct QUECTEL_detect_state` tanımı |
| `Tools/scripts/build_options.py` | `QUECTEL` (`AP_GPS_QUECTEL_ENABLED`) build seçeneği |
| `libraries/AP_HAL/UARTDriver.h` | `FakeUART` alt sınıfı için güvenli varsayılan üye ilklendirmeleri (`{}`) |

---

## Kurulum

### Yöntem 1 — Git Yaması (`git am` / `git apply`) ile Kurulum (Önerilen)

`ArduPilot-4.7` (veya uyumlu bir dal) çalışma ağacınızın kök dizininde aşağıdaki komutları çalıştırın:

```bash
cd /path/to/ardupilot

# Yeni dal oluşturup yamayı commit olarak uygulamak için:
git checkout -b gps-quectel-lg290p
git am /path/to/ardupilot-lg290p-driver/patches/0001-AP_GPS-add-Quectel-LG290P-GNSS-driver.patch
```

Alternatif olarak commit oluşturmadan yalnızca çalışma ağacına uygulamak isterseniz:

```bash
git apply /path/to/ardupilot-lg290p-driver/patches/0001-AP_GPS-add-Quectel-LG290P-GNSS-driver.patch
```

### Yöntem 2 — Manuel Kurulum

Başka bir ArduPilot sürümüne uyarlıyorsanız:

1. `src/libraries/AP_GPS/` altındaki `AP_GPS_QUECTEL.h`, `AP_GPS_QUECTEL.cpp` ve `tests/test_gps_quectel.cpp` dosyalarını ArduPilot içindeki `libraries/AP_GPS/` altına kopyalayın.
2. `patches/0001-AP_GPS-add-Quectel-LG290P-GNSS-driver.patch` dosyasını referans alarak `AP_GPS.h`, `AP_GPS.cpp`, `AP_GPS_Params.cpp`, `AP_GPS_config.h`, `GPS_detect_state.h`, `Tools/scripts/build_options.py` ve `libraries/AP_HAL/UARTDriver.h` değişikliklerini aktarın.

---

## Derleme ve Birim Testleri

`AP_GPS_QUECTEL_ENABLED` varsayılan olarak tüm standart kartlarda (`AP_GPS_BACKEND_DEFAULT_ENABLED`) etkindir.

### Firmware Derleme

```bash
# Örnek: CubeOrangePlus için ArduCopter derleme
./waf configure --board CubeOrangePlus
./waf copter

# Flash boyutu kısıtlı kartlarda özellikle açmak/kapatmak için:
./waf configure --board <BOARD> --enable-QUECTEL
# veya devre dışı bırakmak için:
./waf configure --board <BOARD> --disable-QUECTEL
```

### Birim Testlerini Çalıştırma

```bash
./waf configure --board sitl
./waf tests --targets=libraries/AP_GPS/tests/test_gps_quectel
```

Test paketi (`AP_GPS_QUECTEL`) şu senaryoları doğrular:
* `parse_scaled` (tam sayı koordinat ölçekleme ve yuvarlama)
* `detect` (`$PQTMVERNO` ve `$PQTMVER` algılama, hatalı/başka model reddi)
* `config_commands` (14 komutun formatı, `GPS_RATE_MS` sınırlaması, `PQTMVEL` `<MsgVer>=1`, PPS seçeneği)
* `epoch` (`$PQTMPVT` + `$--GGA` + `$PQTMEPE` + `$PQTMVEL` birleştirme, `RTK_FIXED`/`RTK_FLOAT`, `rtk_age_ms`, `get_last_itow_ms()`, 2D fix koruması, `NO_FIX` temizliği)
* `configuration` ve `configuration_error_reply_moves_on`
* `auto_config_disabled` (`GPS_AUTO_CONFIG = 0` iken komut gönderilmemesi)
* `base_mode_is_switched_to_rover` (Base modunda kalmış alıcıyı otomatik Rover moduna alma)
* `rtcm_is_forwarded_whole_and_in_order` ve `rtcm_never_lands_inside_a_command`
* `startup_banner_restarts_configuration`

---

## Donanım Bağlantısı ve ArduPilot Parametreleri

### 1. Seri Port Bağlantısı
LG290P UART hattını uçuş kontrolcüsündeki boş bir UART'a çapraz bağlayın (`TX -> RX`, `RX -> TX`, `GND -> GND`).  
LG290P fabrika varsayılan baud hızı **460800 bps**'dir. ArduPilot oto-algılamada `460800` baud'u son sırada denediği için bağlantının ~9–10 saniye yerine anında kurulması adına ilgili portun baud hızını `460` yapmanız önerilir:

| Parametre | Önerilen Değer | Açıklama |
| :--- | :--- | :--- |
| `SERIALx_PROTOCOL` | `5` | GPS protokolü (`x`: bağlı UART numarası) |
| `SERIALx_BAUD` | `460` | 460800 bps (LG290P fabrika varsayılanı) |

### 2. GPS Parametreleri

| Parametre | Değer | Açıklama |
| :--- | :--- | :--- |
| `GPS_TYPE` (veya `GPS1_TYPE`) | `27` (veya `1`) | `27`: `QuectelLG290P` (önerilen), `1`: `AUTO` |
| `GPS_RATE_MS` | `100` veya `200` | Konum güncelleme periyodu (`50`–`200 ms`, yani `5–20 Hz`). `200` (5 Hz) varsayılan, `100` (10 Hz) LG290P doğal rover hızıdır |
| `GPS_AUTO_CONFIG` | `1` | `1`: Sürücü başlangıçta modülü otomatik yapılandırır.<br>`0`: Modüle hiçbir komut göndermez (QGNSS ile önceden ayarlanmış modül için) |
| `GPS_DRV_OPTIONS` | Bit 9 (`+512`)<br>Bit 4 (`+16`) | Bit 9 (`512`): LG290P donanım PPS çıkışını etkinleştirir (`100 ms` darbe)<br>Bit 4 (`16`): MSL yerine WGS84 elipsoid yüksekliği kullanır |

> **Not:** `GPS_DRV_OPTIONS` bitmask'i sıfırlanmış bir sistemde yalnızca LG290P PPS çıkışını açmak için `GPS_DRV_OPTIONS = 512` ayarlanır. Halihazırda başka bitler aktifse mevcut değere `512` eklenmelidir.

---

## Başlangıç Yapılandırma Komut Dizisi

`GPS_AUTO_CONFIG != 0` iken sürücü açılışta sırayla şu `$PQTM` komutlarını gönderir (`PQTMSAVEPAR` kullanılmaz, yalnızca aktif portun RAM ayarları güncellenir):

| Adım | Komut | Amaç |
| :---: | :--- | :--- |
| 0 | `$PQTMVERNO` | Firmware sürümü ve derleme tarihini sorgula (GCS & log için) |
| 1 | `$PQTMCFGRCVRMODE,R` | Çalışma modunu sorgula (`1`=Rover; `2` ise Rover'a çevirip kaydet & resetle) |
| 2 | `$PQTMCFGFIXRATE,W,<ms>` | `GPS_RATE_MS` ile eşleşen ölçüm hızını ayarla (`50–200 ms`) |
| 3 | `$PQTMCFGMSGRATE,W,GGA,1` | RTK kalite göstergesi ve `<DiffAge>` için GGA aç |
| 4 | `$PQTMCFGMSGRATE,W,PQTMPVT,1,1` | PVT (v1) mesajını her epoch'ta aç |
| 5 | `$PQTMCFGMSGRATE,W,PQTMEPE,1,2` | Tahmini konum hatası (v2) mesajını aç |
| 6–10 | `$PQTMCFGMSGRATE,W,{RMC,VTG,GSA,GSV,GLL},0` | Gereksiz standart NMEA cümlelerini kapat (UART bant genişliğini koru) |
| 11 | `$PQTMCFGRTK,W,1,1` | Otomatik diferansiyel / mutlak RTK modu |
| 12 | `$PQTMCFGMSGRATE,W,PQTMVEL,1,1` | Hız doğruluğu (`SpdAcc`, v1) mesajını aç |
| 13 | `$PQTMCFGPPS,W,1,0` veya `...,1,1,100,1,1,0` | `GPS_DRV_OPTIONS` bit 9 durumuna göre PPS çıkışını kapat/aç |

---

## Sorun Giderme

* **GPS hiç algılanmıyor (`NO_GPS`):**
  * `SERIALx_BAUD` değerinin LG290P UART baud hızıyla (`460` / 460800) eşleştiğini ve TX/RX kablolarının çapraz bağlandığını kontrol edin.
  * Modül önceden `Base` modunda (`mode = 2`) ve NMEA kapalı bırakıldıysa `GPS_AUTO_CONFIG = 1` ile açılışta `$PQTMVERNO` sorgusuna yanıt vererek otomatik `Rover` moduna döner (`GPS 1: LG290P switching to rover mode`).
* **`speed_accuracy` görünmüyor:**
  * LG290P protokolünde `PQTMVEL` yapılandırması `<MsgVer>=1` gerektirir; sürücü `PQTMCFGMSGRATE,W,PQTMVEL,1,1` komutunu gönderir. Eğer `GPS_AUTO_CONFIG = 0` kullanıyorsanız QGNSS üzerinden `PQTMVEL` v1'in açık olduğundan emin olun.
* **RTK Fixed/Float ara sıra 3D Fix'e düşüyor:**
  * Düşük baud hızlarında (örn. 38400 bps) `PQTMPVT` ile `GGA` arasındaki gecikme artabilir. Sürücü GGA için `100 ms` (`QUECTEL_GGA_WAIT_MS`) bekler; yüksek hızlarda (10–20 Hz) `SERIALx_BAUD = 460` kullanmanız önerilir.
  * Yer istasyonundan gelen RTCM3 akışının `GPS_INJECT_TO` parametresiyle doğru GPS örneğine yönlendirildiğini doğrulayın.

---

## Lisans

Bu sürücü ve yamalar ArduPilot ile uyumlu olarak **GNU General Public License v3.0 (GPL-3.0)** kapsamında lisanslanmıştır. Ayrıntılar için [LICENSE](LICENSE) dosyasına bakın.
