# Toros GPS Lock — Hibrit Model (TEKNOFEST 2026 Savaşan İHA)

`toros-gps-lock` ve `iha-gps-takip` modellerinin güçlü yönlerini birleştiren, bağımsız C++17 GPS tabanlı hedef seçimi, aykırı veri korumalı tahmin ve 20 Hz doğrudan yatış güdümü çekirdeği.

## Öne Çıkan Özellikler

- **Çoklu Hedef Seçici (`TargetSelector`):** Mesafe, kuyruk açısı, irtifa yakınlığı ve veri tazeliği puanlaması + `%25` histerezis + **art arda aynı İHA'ya kilit yasağı** (`markLockCompleted`).
- **Tam 2B Rüzgâr Kestirimi:** Kuzey/doğu yer hızı (`vn, ve`) ile hava hızı farkından hem kafa hem yan rüzgârı `5 s` alçak geçiren filtreyle (LPF) hesaplar.
- **Kinematik Aykırı Veri Kapısı (Outlier Gate):** Sunucudan gelen tek paketlik fiziksel olarak imkânsız sıçramaları (ör. `70 m → 30 m` ani irtifa/GPS bozulması) otomatik reddeder; önceki tahminden devam eder, art arda 2 tutarlı paket gelirse kabul eder.
- **Adaptif Hava-Kütlesi CTRV Tahmincisi:** `0.7·yatış + 0.3·yön` dönüş hızı füzyonu, `2 s` dönüş ufku, `0.7 s` sıçrama yumuşatma ve geçmiş paketlerle kendi hatasını ölçen adaptif belirsizlik (`σ`).
- **Kamera-Bilinçli Mesafe & Kademeli Erken Frenleme:** Kamera HFOV + kanat açıklığından ideal kilit mesafesi (`~18–20 m`), `40–110 m` arası kademeli erken frenleme ve yakında kapanma hızı sönümlemesi.
- **20 Hz Doğrudan Yatış Güdümü (`SET_ATTITUDE_TARGET`):** Modifiye L1 (`L1_min = 38 m`) + düz uçuşta S-salınımını önleyen sönümlü LOS ileri besleme + arkadaki hedefte `±45°` tam yatış.
- **Gevşek / Son-Çare 2 s Sayısal CPA:** `10 m` üstündeki kuyruk takibine hiç müdahale etmez; yalnızca `< 8 m` acil yakınlıkta (`kapanma > 4 m/s` veya kuyrukta `< 10 m`) kısa süreli (`≥ 3 s`) `±8 m` dikey ayrışma uygular.
- **Pilot Önceliği (Şartname 6.1.7) & Saha Sınırı:** Pilot modu `GUIDED` dışına alırsa komut gönderimi anında durur ve yazılım asla geri `GUIDED` istemez.

## Akış Şeması

```mermaid
flowchart TD
    START(["20 Hz Ana Kontrol Dongusu"]) --> OWN{"Kendi IHA telemetrisi\ngecerli mi?"}
    OWN -->|"Hayir"| WAIT["Bekleme Modu\n(Guvenli Loiter)"]
    OWN -->|"Evet"| PILOT_CHK{"Ucus modu\nGUIDED mi?"}

    PILOT_CHK -->|"Hayir"| PILOT["Pilot Kontrolu\n(Komut gonderimi durur,\notomatik geri alinmaz)"]
    PILOT_CHK -->|"Evet"| WIND["1. 2B Ruzgar Kestirimi\n(Kuzey/Dogu yer hizi - hava hizi,\n5 s alcak geciren filtre)"]

    WIND --> TOUT{"Sunucu telemetrisi\ntaze mi? (<= 3.5 s)"}
    TOUT -->|"Hayir"| LOST["Hedef Kayip\n(Bulundugu yerde Loiter)"]
    TOUT -->|"Evet"| GATE["2. Kinematik Aykiri Veri Kapisi (Outlier Gate)\n(Yatay >55 m/s veya dikey >15 m/s ani sicramayi\nreddet; art arda 2 tutarli pakette kabul et)"]

    GATE --> SEL["3. Coklu Hedef Secimi\n(Mesafe, kuyruk acisi, irtifa ve tazelik puanlamasi\n+ %25 histerezis | Sartname 6.1.1 art arda kilit yasagi)"]

    SEL --> HAS_TGT{"Uygun hedef\nbulundu mu?"}
    HAS_TGT -->|"Hayir"| LOST
    HAS_TGT -->|"Evet"| PRED["4. Adaptif Hava-Kutlesi CTRV Tahmincisi\n(%70 yatis + %30 yon degisimi -> 2 s dairesel yay\n+ ruzgar + 0.7 s sicrama yumusatma\n+ ufuk bazli adaptif belirsizlik kestirimi)"]

    PRED --> DIST["5. Dinamik Takip Mesafesi\n(Kamera HFOV ve %6 kaplama ideali ~18-20 m;\nbelirsizlik arttikca 60 m'ye kadar acilir)"]

    DIST --> LAT["6. Yanal Gudum — Modifiye L1 + LOS (20 Hz)\n(Hedef arkadaysa +-45 deg tam yatis + histerezis;\nonumuzdeyse L1 + yakinda sonumlu LOS ileri besleme)"]

    LAT --> CPA["7. Gevsek / Son-Care 2 s CPA Kontrolu\n(2 s ileri yorunge taramasi, 0.35*belirsizlik payi;\n10 m ustundeki kuyruk takibine hic karismaz)"]
    CPA --> SEP_CHK{"Karamsar mesafe < 8 m VE\n(Kafa-kafaya/caprazda kapanma > 4 m/s\nVEYA kuyrukta mesafe < 10 m)?"}

    SEP_CHK -->|"Evet (Acil Durum)"| SEP["Kisa Dikey Ayrisma (+-8 m, en az 3 s)\n(Hedef tirmanmasinin tersi yon;\nyetismiyorsa hedefin tersine +-45 deg yanal kacis)"]
    SEP_CHK -->|"Hayir"| RFILT["Yatis Filtreleme (0.2 s LPF)\n(+-45 deg sinirinda yumusak yatis komutu)"]
    SEP --> RFILT

    RFILT --> SPD_ALT["8. Hiz ve Irtifa Kontrolu (2 Hz)\n(Uzakta tam hiz, 40-110 m kademeli erken frenleme,\nyakinda hava hizi esleme + kapanma sonumleme,\nsert donuste >=15 m/s stol korumasi;\nirtifada +1.5 s tirmanma ongorusu)"]

    SPD_ALT --> GEO{"Ucus alani (Geofence)\nicinde mi?"}
    GEO -->|"Hayir"| OOA["Saha Disi\n(Saha merkezine donus komutu)"]
    GEO -->|"Evet"| OUT["Aktif Takip\n(20 Hz dogrudan yatis + 2 Hz hiz ve irtifa komutu)"]

    OOA --> START
    OUT --> START
```

## Derleme ve Birim Testleri

```bash
cmake -S . -B build
cmake --build build -j4
ctest --test-dir build --output-on-failure
```
