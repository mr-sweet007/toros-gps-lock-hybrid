# Toros GPS Lock — Hibrit Model (TEKNOFEST 2026 Savaşan İHA)

`toros-gps-lock` ve `iha-gps-takip` modellerinin güçlü yönlerini birleştiren, bağımsız C++17 GPS tabanlı hedef seçimi, aykırı veri korumalı tahmin ve 20 Hz doğrudan yatış güdümü çekirdeği.

## Öne Çıkan Özellikler

- **Çoklu Hedef Seçici (`TargetSelector`):** Mesafe, kuyruk açısı, irtifa yakınlığı ve veri tazeliği puanlaması + `%25` histerezis + **art arda aynı İHA'ya kilit yasağı** (`markLockCompleted`).
- **Tam 2B Rüzgâr Kestirimi:** Kuzey/doğu yer hızı (`vn, ve`) ile hava hızı farkından hem kafa hem yan rüzgârı `5 s` alçak geçiren filtreyle (LPF) hesaplar.
- **Kinematik Aykırı Veri Kapısı (Outlier Gate):** Sunucudan gelen tek paketlik fiziksel olarak imkânsız sıçramaları (ör. `70 m → 30 m` ani irtifa/GPS bozulması) otomatik reddeder; önceki tahminden devam eder, art arda 2 tutarlı paket gelirse kabul eder.
- **Adaptif Hava-Kütlesi CTRV Tahmincisi:** `0.7·yatış + 0.3·yön` dönüş hızı füzyonu, `2 s` dönüş ufku, `0.7 s` sıçrama yumuşatma ve geçmiş paketlerle kendi hatasını ölçen adaptif belirsizlik (`σ`).
- **Kamera-Bilinçli + Dinamik Takip Mesafesi:** Kamera HFOV + kanat açıklığından ideal kilit mesafesi (`~18–20 m`) + belirsizlik payı (maks `60 m`).
- **20 Hz Doğrudan Yatış Güdümü (`SET_ATTITUDE_TARGET`):** Modifiye L1 (`L1_min = 38 m`) + düz uçuşta S-salınımını önleyen sönümlü LOS ileri besleme + arkadaki hedefte `±45°` tam yatış.
- **Akıllı 4 s Sayısal CPA Çarpışma Önleme:** Belirsizlik paylı `4 s` en yakın geçiş taraması, gerçek kapanma hızı (`> 1.5 m/s`) şartıyla kuyrukta yanlış ayrışmayı önleme, `≥5 s` kilitli dikey ayrışma (`±12 m`) ve acil yanal kaçınma.
- **Pilot Önceliği (Şartname 6.1.7) & Saha Sınırı:** Pilot modu `GUIDED` dışına alırsa komut gönderimi anında durur ve yazılım asla geri `GUIDED` istemez.

## Akış Şeması

```mermaid
flowchart TD
    START(["Basla (Saniyede 20 kez calisir)"]) --> OWN{"Kendi ucagimizin\nkonumu geliyor mu?"}
    OWN -->|"Hayir"| WAIT["Bekle\n(Oldugu yerde tur at)"]
    OWN -->|"Evet"| PILOT_CHK{"Ucak otonom\ntakip modunda mi?"}

    PILOT_CHK -->|"Hayir (Pilot devraldi)"| PILOT["Pilot Kontrolunde\n(Komut gondermeyi birak,\nasla geri alma)"]
    PILOT_CHK -->|"Evet"| WIND["1. Tam 2B Ruzgari Hesapla\n(Kuzey/dogu yer hizi ile hava hizi\nfarkindan kafa + yan ruzgari bul)"]

    WIND --> DATA{"Sunucudan rakip\nbilgisi geliyor mu?"}
    DATA -->|"Hayir (3.5 sn kesildi)"| LOST["Hedef Kayip\n(Guvenli sekilde tur at)"]
    DATA -->|"Evet"| GATE{"Gelen veri mantikli mi?\n(Orn. 1 sn'de 70 m -> 30 m\ngibi sacma sicrama var mi?)"}

    GATE -->|"Sacma / Bozuk Veri"| REJECT["Bozuk Veriyi Reddet\n(Onceki tahminden devam et;\n2 paket ust uste gelirse kabul et)"]
    GATE -->|"Mantıklı Veri"| SEL["2. En Uygun Rakibi Sec\n(En yakin, arkasina gecebildigimiz rakip;\nson kilitlendigimiz ucagi tekrar secme)"]
    REJECT --> SEL

    SEL --> HAS_TGT{"Uygun rakip\nvar mi?"}
    HAS_TGT -->|"Hayir"| LOST
    HAS_TGT -->|"Evet"| PRED["3. Rakibin Su Anki Yerini Tahmin Et\n(Gecikmeli gelen veriyi hiz, donus ve\nruzgara gore ileri tasi;\ntahminin ne kadar guvenilir oldugunu olc)"]

    PRED --> DIST["4. Ne Kadar Yaklasacagina Karar Ver\n(Normalde kamerada gorunecek kadar ~20 m,\nrakip sert kaciyorsa guvenlik icin daha geride dur)"]
    DIST --> TURN["5. Ucagi Rakibe Dogru Dondur\n(Burnu dogrudan rakibe cevir;\nrakip arkadaysa en dar donusle geri don,\nduz ucusta saga sola yalpalamayi yumusat)"]

    TURN --> COLL_CHK{"Onumuzdeki 4 saniyede\ncarpisma tehlikesi\nvar mi?"}
    COLL_CHK -->|"Evet"| AVOID["Carpismadan Kacin\n(Rakip tirmaniyorsa alcal, alcaliyorsa tirman;\nen az 5 sn bu farki koru.\nYetismiyorsa ters tarafa sert don)"]
    COLL_CHK -->|"Hayir"| SPD["6. Hiz ve Yuksekligi Ayarla\n(Uzaktaysa tam gaz, yakindaysa rakiple esle;\nsert donuste yavaslayip dusmeyi engelle,\nrakibin yuksekligine uyum sagla)"]
    AVOID --> SPD

    SPD --> AREA{"Ucus alani\nsinirlari icinde miyiz?"}
    AREA -->|"Hayir (Sinir disi)"| BACK["Saha Merkezine Don"]
    AREA -->|"Evet"| SEND["Ucaga Komutlari Gonder\n(Saniyede 20 kez donus/yatis,\nsaniyede 2 kez hiz ve yukseklik)"]

    BACK --> START
    SEND --> START
```

## Derleme ve Birim Testleri

```bash
cmake -S . -B build
cmake --build build -j4
ctest --test-dir build --output-on-failure
```
