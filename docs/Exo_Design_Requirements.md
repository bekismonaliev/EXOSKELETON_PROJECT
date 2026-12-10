# Dış iskelet tasarım gereksinimleri (sanal test platformu, SIL)

Durum: 10.12.2026. Değerler **simülasyon sonucudur**. Motor ve dişli değerleri **varsayımsaldır**.

## 1. Eklem açı aralığı

Gereksinim, beş hareketin gerektirdiği sagittal açı aralıklarından türetildi. Açılar `Motion_Library` ile 1.75 m / 75 kg profil için hesaplandı; sağ ve sol bacak birlikte, bir periyot boyunca. İşaret: kalça ve diz +fleksiyon, bilek +dorsifleksiyon.

| Hareket | Kalça (°) | Diz (°) | Bilek (°) | Kaynak / güvenilirlik |
|---|---|---|---|---|
| Yürüme | −23.9 … 21.4 | −3.2 … 69.6 | −8.9 … 13.7 | OpenSim gait2354 IK (ölçülmüş) |
| Merdiven çıkma | 4.6 … 67.5 | 17.7 … 94.5 | −25.5 … 11.5 | Kalibre edilmiş profil (Riener 2002 + Protopapadaki 2007 tepe değerleri) |
| Merdiven inme | 18.6 … 41.5 | 5.3 … 93.0 | −30.0 … 19.5 | Kalibre edilmiş profil |
| Çömelme (derin) | 0 … 124.6 | 0 … 125.2 | 0 … 33.0 | Endo 2020: kalça ve diz ölçülmüş, bilek statik dengeden |
| Öne eğilme (stoop) | 0 … 71.7 | 0 … 0 | −18.8 … 0 | Tafazzol 2014 (pelvis ve lomber) + statik denge |
| **Zarf (5 hareket)** | **−23.9 … 124.6** | **−3.2 … 125.2** | **−30.0 … 33.0** | |
| **Seçilen dış iskelet aralığı** | **−30 … 130** | **0 … 140** | **−35 … 35** | Karar 10.12.2026 (`cfg.AngleLimitsDeg`) |

Önceki değerler kalça −35…65°, diz 0…130°, bilek ±35° idi. Bu aralıkla çömelmenin %48.6'sı ve öne eğilmenin %23.1'i kalça limitine takılıyordu.

**Notlar**
1. Diz 0° alt sınırı bilinçli seçildi. OpenSim yürümede diz en fazla 3.2° hiperekstansiyona gidiyor; bu kırpılır ve küçük bir RMSE katkısı yapar. Dış iskelet hiperekstansiyonu desteklemez.
2. Merdiven aralıkları kalibre edilmiş profilden alındı (`docs/M2_Motion_Library.md`). Kalça ve dizin minimum değerleri legacy eğriden geliyor; literatürde yalnız tepe değerleri kaynaklı. Ham legacy eğrileri 60–69° bilek dorsifleksiyonu veriyordu; bu değer kalibrasyonla düzeltildi.
3. Seçilen aralıkta en az 5° pay var:
   - Kalça: zarfa göre alt sınırda 6°, üst sınırda 5° pay.
   - Diz: 15° pay.
   - Bilek: zarfa göre +2° / −5° pay.

## 2. Tork sınırı (bilek güncellendi, 10.12.2026)

`cfg.TorqueLimits`: kalça 120, diz 100, **bilek 70 N·m** (önceki 45 N·m). Değerler varsayımsal.

**Karar (kullanıcı):** Bilek sınırı 70 N·m. Gerekçe: biyolojik tepe bilek momentinin yaklaşık %60'ı; tasarım hedefi, dış iskeletin tepe momentin tamamını değil, bir kısmını karşılaması.

Projedeki verilerle oran (75 kg, plantar fleksiyon tepesi, `Motion_Library`):

| Hareket | Biyolojik PF tepe | 70 N·m'nin oranı |
|---|---|---|
| Yürüme (OpenSim ID, 1.78 N·m/kg) | 133.5 N·m | %52 |
| Merdiven çıkma (kalibre, 1.26 N·m/kg) | 94.5 N·m | %74 |
| Merdiven inme (kalibre, 1.12 N·m/kg) | 84.0 N·m | %83 |
| Çömelme / öne eğilme | 12 / 21 N·m | sınır aktif değil |

Not: "%60" oranı bu veride tek bir harekete denk gelmiyor. Yürüme tepesinin %60'ı 80 N·m, merdiven çıkmanınki 57 N·m ederdi. 70 N·m ikisinin arasında. Yürümede denek (subject01) tepe PF momenti, 1.5–1.6 N·m/kg tipik değerin üstünde; o aralıkta 70 N·m yaklaşık %58–62'ye denk gelir.

Etki (sayısal çekirdek, closed_loop, sağlıklı, PID, %60; simülasyon sonucu):

| Hareket | Bilek doyma 45 → 70 N·m | E (J) | İnsan RMS (N·m) | RMSE (°) |
|---|---|---|---|---|
| Yürüme | %25.1 → %9.4 | 318 → 329 | 19.4 → 15.6 | 0.55 → 0.30 |
| Merdiven çıkma | %10.8 → %3.0 | 361 → 363 | 16.3 → 14.2 | 0.30 → 0.15 |

Akım kontrolü: 70 N·m dişli çıkışı, motor tarafında 70/(100·0.9) = 0.78 N·m eder; bu da 13 A demek ve 35 A sınırının altında kalır.

Bulgu (düzeltilmedi): Merdiven çıkma profilinde **dorsifleksiyon yönündeki** bilek momenti 150 N·m'ye (2.0 N·m/kg) çıkıyor. Kalibrasyon yalnız PF tepesini hedefliyor; DF yönü 2B ters dinamikten ölçeklenmeden geliyor ve fizyolojik olarak yüksek görünüyor. Bu tepe 70 N·m'de kırpılıyor.

## 3. Motor ve dişli (varsayımsal)

| Parametre | Değer | Not |
|---|---|---|
| Motor | Varsayımsal 48 V, ~8000 rpm fırçasız | Ke·ω = 0.06 × 838 rad/s ≈ 50 V |
| Kt = Ke | 0.06 N·m/A = V/(rad/s) | |
| R | 0.2 Ω | |
| Imax / Vmax | 35 A / 48 V | |
| Dişli N / η_g | 100 / 0.9 | eklem torku = N·η_g·motor torku |
| Motor verimi / geri kazanım | 0.82 / 0.35 | değişmedi |

Sonuçları (OpenSim yürüme, %60 destek, 4 s, closed_loop, sağlıklı senaryo):
- **Gerilim aşımı:** tüm kontrolcülerde %0. Önceki motorla (Kt = Ke = 0.25, R = 0.35) aynı koşulda %26 idi.
- **Dış iskelet enerjisi:** 315–318 J (0.088 Wh). Önceki motorla 283–286 J idi; Kt küçüldüğü için bakır kaybı arttı.
- **Akım sınırı:** bilekte 70 N·m dişli çıkışı motor tarafında 70/(100·0.9) = 0.78 N·m demek; bu da 13 A eder ve 35 A sınırının altında kalır (önceki 45 N·m: 8.3 A).

Bu değerler gerçek bir motorun veri sayfasından alınmadı. Motor seçimi tezde ayrıca gerekçelendirilmeli.
