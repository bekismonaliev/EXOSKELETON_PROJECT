# Dış iskelet tasarım gereksinimleri (sanal test platformu, SIL)

Durum: 10.12.2026. Değerler **simülasyon sonucudur**. Motor ve dişli değerleri **varsayımsaldır**.

## 1. Eklem açı aralığı

Gereksinim, beş hareketin gerektirdiği sagittal açı aralıklarından türetildi. Açılar `Motion_Library` ile 1.75 m / 75 kg profil için hesaplandı; sağ ve sol bacak birlikte, bir periyot boyunca. İşaret: kalça ve diz +fleksiyon, bilek +dorsifleksiyon.

| Hareket | Kalça (°) | Diz (°) | Bilek (°) | Kaynak / güvenilirlik |
|---|---|---|---|---|
| Yürüme | −23.9 … 21.4 | −3.2 … 69.6 | −8.9 … 13.7 | OpenSim gait2354 IK (ölçülmüş) |
| Merdiven çıkma | 4.6 … 65.7 | 17.7 … 103.2 | 3.0 … **69.0** | Legacy geometrik IK. **Bilek değeri güvenilir değil** (bkz. not 2) |
| Merdiven inme | 18.6 … 36.7 | 5.3 … 83.4 | −9.3 … **60.0** | Legacy geometrik IK. **Bilek değeri güvenilir değil** |
| Çömelme (derin) | 0 … 124.6 | 0 … 125.2 | 0 … 33.0 | Endo 2020: kalça ve diz ölçülmüş, bilek statik dengeden |
| Öne eğilme (stoop) | 0 … 71.7 | 0 … 0 | −18.8 … 0 | Tafazzol 2014 (pelvis ve lomber) + statik denge |
| **Zarf (5 hareket)** | **−23.9 … 124.6** | **−3.2 … 125.2** | **−18.8 … 33.0** (merdiven hariç) | |
| **Seçilen dış iskelet aralığı** | **−30 … 130** | **0 … 140** | **−35 … 35** | Karar 10.12.2026 (`cfg.AngleLimitsDeg`) |

Önceki değerler kalça −35…65°, diz 0…130°, bilek ±35° idi. Bu aralıkla çömelmenin %48.6'sı ve öne eğilmenin %23.1'i kalça limitine takılıyordu.

**Notlar**
1. Diz 0° alt sınırı bilinçli seçildi. OpenSim yürümede diz en fazla 3.2° hiperekstansiyona gidiyor; bu kırpılır ve küçük bir RMSE katkısı yapar. Dış iskelet hiperekstansiyonu desteklemez.
2. Merdivende eski demo eğrileri 60–69° bilek dorsifleksiyonu veriyor. Bu sonuç dinamik olarak tutarsız: CoP ayak dışına düşüyor, diz momenti literatürün 2–3 katı (`docs/M2_Motion_Library.md`). Merdiven verisi ölçülmüş kinematikle değiştirilince (Reznick 2021, bkz. `docs/Data_Sources.md`) bilek gereksinimi yeniden kontrol edilmeli.
3. Seçilen aralıkta en az 5° pay var:
   - Kalça: zarfa göre alt sınırda 6°, üst sınırda 5° pay.
   - Diz: 15° pay.
   - Bilek: merdiven hariç zarfa göre +2° / −16° pay.

## 2. Tork sınırı (değişmedi)

`cfg.TorqueLimits`: kalça 120, diz 100, bilek 45 N·m. Kapalı çevrim yürümede (%60 destek) sağ bilek, kontrol adımlarının ~%25'inde 45 N·m'de doyuyor. Bu durum `run_human_scenarios`'un BilekDoyma_R sütununda görülüyor.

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
- **Akım sınırı:** bilekte 45 N·m dişli çıkışı motor tarafında 45/(100·0.9) = 0.5 N·m demek; bu da 8.3 A eder ve 35 A sınırının altında kalır.

Bu değerler gerçek bir motorun veri sayfasından alınmadı. Motor seçimi tezde ayrıca gerekçelendirilmeli.
