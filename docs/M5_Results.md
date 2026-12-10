# M5 — Kontrolcü karşılaştırması, destek taraması, en uygun ayar

Durum: 10.12.2026 (ikinci sürüm: bilek sınırı 70 N·m ve düzeltilmiş merdiven inişi ile yeniden üretildi).
Betik: `run_m5_results.m`. Çıktılar `06_Results/20261210_m5/` altında (CSV + PNG 300 dpi).
Tüm değerler **simülasyon sonucudur (SIL)**. İnsan (V3), motor, dişli, dış iskelet kütlesi ve batarya **varsayımsaldır**.

Ortak ayarlar:
- Plant: Simscape `Exo_Bilateral_M3_CL`, dış iskelet kütleli (12.8 kg), bilek sınırı 70 N·m.
- Süre 4 s; 175 cm, 75 kg.
- İnsan eforu = insan eklem torkunun RMS değeri. Efor azalması, aynı koşulda dış iskelet kapalı koşuya göre.

## Seçim kuralı (Karar, kullanıcı)

"En uygun ayar" keyfi ağırlıklı bir J ile değil, **kısıtlı seçimle** belirlenir:

> İnsan eforunu dış iskeletsiz duruma göre **≥ %30** azaltan ve **RMSE ≤ 2°** olan ayarlar içinde **enerjisi en düşük** olan.

Gerekçe:
- J'deki ağırlıklar keyfi ve sonuç ağırlıklara çok duyarlı. Ağırlık setine göre optimum destek %14 ile %67 arasında değişiyor (bölüm W).
- Kısıtlı seçim, iki ölçütü fiziksel anlamı olan alt sınırlarla ifade ediyor: dış iskelet kullanıcıya hissedilir bir fayda sağlamalı (%30 efor azalması) ve hareketi bozmamalı (RMSE ≤ 2°). Bu sınırlar sağlandıktan sonra batarya süresini belirleyen tek ölçüt enerji.
- Kısıtlar, eşit ağırlıklı J'nin aksine birim ve ölçek seçiminden bağımsız.

Aday kümesi: PID destek taraması (%0–100, %10 adım) ve %60'taki dört kontrolcü (A). Eşit ağırlıklı J noktası karşılaştırma için Pareto grafiğinde ayrıca işaretlendi. Bu nokta, taban PID %60'a göre normalize edilmiş `J = (E/E0 + RMSE/RMSE0 + Efor/Efor0)/3` ifadesinin taramadaki en küçük değeri.

## Seçilen ayarlar (`M5_S_selection.csv`, `M5_Pareto_energy_effort.png`)

| Senaryo | Hareket | Seçilen | Ort. güç (W) | Efor azalması | RMSE (°) | Eşit-J noktası (güç, efor azalması) |
|---|---|---|---|---|---|---|
| Sağlıklı | Yürüme | PID %40 | 53 | %38 | 0.52 | PID %50 (68 W, %48) |
| Sağlıklı | Merdiven çıkma | PID %40 | 56 | %39 | 0.42 | PID %50 (73 W, %48) |
| Sağlıklı | Merdiven inme | PID %40 | 44 | %39 | 0.37 | PID %80 (92 W, %73) |
| Sağlıklı | Çömelme | PID %30 | 39 | %32 | 0.20 | PID %70 (101 W, %73) |
| Sağlıklı | Öne eğilme | PID %30 | 15 | %32 | 0.10 | PID %60 (38 W, %64) |
| Zayıf | Yürüme | PID %30 | 41 | %31 | 1.27 | PID %50 (70 W, %50) |
| Zayıf | Merdiven çıkma | PID %30 | 42 | %31 | 1.37 | PID %50 (73 W, %50) |
| Zayıf | Merdiven inme | PID %30 | 36 | %31 | 1.02 | PID %80 (93 W, %78) |
| Zayıf | Çömelme | PID %30 | 38 | %32 | 0.69 | PID %60 (82 W, %63) |
| Zayıf | Öne eğilme | PID %30 | 15 | %31 | 0.34 | PID %60 (37 W, %63) |

Yorum:
- Enerji destekle monoton arttığı için efor kısıtı **bağlayıcı**. Seçim, %30 eşiğini geçen en düşük destek oranına (%30–40) düşüyor; tarama adımı %10 olduğundan seçilen noktalar eşiğin 1–9 puan üstünde.
- Eşit ağırlıklı J, daha yüksek destek seçiyor (%50–80). Bu noktalarda 1.3–2.6 kat daha fazla güç harcanıyor, karşılığında efor azalması %48–78.
- 200 Wh batarya (varsayımsal) ile seçilen ayarlarda kesintisiz kullanım süresi yaklaşık 3.6 saat (merdiven çıkma, 56 W) ile 13 saat (öne eğilme, 15 W) arasında; yürümede yaklaşık 3.8 saat.
- Seçilen kontrolcü her durumda PID. Neden: aynı destek oranında kontrolcüler arasındaki enerji farkı ≤ %8 (bölüm A), tarama ise yalnız PID ile yapıldı.

## A. Kontrolcü karşılaştırması, destek %60 (`M5_A_*`)

**Sağlıklı senaryo:** Dört kontrolcü pratikte aynı sonucu veriyor; enerji farkı ≤ %2, efor azalması farkı ≤ 0.7 puan, RMSE farkı ≤ 0.03°.

| Hareket | Güç PID / MPC (W) | Efor azalması | RMSE PID (°) |
|---|---|---|---|
| Yürüme | 85 / 83 | %55 | 0.52 |
| Merdiven çıkma | 91 / 89 | %55–56 | 0.46 |
| Merdiven inme | 67 / 66 | %56–57 | 0.36 |
| Çömelme | 84 / 84 | %63 | 0.18 |
| Öne eğilme | 38 / 38 | %64 | 0.12 |

Neden: Dış iskelet torkunun büyük kısmı ileri besleme (`assist·tau_bio`); geri besleme terimi küçük.

**Zayıf senaryo (Kh ×0.2):** 70 N·m bilek sınırıyla **tüm kontrolcüler RMSE ≤ 2° koşulunu sağlıyor** (0.39–1.80°). 45 N·m ile yürüme ve merdiven çıkmada sağlamıyordu (2.3–2.7°).
- MPC en düşük enerjiyi harcıyor: yürümede 81 W, PID 87 W (−%7). Ama RMSE'si en yüksek (1.44° ve 1.25°).
- **PID-PSO (optimize edilmiş varyant):** Destek %60'ta sabit, geri besleme kazanç ölçeği g PSO ile seçildi.
  - Arama sayısal çekirdekte (8 × 6), amaç yukarıdaki kısıtlı seçim kuralı (kısıtlar sağlanıyorsa en düşük enerji); doğrulama Simscape'te. Kazançlar elle ayarlanmadı.
  - Sonuç: g = 0.39 (yürüme), 0.44 (merdiven çıkma), 0.25 (diğerleri; arama sınırı). Kısıtlar zaten sağlandığı için PSO enerjiyi azaltan düşük kazanca gidiyor. Kazanç küçük: yürümede 87 → 85 W, RMSE 1.25 → 1.39°.

## B. Destek taraması (`M5_B_assist_sweep_*`; PID)

- Güç, destekle yaklaşık doğrusal artıyor: %0'da 1–8 W, %100'de 80–205 W.
- Efor azalması %60'tan sonra yürüme ve merdiven çıkmada yavaşlıyor; bilek tork sınırı (70 N·m) yeniden doymaya başlıyor.
- Zayıf senaryoda yürüme ve merdiven çıkmada yüksek destek RMSE'yi bozuyor: yürüme %70'te 1.64°, %80'de 2.20°, %100'de 3.29°; bilek doyması %15–26. Bu noktalar kısıtı sağlamıyor.

## C. J ile optimizasyon (ek, `M5_C_*`; yürüme, PID, sağlıklı)

Önceki eşit ağırlıklı J yaklaşımı karşılaştırma için tutuldu. Değişkenler: destek a ∈ [0, 1], kazanç ölçeği g ∈ [0.25, 4]. Değerlendirme sayısal çekirdekte, doğrulama Simscape'te.

| Nokta | a | g | J sayısal | J Simscape kütlesiz | J Simscape kütleli |
|---|---|---|---|---|---|
| Taban | %60 | 1.00 | 1.00 | 1.13 | 1.33 |
| PSO (10 × 8) | %53 | 2.49 | 0.97 | 1.08 | 1.25 |
| GA (10 × 8) | %53 | 1.96 | 0.98 | 1.09 | 1.26 |

70 N·m ile J yüzeyi düzleşti: iyileşme yalnız %2.5 ve PSO ile GA g'de farklı noktalarda duruyor. Bu, J'nin ayar seçimi için zayıf bir ölçüt olduğunu da gösteriyor.

## W. J ağırlık duyarlılığı (`M5_W_*`)

| Ağırlık (wE, wRMSE, wEfor) | Optimum destek | ΔE | ΔEfor |
|---|---|---|---|
| eşit (1,1,1) | %52 | −%14 | +%15 |
| efor ×2 (1,1,2) | %60 | +%2 | −%1 |
| efor ×4 (1,1,4) | %67 | +%15 | −%11 |
| enerji ×2 (2,1,1) | %14 | −%76 | +%101 |

Ağırlık seçimi optimum desteği %14 ile %67 arasında kaydırıyor; kısıtlı seçime geçişin gerekçesi bu.

## Önceki sürümle farklar (45 N·m, eski iniş)

- Yürümede efor azalması (%60): %46 → %55. Bilek doyması azaldı.
- Merdiven inmede güç (%60): 42 → 67 W. Düzeltilmiş iniş kinematiği (düz ayak, yeni salınım yolu) yeni `tau_bio` üretti. Moment tepeleri hedefte; ancak dalga biçimi ve dolayısıyla enerji değişti.

## Sınırlamalar

- Tek denek ölçüsü (175 cm, 75 kg), tek yürüyüş verisi (OpenSim subject01).
- Merdiven, çömelme ve eğilme profilleri literatür tepe değerlerine kalibre edilmiş sentetik profiller (M2).
- Dış iskelet kendi ağırlığını kompanse etmiyor (`docs/M3_Simscape.md`, adım 3).
- Destek taraması %10 adımlı; seçilen nokta, %30 eşiğinin en fazla bir adım üstünde.
