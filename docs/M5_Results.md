# M5 — Kontrolcü karşılaştırması, destek taraması, en uygun ayar

Durum: 10.12.2026, üçüncü sürüm: bilek sınırı **80 N·m** (yürüme biyolojik PF tepesinin %60'ı) ve düzeltilmiş merdiven inişi ile yeniden üretildi.
Betik: `run_m5_results.m`. Koşular sırayla ve tek MATLAB oturumunda yapıldı. Çıktılar `06_Results/20261210_m5/` altında (CSV + PNG 300 dpi).
Tüm değerler **simülasyon sonucudur (SIL)**. İnsan (V3), motor, dişli, dış iskelet kütlesi ve batarya **varsayımsaldır**.

Ortak ayarlar:
- Plant: Simscape `Exo_Bilateral_M3_CL`, dış iskelet kütleli (12.8 kg), bilek sınırı 80 N·m.
- Süre 4 s; 175 cm, 75 kg.
- İnsan eforu = insan eklem torkunun RMS değeri. Efor azalması, aynı koşulda dış iskelet kapalı koşuya göre.

Çapraz doğrulama (bu sürümle, `test_m3_closed_loop`): 11/11 PASS. Simscape ile sayısal çekirdek arasında ΔE ≤ %2.1, Δ insan RMS ≤ %2.0.

## Seçim kuralı (Karar, kullanıcı)

"En uygun ayar" keyfi ağırlıklı bir J ile değil, **kısıtlı seçimle** belirlenir:

> İnsan eforunu dış iskeletsiz duruma göre **≥ %30** azaltan ve **RMSE ≤ 2°** olan ayarlar içinde **enerjisi en düşük** olan.

Gerekçe:
- J'deki ağırlıklar keyfi ve sonuç ağırlıklara çok duyarlı. Ağırlık setine göre optimum destek %19 ile %75 arasında değişiyor (bölüm W).
- Kısıtlı seçim, iki ölçütü fiziksel anlamı olan alt sınırlarla ifade ediyor: dış iskelet kullanıcıya hissedilir bir fayda sağlamalı (%30 efor azalması) ve hareketi bozmamalı (RMSE ≤ 2°). Bu sınırlar sağlandıktan sonra batarya süresini belirleyen tek ölçüt enerji.
- Kısıtlar, eşit ağırlıklı J'nin aksine birim ve ölçek seçiminden bağımsız.

Aday kümesi: PID destek taraması (%0–100, %10 adım) ve %60'taki dört kontrolcü (A). Eşit ağırlıklı J noktası karşılaştırma için Pareto grafiğinde ayrıca işaretlendi. Bu nokta, taban PID %60'a göre normalize edilmiş `J = (E/E0 + RMSE/RMSE0 + Efor/Efor0)/3` ifadesinin taramadaki en küçük değeri.

## Seçilen ayarlar (`M5_S_selection.csv`, `M5_Pareto_energy_effort.png`)

| Senaryo | Hareket | Seçilen | Ort. güç (W) | Efor azalması | RMSE (°) | Eşit-J noktası (güç, efor azalması) |
|---|---|---|---|---|---|---|
| Sağlıklı | Yürüme | PID %40 | 53 | %38 | 0.52 | PID %60 (85 W, %56) |
| Sağlıklı | Merdiven çıkma | PID %40 | 56 | %39 | 0.42 | PID %50 (73 W, %49) |
| Sağlıklı | Merdiven inme | PID %40 | 44 | %39 | 0.37 | PID %80 (92 W, %73) |
| Sağlıklı | Çömelme | PID %30 | 39 | %32 | 0.20 | PID %70 (101 W, %73) |
| Sağlıklı | Öne eğilme | PID %30 | 15 | %32 | 0.10 | PID %60 (38 W, %64) |
| Zayıf | Yürüme | PID %30 | 41 | %31 | 1.27 | PID %60 (86 W, %60) |
| Zayıf | Merdiven çıkma | PID %30 | 42 | %31 | 1.37 | PID %50 (72 W, %51) |
| Zayıf | Merdiven inme | PID %30 | 36 | %31 | 1.02 | PID %90 (107 W, %86) |
| Zayıf | Çömelme | PID %30 | 38 | %32 | 0.69 | PID %60 (82 W, %63) |
| Zayıf | Öne eğilme | PID %30 | 15 | %31 | 0.34 | PID %60 (37 W, %63) |

Yorum:
- Enerji destekle monoton arttığı için efor kısıtı **bağlayıcı**. Seçim, %30 eşiğini geçen en düşük destek oranına (%30–40) düşüyor; tarama adımı %10 olduğundan seçilen noktalar eşiğin 1–9 puan üstünde.
- Seçilen ayarlar 70 N·m sürümüyle aynı, çünkü %30–40 destekte bilek sınırı devreye girmiyor.
- Eşit ağırlıklı J daha yüksek destek seçiyor (%50–90). Bu noktalarda 1.3–3.0 kat daha fazla güç harcanıyor, karşılığında efor azalması %49–86.
- 200 Wh batarya (varsayımsal) ile seçilen ayarlarda kesintisiz kullanım süresi yaklaşık 3.6 saat (merdiven çıkma, 56 W) ile 13 saat (öne eğilme, 15 W) arasında; yürümede yaklaşık 3.8 saat.
- Seçilen kontrolcü her durumda PID. Neden: aynı destek oranında kontrolcüler arasındaki enerji farkı ≤ %6 (bölüm A), tarama ise yalnız PID ile yapıldı.

## A. Kontrolcü karşılaştırması, destek %60 (`M5_A_*`)

**Sağlıklı senaryo:** Dört kontrolcü pratikte aynı sonucu veriyor; enerji farkı ≤ %2, efor azalması farkı ≤ 0.7 puan, RMSE farkı ≤ 0.03°.

| Hareket | Güç PID / MPC (W) | Efor azalması | RMSE PID (°) |
|---|---|---|---|
| Yürüme | 85 / 84 | %56 | 0.49 |
| Merdiven çıkma | 90 / 89 | %56–57 | 0.42 |
| Merdiven inme | 67 / 66 | %56–57 | 0.36 |
| Çömelme | 84 / 84 | %63 | 0.18 |
| Öne eğilme | 38 / 38 | %64 | 0.12 |

Neden: Dış iskelet torkunun büyük kısmı ileri besleme (`assist·tau_bio`); geri besleme terimi küçük.

**Zayıf senaryo (Kh ×0.2):** Tüm kontrolcüler RMSE ≤ 2° koşulunu sağlıyor (0.39–1.56°). 45 N·m ile yürüme ve merdiven çıkmada sağlamıyordu (2.3–2.7°).
- MPC en az gücü harcıyor ama RMSE'si en yüksek:
  - Yürüme: 82 W ve 1.26° (PID: 86 W ve 1.08°; −%5).
  - Merdiven çıkma: 86 W ve 1.56° (PID: 91 W ve 1.37°).
- **PID-PSO (optimize edilmiş varyant):** Destek %60'ta sabit, geri besleme kazanç ölçeği g PSO ile seçildi.
  - Arama sayısal çekirdekte (8 × 6); amaç kısıtlı seçim kuralı (kısıtlar sağlanıyorsa en düşük enerji); doğrulama Simscape'te. Kazançlar elle ayarlanmadı.
  - Sonuç: beş hareketin hepsinde g = 0.25, yani arama alt sınırı aktif. Kısıtlar zaten sağlandığı için PSO geri beslemeyi en aza indiriyor.
  - Kazanç küçük: yürümede 86 → 83 W, karşılığında RMSE 1.08 → 1.29°.

## B. Destek taraması (`M5_B_assist_sweep_*`; PID)

- Güç destekle yaklaşık doğrusal artıyor: %0'da 0.1–8 W, %100'de 80–204 W.
- Yürümede %60'ın üstünde bilek sınırı (80 N·m) yeniden doymaya başlıyor: sağlıklı senaryoda doyma %60'ta %1.6, %100'de %24. Efor azalması %80'den sonra yavaşlıyor (%68 → %72).
- Zayıf senaryoda yüksek destek RMSE'yi bozuyor; bu noktalar kısıtı sağlamıyor:
  - Yürüme: %90'da 2.22°, %100'de 2.77°.
  - Merdiven çıkma: %90'da 2.30°, %100'de 2.69°.

## C. J ile optimizasyon (ek, `M5_C_*`; yürüme, PID, sağlıklı)

Önceki eşit ağırlıklı J yaklaşımı karşılaştırma için tutuldu. Değişkenler: destek a ∈ [0, 1], kazanç ölçeği g ∈ [0.25, 4]. Değerlendirme sayısal çekirdekte, doğrulama Simscape'te.

| Nokta | a | g | J sayısal | J Simscape kütlesiz | J Simscape kütleli |
|---|---|---|---|---|---|
| Taban | %60 | 1.00 | 1.000 | 1.14 | 1.36 |
| PSO (10 × 8) | %59 | 2.05 | 0.999 | 1.12 | 1.32 |
| GA (10 × 8) | %61 | 1.96 | 0.998 | 1.13 | 1.32 |

80 N·m ile eşit ağırlıklı J'nin optimumu pratikte tabanla aynı (iyileşme %0.2). Bu da J'nin ayar seçimi için zayıf bir ölçüt olduğunu gösteriyor.

## W. J ağırlık duyarlılığı (`M5_W_*`)

| Ağırlık (wE, wRMSE, wEfor) | Optimum destek | ΔE | ΔEfor |
|---|---|---|---|
| eşit (1,1,1) | %60 | +%2 | −%1 |
| efor ×2 (1,1,2) | %66 | +%14 | −%13 |
| efor ×4 (1,1,4) | %75 | +%32 | −%26 |
| enerji ×2 (2,1,1) | %19 | −%69 | +%96 |

Ağırlık seçimi optimum desteği %19 ile %75 arasında kaydırıyor; kısıtlı seçime geçişin gerekçesi bu.

## Önceki sürümlerle farklar

- 45 → 80 N·m:
  - Yürümede efor azalması (%60): %46 → %56.
  - Zayıf senaryoda RMSE koşulu artık sağlanıyor.
- 70 → 80 N·m: Sağlıklı yürümede %60 destekte bilek doyması belirgin biçimde azaldı (`docs/Exo_Design_Requirements.md` §2). Seçilen ayarlar değişmedi.
- Eski iniş → düzeltilmiş iniş: Merdiven inmede güç (%60) 42 → 67 W. Yeni kinematik (düz ayak, yeni salınım yolu) yeni `tau_bio` üretti; moment tepeleri hedefte.

## Sınırlamalar

- Tek denek ölçüsü (175 cm, 75 kg), tek yürüyüş verisi (OpenSim subject01).
- Merdiven, çömelme ve eğilme profilleri literatür tepe değerlerine kalibre edilmiş sentetik profiller (M2).
- Dış iskelet kendi ağırlığını kompanse etmiyor (`docs/M3_Simscape.md`, adım 3).
- Destek taraması %10 adımlı; seçilen nokta, %30 eşiğinin en fazla bir adım üstünde.
- PID-PSO aramasında g alt sınırı (0.25) aktif; daha geniş aralık denenmedi.
