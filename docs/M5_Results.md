# M5 — Kontrolcü karşılaştırması, destek taraması, enerji optimizasyonu

Durum: 10.12.2026. Betik: `run_m5_results.m`. Çıktılar `06_Results/20261210_m5/` altında (CSV + PNG).
Tüm değerler **simülasyon sonucudur (SIL)**. İnsan (V3), motor, dişli, dış iskelet kütlesi ve batarya **varsayımsaldır**.

Ortak ayarlar:
- Plant: Simscape `Exo_Bilateral_M3_CL`, dış iskelet kütleli (12.8 kg).
- Süre 4 s; destek %60 (B hariç); 175 cm, 75 kg.
- İnsan eforu = insan eklem torkunun RMS değeri (tüm eklemler). Efor azalması, aynı koşulda dış iskelet kapalı koşuya göre.

## A. Kontrolcü karşılaştırması (`M5_A_*`)

**Sağlıklı senaryo:** Dört kontrolcü pratikte aynı sonucu veriyor; fark enerjide ≤ %3, efor azalmasında ≤ 1 puan, RMSE'de ≤ 0.03°.

| Hareket | Ort. güç (W) PID / MPC | Efor azalması | RMSE PID (°) |
|---|---|---|---|
| Yürüme | 82 / 80 | %46 | 0.77 |
| Merdiven çıkma | 90 / 88 | %49–50 | 0.61 |
| Merdiven inme | 42 / 41 | %56–57 | 0.40 |
| Çömelme | 84 / 84 | %63 | 0.18 |
| Öne eğilme | 38 / 38 | %64 | 0.12 |

Neden: Dış iskelet torkunun büyük kısmı ileri besleme (`assist·tau_bio`). Geri besleme terimi küçük kaldığı için kontrolcü seçimi sonucu az etkiliyor. Kontrolcü yapısını farklılaştıran şey insanın zayıf olması.

**Zayıf senaryo (Kh ×0.2):** Farklar belirginleşiyor.
- Yürümede MPC en az gücü harcıyor (79 W; PID 90 W, −%12), ama RMSE'si en yüksek (2.74°).
- Yürüme ve merdiven çıkmada **dört kontrolcünün hepsi** RMSE ≤ 2° koşulunu sağlamıyor (2.3–2.7°). Bu senaryoda kazançların yeniden ayarlanması gerekiyor.

## B. Destek taraması (`M5_B_*`; PID, sağlıklı)

- Güç, destekle yaklaşık doğrusal artıyor: %0'da 1–3 W, %100'de 141–155 W.
- Efor azalması yürüme ve merdivende %60'tan sonra doyuyor:
  - Yürüme: %46 → %52 (%60 → %100).
  - Merdiven çıkma: %50 → %57.
  - Neden: bilek torku 45 N·m limitine takılıyor (tork doyması %27). Bu destek düzeylerinde ek enerji neredeyse fayda getirmiyor.
- Çömelmede doyma yok: %100 destekte efor azalması %88.

## C. Enerji optimizasyonu (`M5_C_*`; yürüme, PID)

Değişkenler: destek oranı a ∈ [0, 1] ve geri besleme kazanç ölçeği g ∈ [0.25, 4] (Kp, Ki, Kd birlikte).

- Amaç: `J = (E/E0 + RMSE/RMSE0 + Efor/Efor0)/3 + 10·[RMSE > 2°]`; taban PID, %60, g = 1.
- Karar: ağırlıklar eşit. Kullanıcı ağırlık vermedi, önerilen seçenek uygulandı.
- Değerlendirmeler sayısal çekirdekte yapıldı (iki yürüyüş çevrimi; değerlendirme başına yaklaşık 0.1 s). Sayısal çekirdeğin Simscape ile farkı ≤ %2.1 (`test_m3_closed_loop`). En iyi noktalar Simscape'te doğrulandı.

| Nokta | a | g | J sayısal | J Simscape kütlesiz | J Simscape kütleli |
|---|---|---|---|---|---|
| Taban | %60 | 1.00 | 1.00 | 1.07 | 1.19 |
| PSO (10 × 8) | %33 | 3.39 | 0.79 | 0.84 | 0.93 |
| GA (10 × 8) | %33 | 3.22 | 0.79 | 0.84 | 0.93 |

PSO ve GA aynı noktaya yakınsadı. Optimumda enerji yaklaşık %46 düşüyor, insan eforu ise yaklaşık %26 artıyor. Yani eşit ağırlıkta optimum, enerjiyi önceliklendiriyor.

## W. J ağırlık duyarlılığı (`M5_W_*`)

| Ağırlık (wE, wRMSE, wEfor) | Optimum destek | ΔE | ΔEfor |
|---|---|---|---|
| eşit (1,1,1) | %33 | −%45 | +%26 |
| efor ×2 (1,1,2) | %39 | −%36 | +%17 |
| efor ×4 (1,1,4) | %45 | −%25 | +%10 |
| enerji ×2 (2,1,1) | %0 | −%98 | +%90 |

Sonuç: "En uygun" kontrolcü ayarı, J ağırlıklarına doğrudan bağlı. Bu ağırlıklar tasarım kararıdır ve tezde açıkça gerekçelendirilmelidir. Enerji ağırlığı büyüdükçe optimum, dış iskeleti kapatmaya gidiyor (a = 0). Bu, `J`'nin efor azalmasını ödüllendiren bir taban terimi içermemesinin sonucu.

Not: Eşit ağırlıkta PSO, g'yi üst sınıra (4.0) yakın buluyor; sınır aktif.

## Sınırlamalar

- Sonuçlar tek denek ölçüsü (175 cm, 75 kg) ve tek yürüyüş verisi (OpenSim subject01) için.
- Merdiven, çömelme ve eğilme profilleri literatür tepe değerlerine kalibre edilmiş sentetik profiller (M2).
- Dış iskelet, kendi ağırlığını kompanse etmiyor (`docs/M3_Simscape.md`, adım 3).
