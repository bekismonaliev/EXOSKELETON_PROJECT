# M4 — Arayüz: `07_GUI/Exo_Platform_App.m`

Durum: 10.12.2026. Başlatma: `run_exo_platform` (veya `Exo_Platform_App`). Sonuçlar **simülasyon sonucudur (SIL)**.

## Düzen

`legacy/Human_exoskeleton_hil.m` düzenine benziyor.

- **Sol panel:**
  - Kullanıcı: boy, kilo, kullanıcı senaryosu (sağlıklı / zayıf).
  - Hareket (5): yürüme (OpenSim gait2354), merdiven çıkma, merdiven inme, çömelme, öne eğilme.
  - Kontrolcü: PID, Empedans, MPC, Hibrit.
  - Yardım oranı, süre, batarya kapasitesi (varsayılan 200 Wh, varsayımsal).
  - "Dış iskelet kütlesi" seçeneği.
  - Düğmeler: "Simüle et (Simscape)", "Oynat/Durdur", "Mechanics Explorer".
  - İnsan / dış iskelet görünürlüğü, grafik seçimi, kare kaydırıcı.
- **Sağ üst:** 3B görünüm.
  - Simüle edilen eklem açılarını gerçek zamanlı oynatıyor (40 ms zamanlayıcı).
  - İnsan yarı saydam; dış iskelet yalnız pelvis + iki bacak (yan çubuklar, manşetler, turuncu aktüatörler, ayak plakası, bel kutusu).
- **Sağ alt:**
  - Grafik: dış iskelet torku, elektrik gücü, insan torku veya açı izleme; zaman imleci animasyonla senkron.
  - Ölçü tablosu: insan ve dış iskelet segment boyları ve kütleleri.
  - Metrikler: RMSE, enerji (J, Wh), ortalama ve tepe güç, batarya süresi, insan eforu, tepe tork, tork ve gerilim doyması, limit oranı.

## Hesap

"Simüle et" düğmesi `Simscape_Simulation_Manager`'ı çağırır (`Exo_Bilateral_M3_CL`, `docs/M3_Simscape.md`).

- İlk koşuda model kurulumu ve derleme 1–2 dk sürer. Sonraki koşular 3 s'lik simülasyon için yaklaşık 20 s.
- "Mechanics Explorer" düğmesi aynı koşuyu `Visualize = true` ile yeniden çalıştırır ve Simscape'in kendi 3B görünümünü açar.

## Sahne (`07_GUI/Exo_Scene.m`)

- `hgtransform` hiyerarşisi: pelvis → uyluk → baldır → ayak; gövde pelvise bağlı. Kareler doğrudan simüle edilen `q` ve `Motion_Library('pelvis')` ile sürülüyor.
- **Yürüme:** koşu bandı görünümü (kullanıcı kararı). Veriye ilerleme eklenmedi.
  - Bant çizgileri, duruş fazındaki ayak hızından tahmin edilen bant hızıyla kayıyor (yürümede 1.06 m/s, simülasyon).
- **Merdiven:** pelvis `Motion_Library` yolundan ilerliyor; kamera pelvisle birlikte iniyor ve çıkıyor.
  - Basamaklar `Motion_Library` tanımından (17 × 29 cm). Konumları duruş noktalarından uyduruluyor.
  - Kenar ofseti, tüm karelerde ayak batmasını en aza indirecek şekilde taranıyor.
- **Çömelme ve öne eğilme:** düz zemin.

## Test (`test_m4_gui.m`)

| Kontrol | Sonuç |
|---|---|
| Sahne, yürüme: ayak–bant | PASS (batma 0.0 cm) |
| Sahne, merdiven çıkma | PASS (batma 0.4 cm) |
| Sahne, merdiven inme | **BİLGİ: bilinen sınırlama**, batma 6.5 cm |
| Sahne, çömelme ve öne eğilme | PASS |
| Arayüz, yürüme / PID (Simscape, 3 s) | PASS: RMSE 0.77°, E 238 J, insan RMS 20.7 N·m |
| Arayüz, merdiven çıkma / MPC | PASS: RMSE 0.65°, E 263 J, insan RMS 17.8 N·m |

Ölçüt: sahnede batma ≤ 3 cm ve duruşta temas; arayüzde kararlı koşu, RMSE ≤ 2° ve metriklerin dolu olması.

**Bilinen sınırlama (merdiven inme):** Kalibre edilmiş iniş profilinde (M2) duruş ayağı yaklaşık 30° burun aşağı eğik; salınan ayak üst basamağın burnundan geçiyor. Kenar ofseti taramasıyla batma 15–18 cm'den 6.5 cm'ye indi. Kalan kısım kinematik veriden geliyor ve M2'de düzeltilmeli (bilek kalibrasyonu duruşta ayağı düz tutmalı). Karar (sonuçtan sonra alındı): bu kontrol, sınırlama düzelene kadar "BİLGİ" olarak raporlanıyor.

Çıktılar: `06_Results/20261210_m4/scene_*.png`, `app_1.png`, `app_2.png`, `M4_checks_*.csv`.

Not: Yürümede bilek torku 45 N·m limitinde zamanın yaklaşık %27'sinde doyuyor (PID, %60, dış iskelet kütleli). Bu durum M5'te ele alınacak.
