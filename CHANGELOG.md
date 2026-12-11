# Değişiklik Kaydı

## V2 – İlk modüler alt uzuv prototipi
- Tek dosyalı eski arayüzden modüler MATLAB package yapısına geçildi.
- Üst gövde ve kollar kaldırıldı; pelvis ve çift alt uzuv odağa alındı.
- Sağ/sol kalça, diz ve ayak bileği açıları bağımsız girişler haline getirildi.
- İnsan ve dış iskelet katmanları ayrı ayrı gösterilebilir hale getirildi.
- Boy, kütle, pelvis genişliği, segment uzunlukları ve exo boşluğu girişleri eklendi.
- Parametre doğrulama ve kurulum betiği eklendi.
- Bu sürüm geometrik önizlemedir; dinamik/HIL doğrulaması değildir.

## 2026-12-10 – OpenSim gait2354 referansı
- Eklendi: `05_Simulation/OpenSim_Reference_Loader.m` (IK + Inverse Dynamics, Fourier uyumu, adım periyodu 1.235 s).
- Değişti: `05_Simulation/Motion_Generator.m` — `OpenSim_Gait2354` hareket seçeneği (yedek: `_backup/20261210`).
- Eklendi: `test_opensim_reference.m`, `CLAUDE.md`.
- Test (2026-12-10): `test_opensim_reference` 17/17 PASS. OpenSim yürüme referansı, 4 s, %60 destek (simülasyon sonucu, kazanç/motor değerleri varsayımsal): PID RMSE 0.1287 rad / 3435.8 J; IMPEDANCE 0.1755 / 2490.2; MPC 0.1115 / 2391.7; HYBRID 0.1270 / 2903.9. Çıktılar: `06_Results/OpenSim_Reference_Check_<zaman>.csv/.png`, `OpenSim_Controller_Comparison_<zaman>.csv`.

## 2026-12-10 – run_project düzeltmesi
- Düzeltildi: `run_project.m:12` — `Human_Parameters(o.Height,o.Mass,'Male')` → `Human_Parameters(o.Height,o.Mass,'Sex','Male')` (inputParser isim–değer çifti bekliyor). Yedek: `_backup/20261210/root/run_project.m`.
- Doğrulama: `checkcode('run_project.m')` uyarısız; `run_project('Controller','PID')` çalıştı (Yürüme, RMSE 0.0909 rad, 0.548 Wh); `run_smoke_tests` 21/21 PASS.

## 2026-12-10 – İnsan torku, Aşama 1: `offline` modu
- Eklendi: `05_Simulation/Human_Torque_Model.m` (`defaults` = V3 `P.neuro` değerleri, varsayımsal; `options`; `demand` = tau_bio: OpenSim ID kütleye ölçekli, analitik harekette plant ters dinamiği; `offline`).
- Eklendi: `04_Energy_Optimization/Human_Effort.m` (eklem başına RMS, tepe, pozitif iş ve mutlak iş; trapz).
- Değişti: `Simulation_Manager.m` (7. argüman `opts`), `Hybrid_Simulation_Manager.m` (6. argüman `opts`); varsayılan `HumanModel='none'` eski davranıştır. Yedek: `_backup/20261210/05_Simulation/`.
- Eklendi: `test_regression_none.m` (temel çizgi `06_Results/20261210_opensim/regression_baseline_none.mat`, değişiklikten önce alındı), `test_human_torque.m`.
- Test: regresyon 32/32 birebir aynı (8 hareket x 4 kontrolcü); `test_human_torque('offline')` 15/15 PASS; checkcode uyarısız.
- Sonuç (simülasyon, OpenSim yürüme, %60 destek): insan RMS torku PID 37.61 / IMPEDANCE 37.61 / MPC 37.22 / HYBRID 37.49 N·m. Kontrolcüler arasında fark yok, çünkü bu modda dış iskelet yükü görmüyor (tau_h ≈ tau_bio). Anlamlı karşılaştırma için `closed_loop` gerekli.

## 2026-12-10 – İnsan torku, Aşama 2: `closed_loop` modu
- Değişti: `Human_Torque_Model.m` içine `simulate` eklendi (iki yönetici aynı çekirdeği kullanır).
  - Plant denklemi: `J·q̈ = tau_h + tau_exo − d − 0.7·q̇`, burada `d = tau_bio − J·q̈_ref − 0.7·q̇_ref`.
  - Dış iskelet: `tau_exo = sat(tc + assist·tau_bio)`; geri besleme `tc` assist ile ölçeklenmez, kontrol periyodunda ZOH.
  - İnsan: `tau_h = (1−assist)·0.92·tau_bio − Kh·e − Dh·ė`, V3 parametreleri (varsayımsal).
  - Seçenekler: `ExoOn=false` (yalnız insan), `KhScale`/`DhScale`, `Substeps` (varsayılan 10, yani 1 ms).
  - Açı limitinde o eklemin hızı sıfırlanır; başlangıç durumu da aynı limit kuralıyla kırpılır.
  - Enerji: Motor_Model alt adım çözünürlüğünde, trapz ile.
- Değişti: `Simulation_Manager.m`, `Hybrid_Simulation_Manager.m` — `closed_loop` için `simulate`'e yönlendirme. Adım yedeği: `_backup/20261210/asama1_offline/`.
- Düzeltildi (geliştirme sırasında): OpenSim diz q(0) = −0.004° ile 0° alt sınırının altındaydı ve başlangıç kırpılmıyordu. Bu nedenle verilen 4 FAIL sonuçları `_to_delete/06_Results/20261210_opensim/` altına taşındı.
- Test: `test_human_torque('all')` 25/25 PASS (+6 bilgi satırı); regresyon `none` 32/32 birebir aynı; `run_smoke_tests` 21/21 PASS; checkcode uyarısız. Alt adım 10'dan 20'ye çıkınca fark: RMSE %0.31, enerji %0.02.
- Sonuç (simülasyon, OpenSim yürüme, %60 destek, Kh/Dh ×1; insan, motor ve kazanç değerleri varsayımsal):
  - RMSE: HYBRID 0.00966 < PID 0.00967 < IMPEDANCE 0.00971 < MPC 0.00976 rad.
  - Dış iskelet enerjisi ~6348–6350 J; insan RMS torku ~19.4 N·m (dış iskelet kapalıyken 37.6).
  - Sağ bilekte dış iskelet adımların %25'inde 45 N·m sınırında.
- Hassasiyet (Kh, Dh ∈ {×0.5, ×1, ×2}, 36 koşu, hepsi kararlı):
  - Kontrolcüler arası RMSE farkı %0.1–2.5.
  - RMSE sıralaması 9 kombinasyonun 3'ünde değişti; enerji sıralaması da kararsız.
  - Sonuç: bu modelde insan rijitliği (Kh ~600–800 N·m/rad, kontrolcü Kp = 35) baskın, kontrolcü farkı ölçülebilir değil.
- Gözlem: destek arttıkça insan eforu azalıyor (37.3 → 17.7 N·m), ama assist ≥ 0.6'da RMSE artıyor (0.0058 → 0.020 rad). Olası neden: bilek doyması ve ileri beslemenin ZOH olması (doğrulanmadı).
- Çıktılar: `06_Results/20261210_opensim/HumanTorque_*_20261210_031238.csv`.

## 2026-12-10 – M1 tamam: git, dişli oranlı motor, 1 ms kontrol, kullanıcı senaryoları
- Karar: Proje git ile izleniyor. `.gitignore` içeriği: `graphify-out/cache`, `_backup`, `_to_delete`; ayrıca `.claude/settings.local.json`, `slprj/`, `*.asv`, `*.slxc`. İlk commit `72eb2aa`.
- Karar: Motor modeline dişli eklendi, N=100, η_g=0.9 (VARSAYIMSAL). Eklem torku = N·η_g·motor torku, motor hızı = N·eklem hızı. Akım, gerilim ve kayıplar motor tarafında hesaplanıyor (`Motor_Model.m`, `setup_project.m` → `cfg.Motor.GearRatio/GearEff`). Alan yoksa N=1 kabul ediliyor; bu eski davranışla bit bit aynı.
- Karar: closed_loop'ta kontrol periyodu 1 ms (`opts.ControlPeriod`, varsayılan 1e-3). `cfg.SampleTime` (10 ms) değişmedi; kayıt ızgarası hâlâ 10 ms.
- Karar: Karşılaştırmada birincil ölçütler dış iskelet enerjisi ve insan RMS eforu. RMSE ≤ 2° koşul olarak uygulanıyor. Pareto, koşulu sağlayanlar içinde hesaplanıyor.
- Karar: Kullanıcı senaryoları `saglikli` (Kh ×1, Dh ×1) ve `zayif` (Kh ×0.2). Zayıf senaryoda Dh ×√0.2 alındı, böylece sönüm oranı korunuyor (`Human_Torque_Model('scenario',...)`).
- Eklendi: `run_human_scenarios.m`. Değişti: `test_regression_none.m`; artık dişli N=1 ile koşuyor ve iç içe yapılarda da yalnız temel çizgi alanlarını karşılaştırıyor. Yedek: `_backup/20261210/asama3_motor/`.
- Test: regresyon `none` 32/32 birebir aynı (N=1); `run_smoke_tests` 21/21 PASS; `test_human_torque('all')` 25/25 PASS (1 ms); checkcode uyarısız.
- Sonuç (simülasyon, OpenSim yürüme, %60 destek, 4 s; tüm parametreler varsayımsal):
  - Dişli ile dış iskelet enerjisi ~6350 J'den ~285 J'ye düştü (0.079 Wh).
  - Sağlıklı senaryo: dört kontrolcü de RMSE ≤ 2° (0.55°). Enerji 282.6 (MPC) – 285.7 (PID) J, insan RMS 19.40–19.43 N·m (dış iskelet kapalı: 37.6). Pareto: PID, MPC, HYBRID. Fark %1'in altında.
  - Zayıf senaryo: MPC (2.13°) ve HYBRID (2.01°) RMSE koşulunu sağlamıyor; PID (1.993°) ve IMPEDANCE (1.993°) sınırda geçiyor. Enerji PID 319 J, IMPEDANCE 329 J. Pareto: PID, IMPEDANCE.
- Bilinen sorun (yeni): Gerilim adımların ~%26–28'inde `Vmax = 48 V` sınırını aşıyor. Neden: Ke = 0.25 V/(rad/s), N = 100 ile uyumsuz (diz 6 rad/s → motor 600 rad/s → 150 V). Gerilim enerji formülünde kullanılmadığı için enerji bu yüzden düşük tahmin ediliyor olabilir. Motor sabitleri (Kt, Ke) N=100'e uygun bir motora göre seçilmeli. Bilinmeyen ayar olduğu için değiştirilmedi.

## 2026-12-10 – M2 (ilk sürüm): Motion_Library, 2B ters dinamik, docs/
- Eklendi:
  - `05_Simulation/Motion_Library.m`: 5 hareket tek arayüzden, `[q,dq,tau_bio,info]`.
  - `05_Simulation/Sagittal_Inverse_Dynamics.m`: 2B Newton-Euler.
  - `05_Simulation/OpenSim_Body_Model.m`: subject01 gait2354 parametreleri dosyadan okunuyor.
  - `test_motion_library.m`, `docs/M2_Motion_Library.md`. `docs/` oluşturuldu (Bilinen sorun #9).
- Değişti: `Motion_Generator.m`, `Human_Torque_Model.m` (`demand` ve `simulate`), `Simulation_Manager.m`, `Hybrid_Simulation_Manager.m`.
  - Yalnız `ML_` önekli hareket adları için yönlendirme eklendi; eski hareketler değişmedi.
  - Yedek: `_backup/20261210/asama4_m2/`.
- Karar: Merdiven, çömelme ve eğilme için OpenSim örneklerinde veri yok (`crouch*.mot` çömelik yürüyüş). Kinematik geometrik IK ve statik dengeyle üretildi; literatürle karşılaştırıldı. Kaynaklar ve değerler `docs/M2_Motion_Library.md` içinde (DOI'li).
- Karar: tau_bio için gövde parametreleri OpenSim subject01 modelinden alındı (kütle, kütle merkezi, Izz, eklem konumları), profile izotropik ölçeklendi.
- Karar: Çömelmede kalça, diz ve gövde Endo 2020'den, bilek açısı statik dengeden. İlk denemede bilek Endo'dan alınıp gövde dengeden çözülmeye çalışıldı; denge sağlanamadı.
- Karar: Öne eğilmede dizler düz; pelvis 53.0° ve lomber 60.2° (Tafazzol 2014); uyluk açısı statik dengeden.
- Karar (kabul ölçütleri):
  - ID, ölçülen yer tepkisiyle: r ≥ 0.95 ve RMSE ≤ %10 tepe-tepe.
  - CoP ayak içinde (±1 cm).
  - Merdiven diz açısı ±10°, diz momenti ±%30.
- Test: `test_motion_library` 18/22 PASS (+9 bilgi satırı); regresyon `none` 32/32 birebir aynı; `run_smoke_tests` 21/21 PASS; checkcode uyarısız.
  - Ters dinamik (ölçülen yer tepkisiyle) OpenSim ID'ye karşı r ≥ 0.966, RMSE ≤ %6.7.
  - Çömelme: bilek dengeden 32.5° (Endo 25.9 ± 5.1°).
  - Öne eğilme: kalça dengeden 71.7° (Esola 69.4°).
- FAIL (bilinen sorun): Merdiven diz momenti literatürün 2–3 katı (2.97 / 2.23, literatür 1.09 / 1.35 N·m/kg) ve CoP ayak dışında. Legacy merdiven eğrileri dinamik olarak tutarsız; merdiven tau_bio şimdilik kullanılmamalı. Öneri: açık veri seti (Camargo 2021 / Reznick 2021).
- Bilinen sorun (yeni): `cfg.AngleLimitsDeg` (kalça ≤ 65°) çömelmeyi (%49) ve eğilmeyi (%23) kırpıyor. Kapalı çevrim çömelmede insan RMS torku 205 N·m. Limitler değiştirilmedi (donanım kararı).

## 2026-12-10 – Açı aralığı, yeni motor, Reznick 2021 (kısmi)
- Karar: Dış iskelet açı aralığı kalça −30…130°, diz 0…140°, bilek ±35° (`cfg.AngleLimitsDeg`). Aralık 5 hareketin gerektirdiği zarftan türetilen tasarım gereksinimi; tablo `docs/Exo_Design_Requirements.md` içinde. Eski aralık: kalça −35…65, diz 0…130.
- Değişti: `Simulation_Manager.m` ve `Hybrid_Simulation_Manager.m` açı kırpmasını artık koda gömülü değerden değil `cfg.AngleLimitsDeg`'den alıyor. Regresyon 32/32 birebir aynı; mevcut koşuların hiçbiri değişen sınırlara ulaşmıyor.
- Karar: Motor Kt = Ke = 0.06, R = 0.2 Ω, Imax 35 A, Vmax 48 V, N = 100, η_g = 0.9. Etiket: "varsayımsal 48 V ~8000 rpm fırçasız motor" (`cfg.Motor.Label`). Eski motor: Kt = Ke = 0.25, R = 0.35.
  - Gerilim aşım oranı tüm kontrolcü ve senaryolarda %0. Önceki motorda %26–28 idi.
  - Yürüme enerjisi (sağlıklı, %60): 315–318 J (önceki 283–286 J). Kt küçüldüğü için bakır kaybı arttı.
- Karar: `test_regression_none` temel çizgideki motoru kullanıyor (dişlisiz, Kt = Ke = 0.25, R = 0.35). Regresyon plant ve kontrolcü davranışını sınar; motor kararları enerjiyi bilinçli olarak değiştirir.
- Reznick 2021 (figshare 5175254):
  - Lisans CC0 (CC BY değil; figshare kaydında öyle). Kaynak ve içerik `docs/Data_Sources.md` içinde.
  - Ayrı merdiven dosyası yok: tüm görevler `Normalized.mat` (1533 MB) içinde. 1 GB sınırı aşıldığı için **indirilmedi, kullanıcıya soruldu**.
  - README'ye göre merdivende eklem momenti ve kuvvet plakası verisi **yok**; tau_bio bu veriden alınamaz. Yalnız README ve örnek betik `data/external/Reznick2021/` altına indirildi (`.gitignore`'da).
- Sonuç (yeni aralık + yeni motor, closed_loop PID, sağlıklı): ML_Comelme RMSE 0.08°, E 338.7 J, insan RMS 15.4 N·m, limitte kalma yok. ML_One_Egilme RMSE 0.06°, E 152.9 J, insan RMS 14.3 N·m.
- Test: regresyon 32/32; `run_smoke_tests` 21/21; `test_human_torque('all')` 25/25; `test_motion_library` 18/22 (merdiven moment ve CoP FAIL, değişmedi); checkcode uyarısız.
- Yedek: `_backup/20261210/asama5_limit_motor/`.

## 2026-12-10 – M3 adım 1: Simscape bilateral model betikle kuruldu ve doğrulandı
- İnceleme (salt okunur; MD5 değişmedi): `Full_Exoskeleton_3D_Bilateral.slx` içinde sol taraftaki 12 blok hiç bağlı değil (45 port boşta). Sağ eklemlerin tork ve sensör portları da boşta; kütleler yoğunluğu 1000 kg/m³ olan kutular; eklem limitleri ±90°. `Full_Exoskeleton_3D.slx` yalnız sağ bacak ve hareket girişli. Bu, Bilinen sorun #8'i netleştiriyor.
- Karar: Eski modeller onarılmadı. Yeni model `02_Exoskeleton_Model/build_exo_bilateral.m` betiğiyle kuruluyor: `Exo_Bilateral_M3.slx` (tork girişli) ve `Exo_Bilateral_M3_ID.slx` (hareket girişli). Yeni adla kaydediliyor; aynı adlı dosya varsa önce `_backup` altına kopyalanıyor.
  - Pelvis X, Y ve eğim kinematik olarak sürülüyor.
  - Gövde parametreleri `OpenSim_Body_Model` ile alınıyor (sayısal çekirdekle aynı kaynak).
- Karar: Hareket girişlerinde konum, hız ve ivme doğrudan veriliyor (Simulink-PS `provide`, filtre yok). 2 ms filtreli ilk sürümde merdivende r = 0.986 kaldı; 0.5 ms filtre denemesi daha kötü sonuç verdi (r 0.06–0.99).
- Eklendi: `Motion_Library('kin', ...)` ve kalça hızı (`K.dhip`); `test_m3_simscape.m`; `docs/M3_Simscape.md`.
- Karar (kabul ölçütleri): inverse için r ≥ 0.99 ve RMSE ≤ %5 tepe-tepe; forward için açık çevrimde ilk 0.5 s RMSE ≤ 2°.
- Test: `test_m3_simscape` 4/4 PASS.
  - inverse (çömelme, merdiven çıkma): Simscape torku 2B ters dinamikle r = 1.0000, RMSE ≤ %0.02.
  - forward: açık çevrimde RMSE < 0.005°.
  - Regresyon 32/32, smoke 21/21, checkcode uyarısız.
- Not: Başarısız ara koşuların çıktıları `_to_delete/06_Results/20261210_m3/` altına taşındı.
- Bekleyen karar: Reznick 2021 merdiven verisi (`Normalized.mat` 1.53 GB, yalnız kinematik).

## 2026-12-10 – Merdiven: kalibre edilmiş profil
- Karar (kullanıcı): Reznick 2021 indirilmeyecek. Merdiven çıkma ve inme için "kalibre edilmiş profil" kullanılıyor; belge `docs/M2_Motion_Library.md`.
- Karar: Kalibrasyon hedefleri Riener 2002 ve Protopapadaki 2007 tepe değerlerinin ortalaması; yalnız biri varsa o değer. Tablo kaynağı Böhme ve ark. 2022, Wearable Technologies 3:e5, DOI 10.1017/wtc.2022.1, Ek Tablo A1 ve A2.
  - Çıkış: kalça F 67.5°, diz F 94.5°, bilek PF 25.5° / DF 11.5°; momentler kalça F 0.48, kalça E 0.54, diz E 0.86, bilek PF 1.26 N·m/kg.
  - İniş: kalça F 41.5°, diz F 93°, bilek PF 30° / DF 19.5°; momentler kalça F 0.56, kalça E 0.065, diz E 0.875, bilek PF 1.12 N·m/kg.
- Karar (yöntem):
  - Açılar: dalga biçimini koruyan doğrusal eşleme. Kalça ve dizde minimum korunup maksimum hedefe getiriliyor; bilekte iki uç da hedefe eşleniyor. Segment açıları kalibre açılardan yeniden kuruluyor.
  - Momentler: 2B ters dinamik sonucu ölçekleniyor (kalçada pozitif ve negatif kısım ayrı katsayıyla). Fourier uyumundan sonra ölçekleme 8 kez tekrarlanıyor.
  - Ölçeklenmiş tau dinamik olarak tutarlı olmadığı için CoP raporlanmıyor (NaN).
- Karar (kabul ölçütleri): merdivende tepe açılar hedef ±2°, tepe momentler hedef ±max(0.05 N·m/kg, %5). Merdivende CoP kontrolü kaldırıldı; artık yalnız bilgi satırı.
- Değişti: `Motion_Library.m` (`calibrateStairAngles`, `calibrateStairMoments`, `M.Calibration`), `test_motion_library.m`, `docs/M2_Motion_Library.md`, `docs/Exo_Design_Requirements.md` (merdiven aralıkları; bilek zarfı −30…33°, ±35° içinde), `docs/Data_Sources.md`. Yedek: `_backup/20261210/asama6_kalibrasyon/`.
- Test: `test_motion_library` 22/22 PASS (önceden 18/22); regresyon 32/32; smoke 21/21; `test_m3_simscape` 4/4; checkcode uyarısız.
- Sonuç (closed_loop PID, sağlıklı, %60; simülasyon): merdiven çıkma RMSE 0.30°, E 361.5 J, insan RMS 16.3 N·m; merdiven inme RMSE 0.08°, E 165.4 J, insan RMS 12.3 N·m; gerilim aşımı %0. Merdiven artık açı limitlerinin içinde.

## 2026-12-10 – M3 adım 2: Simscape kapalı çevrim
- Eklendi:
  - `Motion_Library('pelvis', ...)`: kalça merkezi yolu ve pelvis eğimi, analitik türevlerle; yürüme dahil 5 hareket. Sayısal türevle fark ≤ 4e-4 (bağıl).
  - `build_exo_bilateral('closed')` → `Exo_Bilateral_M3_CL.slx` (yeni dosya).
  - `05_Simulation/Simscape_Controller_Step.m` ve `05_Simulation/Simscape_Simulation_Manager.m`.
  - `test_m3_closed_loop.m`; `docs/M3_Simscape.md` güncellendi.
- Karar: Kontrolcü, MATLAB Function bloğunda `coder.extrinsic` ile mevcut `Controller_Manager` / `Hybrid_Controller_Manager` kodunu çağırıyor (tek kod, iki plant). ZOH 1 ms.
- Karar: Yük `d = tau_bio − tau_serbest(ref) − c·q̇_ref`; `tau_serbest` Simscape ters dinamik modelinden alınıyor.
- Karar: Simscape'te açı limitleri yumuşak durdurucu (1e4 N·m/rad, 50 N·m·s/rad, varsayımsal). `LimitHitFrac` yalnız 0.1°'nin üstündeki girişi sayıyor.
- Karar (kabul ölçütleri, sonuçlardan önce): kararlı, |ΔE| ≤ %10, |Δ insan RMS| ≤ %10, Simscape RMSE ≤ 2°.
- Test: `test_m3_closed_loop` 8/8 PASS (5 hareket × PID + yürüme × Empedans/MPC/Hibrit).
  - ΔE yürümede +%1.9…2.1, diğer hareketlerde ≤ +%0.7.
  - Δ insan RMS ≤ %1.1.
  - Yürümede fark diz hiperekstansiyon limitinden geliyor (yumuşak ve sert limit farkı).
- Regresyon 32/32, smoke 21/21, checkcode uyarısız. Yedek: `_backup/20261210/asama7_m3cl/`.
- Not: Yürüme verisinde (subject01_walk1) `pelvis_tx` neredeyse sabit (1.2 s'de −0.9 cm).
- Not: MATLAB oturumu deneme lisansıyla çalışıyor ve lisansın 4 gün içinde bitmesi bekleniyor.

## 2026-12-10 – M3 adım 3: dış iskelet segment kütleleri (varsayımsal)
- Karar (kullanıcı): MATLAB lisansı 4 gün içinde bitiyor. Öncelik sırası: (a) dış iskelet kütleleri, (b) M4 arayüz, (c) M5 sonuçları, (d) son gün tüm sonuçlar CSV/PNG olarak. Yürümede koşu bandı görünümü (veriye ilerleme eklenmeyecek); merdivende pelvis `Motion_Library`'den ilerliyor.
- Eklendi: `02_Exoskeleton_Model/Exo_Parameters.m`. Değerler: pelvis 4.0, uyluk 2.2, baldır 1.6, ayak 0.6 kg (taraf başına); toplam 12.8 kg; varsayımsal.
- Değişti: `build_exo_bilateral` (`opts.ExoMass`, dış iskelet görselleri, yarı saydam insan) ve `Simscape_Simulation_Manager`.
  - `sopts.ExoMass` varsayılan true. Model D veya ExoMass değişince kendiliğinden yeniden kuruluyor.
  - Ters dinamik modeli kütlesiz kalıyor.
- Test: `test_m3_closed_loop` 11/11 PASS. Çapraz doğrulama 8/8 değişmedi.
  - Kütleli koşu: yürüme RMSE 0.77°, insan RMS +%6.3; merdiven çıkma +%5.7; çömelme −%13.4. Enerji değişimi ≤ %1.3.
- Yedek: `_backup/20261210/asama8_exokutle/`.

## 2026-12-10 – M4: arayüz (Exo_Platform_App)
- Eklendi:
  - `07_GUI/Exo_Platform_App.m`, `07_GUI/Exo_Scene.m`, `run_exo_platform.m`, `test_m4_gui.m`, `docs/M4_GUI.md`.
  - `Motion_Library`: `M.Def` (hareket tanımı).
  - `Simscape_Simulation_Manager`: `sopts.Visualize` (Mechanics Explorer).
- Karar: Batarya kapasitesi arayüzde düzenlenebilir; varsayılan 200 Wh (varsayımsal).
- Karar: Yürümede koşu bandı görünümü; bant hızı duruştaki ayak hızından tahmin ediliyor. Merdivende basamak konumu duruş noktalarından uyduruluyor, kenar ofseti batmayı en aza indirecek şekilde taranıyor.
- Karar (sonuçtan SONRA): Merdiven inişindeki 6.5 cm batma "BİLGİ / bilinen sınırlama" olarak raporlanıyor. Kaynak M2 iniş kinematiği: duruş ayağı yaklaşık 30° burun aşağı.
- Test: `test_m4_gui` 6/6 PASS, 1 BİLGİ; smoke 21/21; checkcode uyarısız.
- Yedek: `_backup/20261210/asama9_m4/`.

## 2026-12-10 – M5: kontrolcü karşılaştırması, destek taraması, optimizasyon
- Eklendi:
  - `run_m5_results.m`: A, B, C, W bölümleri ve P (CSV'den yeniden çizim).
  - `docs/M5_Results.md`.
  - `Simscape_Simulation_Manager` / `Simscape_Controller_Step`: `GainScale` seçeneği.
- Karar: Optimizasyon sayısal çekirdekte (Simscape farkı ≤ %2.1), en iyi noktalar Simscape'te doğrulanıyor. J ağırlıkları eşit (önerilen seçenek); ağırlık duyarlılığı ayrıca raporlanıyor.
- Sonuç (simülasyon):
  - Sağlıklı senaryoda dört kontrolcü pratikte aynı (ileri besleme baskın).
  - Zayıf senaryoda MPC en düşük enerjiyi veriyor, ama yürüme ve merdivende hiçbir kontrolcü RMSE ≤ 2° koşulunu sağlamıyor.
  - Destek > %60'ta efor azalması bilek tork limiti yüzünden doyuyor.
  - PSO ve GA aynı optimuma yakınsadı (a %33, g ≈ 3.3; J 0.79, Simscape kütleli 0.93).
- Not: İlk grafiklerde renkler siyah çıktı (onaltılı sabitler `uint8`). `double` ile düzeltildi; grafikler CSV'lerden yeniden çizildi.
- Yedek: `_backup/20261210/asama10_m5/`.

## 2026-12-10 – Bilek tork sınırı 70 N·m
- Karar (kullanıcı): `cfg.TorqueLimits` bilek 45 → 70 N·m. Gerekçe "biyolojik tepe momentinin %60'ı" (`docs/Exo_Design_Requirements.md` §2).
  - Projedeki veride 70 N·m: yürüme PF tepesinin %52'si, merdiven çıkmanın %74'ü, merdiven inmenin %83'ü. Oranlar belgede açıkça yazıldı.
- Etki (sayısal, sağlıklı, PID, %60): yürümede bilek doyması %25 → %9, insan RMS 19.4 → 15.6 N·m, E 318 → 329 J.
- Bulgu (düzeltilmedi): Merdiven çıkmada DF yönlü bilek momenti 150 N·m (kalibre edilmemiş yön).
- Test: regresyon 32/32 (none modunda doyma yok, değişmedi); smoke 21/21.
- Not: M5 tabloları (45 N·m ile üretilmişti) yeniden üretilecek.
- Yedek: `_backup/20261210/asama11_bilek70/`.

## 2026-12-10 – Merdiven inişi: düz ayak + salınım yolu
- Karar (kullanıcı): Duruş ortasında ayak basamağa düz; burun önde basış yalnız ilk temasta. `Motion_Library` `flattenStance`.
- Karar: Tam düz ayak bilek DF'sini 47.6°'ye çıkarıyordu (hedef 19.5°). Düz ayak açısı DF hedefinde sınırlanıyor; baldır çok eğikken topuk hafif kalkıyor.
- Karar: İnişte salınan ayak önce kenarı aşıyor, sonra iniyor (`stairLeg`, iniş `u ≈ 0.45`'ten). Önceki yol basamak burnunun içinden geçiyordu.
- Karar: `Exo_Scene`'de temas yoksa basamaklar tabana kadar yükseltiliyor. `test_m4_gui`'deki inme "BİLGİ" istisnası kaldırıldı.
- Sonuç: inme tepe açıları hedefte; bilek limit dışı %20 → %0; animasyon batması 6.5 → 0 cm.
- Test: `test_motion_library` 22/22, `test_m4_gui(false)` 5/5, `test_m3_closed_loop` 11/11, `test_human_torque` 25/25, smoke 21/21, regresyon 32/32, checkcode uyarısız. Süre bütçesi (2 saat) içinde kaldı; yedek plan (pelvis yüksekliği ayarı) gerekmedi.
- Yedek: `_backup/20261210/asama12_inis/`.

## 2026-12-10 – M5 yeniden üretildi: kısıtlı seçim, Pareto, PID-PSO varyantı
- Karar (kullanıcı): "En uygun ayar" = efor azalması ≥ %30 (dış iskeletsiz duruma göre) ve RMSE ≤ 2° olanlar içinde enerjisi en düşük ayar. Keyfi ağırlıklı J kullanılmıyor; eşit ağırlıklı J noktası yalnız karşılaştırma için işaretleniyor.
- Karar (kullanıcı): Zayıf senaryoda kazançlar elle ayarlanmadı. "PID-PSO" varyantı ayrıca raporlanıyor: destek %60, g PSO ile, amaç kısıtlı seçim kuralı. RMSE koşulu değişmedi.
- Karar: Destek taraması %10 adım, 5 hareket × 2 senaryo (PID, Simscape, dış iskelet kütleli, bilek 70 N·m).
- Eklendi:
  - `run_m5_results` S bölümü (`M5_S_selection.csv`, `M5_Pareto_energy_effort.png`, 300 dpi). Tüm M5 grafikleri artık 300 dpi.
  - A'ya `PID-PSO` satırları ve `KazancOlcegi` sütunu.
- Sonuç (simülasyon):
  - Seçilen ayarlar: sağlıklıda PID %30–40 (güç 15–56 W), zayıfta PID %30 (15–42 W). Efor kısıtı bağlayıcı.
  - Eşit ağırlıklı J, %50–80 destek seçiyor (1.3–2.6 kat güç).
  - 70 N·m ile zayıf senaryoda tüm kontrolcüler RMSE ≤ 2° koşulunu sağlıyor.
  - PID-PSO: g 0.25–0.44; enerji kazancı küçük (yürüme 87 → 85 W).
- Eski 45 N·m B grafiği `_to_delete/06_Results/20261210_m5/` altına taşındı.
- Test: `run_m5_results` A/B/S/C/W/P hatasız; önceki adımda regresyon 32/32, smoke 21/21, `test_m3_closed_loop` 11/11; checkcode uyarısız.

## 2026-12-10 – Bilek 80 N·m; M5 yeniden üretildi (sıralı, tek oturum)
- Karar (kullanıcı): Bilek sınırı 80 N·m = yürüme biyolojik PF tepesinin (133.5 N·m) %60'ı. `setup_project.m`, `docs/Exo_Design_Requirements.md` §2.
  - Etki (sayısal, sağlıklı, PID, %60): yürümede bilek doyması %9.4 → %1.7.
- Karar (kullanıcı): Simscape/MATLAB işleri asla paralel çalıştırılmayacak; sırayla ve tek oturumda (CLAUDE.md Kurallar). Önceki paralel M5-A/M5-B koşusu, aynı modeli iki oturumun kurması yüzünden yarıda kalmıştı ve sonuç yazmamıştı.
- M5 sırayla yeniden koşuldu: A ve çapraz doğrulama, ardından B, ardından S/C/W/P.
  - `test_m3_closed_loop` 11/11.
  - Seçilen ayarlar değişmedi: sağlıklıda PID %30–40, zayıfta PID %30.
  - Eşit-J noktaları %50–90 destek.
  - Zayıf senaryoda RMSE 0.39–1.56°.
  - PID-PSO'da g = 0.25 (alt sınır aktif).
  - W: optimum destek ağırlığa göre %19–75.
- Test: regresyon 32/32, smoke 21/21, checkcode uyarısız.

## 2026-12-10 – Mechanics Explorer toplu koşularda kapalı
- Karar (kullanıcı): `build_exo_bilateral` her modelde `SimMechanicsOpenEditorOnUpdate = off` ayarlıyor. Parametre, Multibody blokları eklendikten sonra var olduğu için model sonunda ayarlanıyor.
- `Simscape_Simulation_Manager`: ID modeli her koşuda `off`. CL modeli yalnız `Visualize = true` iken (arayüz "Mechanics Explorer" düğmesi) o koşu için `on`; `onCleanup` ile tekrar `off`.
- Kayıtlı `.slx` dosyaları görsel güncellemesiyle (sonraki adım) yeniden kaydedilecek.
- Test: çömelme 1 s Simscape koşusu kararlı, ayar CL/ID `off`; checkcode uyarısız.
- Yedek: `_backup/20261210/asama15_mexp/`.

## 2026-12-10 – Simscape ve arayüz görselliği
- Karar (kullanıcı): Yalnız görsel katılar değiştirildi; kütle ve atalet aynı.
  - İnsan: yuvarlak uçlu silindirler, elipsoit pelvis, gövde, baş, kollar; ten/kıyafet rengi; opaklık 0.35.
  - Dış iskelet: dış yan metal çubuklar, turuncu silindir motorlar, mavi manşetler, kemer ve sırt kutusu.
  - Zemin ve basamaklar: `clSteps`, `floorRows`; geometri `Exo_Scene` ile aynı.
- Değişti: `build_exo_bilateral` (`vshape`, `floorVis`; eski `visual` kaldırıldı), `Simscape_Simulation_Manager` (`floorRows`), `07_GUI/Exo_Scene.m` (eklem küreleri).
- Hata düzeltmesi: `Exo_Scene`'de bacak çerçevesindeki dış iskelet parçalarına `y0` iki kez ekleniyordu; manşetler bacağın yanında çiziliyordu.
- Yeniden kaydedildi: `Exo_Bilateral_M3.slx`, `Exo_Bilateral_M3_ID.slx`, `Exo_Bilateral_M3_CL.slx` (eskileri `_backup/<tarih>/02_Exoskeleton_Model/` altında; Mechanics Explorer ayarı `off`).
- Test: `test_m3_simscape` 4/4, `test_m3_closed_loop` 11/11 (sayılar birebir aynı), regresyon 32/32, smoke 21/21, checkcode uyarısız.
- Karar (kullanıcı): `test_m4_gui(true)` batch modunda grafik zaman aşımına düştüğü için toplu koşularda çalıştırılmıyor; arayüz elle test ediliyor. Sahne PNG'leri ve `app_1.png` bu değişiklikten önceki takılan koşudan; `app_2.png` eski.
- Yedek: `_backup/20261210/asama16_gorsel/`.

## 2026-12-10 – Merdiven bilek DF momenti kalibre edildi
- Karar (kullanıcı): Merdivendeki bilek DF momenti hata sayıldı. DF yönü, ölçülmüş yürüme verisindeki DF tepesine sınırlanıyor: OpenSim gait2354 subject01 ID, sağ/sol tepe ortalaması, kütleye ölçekli = 0.227 N·m/kg.
- Karar: Aynı kural merdiven inişine de uygulandı (önce 0.96 N·m/kg).
- `Motion_Library` `calibrateStairMoments`: bilek PF/DF ayrı katsayılar (`kA`, `kD`); `cal.mAnkleDF`. `test_motion_library`: DF tepe kontrolü eklendi.
- Sonuç: çıkış DF 150 → 17 N·m, iniş 72 → 17 N·m (75 kg). Diğer hedefler değişmedi.
- Test: `test_motion_library` 24/24, `test_m3_closed_loop` 11/11, regresyon 32/32, smoke 21/21, checkcode uyarısız.
- Düzeltme (önceki kayıt): "Sahne PNG'leri ... takılan koşudan" ifadesi yanlıştı. `scene_*.png` ve `app_1.png`, `Exo_Scene` düzeltmesinden sonra üretildi; yalnız `app_2.png` eski.
- Not: M5 tabloları merdiven hareketleri için bu değişiklikten önce üretildi; yeniden üretilmeli.
- Yedek: `_backup/20261210/asama17_bilekDF/`.

## 2026-12-10 – Merdiven basamakları ayak temasından; iniş teması düzeltildi
- Karar (kullanıcı): Basamaklar Motion_Library referans ayak temas noktalarından üretiliyor. Ölçütler: duruşta batma ≤ 1 cm, salınımda ayak–kenar çakışması yok, inişte basamaklar aşağı. Arayüz açmayan test: `test_stairs_geometry` (10/10).
- Karar: İnişte "kopuk" görünen ayağın nedeni kinematikteydi: ayak bilek etrafında dönüp basamağa 7 cm batıyordu. `Motion_Library` `liftContact` eklendi:
  - Bilek yükseltiliyor (topuk kalkışı); çift destekte pelvis yükseliyor (en fazla 14 cm).
  - Kalibrasyonla dönüşümlü 6 tur; tepe açılar ve momentler hedefte.
  - Ayrıntı: `docs/M2_Motion_Library.md`.
- `Exo_Scene`: basamak uydurması referans kinematikten, kısıtlı ofset/yükseklik taraması; kamera alt sınırı ayağa göre.
- Bilinen sınırlama: Merdiven çıkmada ön ayakla basış (ayak ~36° eğik) var. Legacy pelvis yolu ve DF 11.5° hedefi nedeniyle; batma yok. Düzeltilmedi, belgelendi.
- Test: `test_motion_library` 24/24, `test_stairs_geometry` 10/10, `test_m3_closed_loop` 11/11, regresyon 32/32, smoke 21/21, checkcode uyarısız.
- Yedek: `_backup/20261210/asama18_merdiven/`.

## 2026-12-10 – Arayüz: tork grafiği, Mechanics Explorer görünümü, başlık
- Hata: Yürümede tork grafiği y 0–1 ve dikey çizgilerle görünüyordu. Çizim `07_GUI/Exo_Plot.m`'ye taşındı:
  - Eksen her çizimde sıfırlanıyor, y sınırları veriden açıkça ayarlanıyor, veri yönü sabit.
  - Veri doğrulandı: 4 kontrolcü, NaN yok.
  - Test: bozulmuş eksende 4 seçenek (`plot_panel_walking.png`).
- Karar (kullanıcı): Mechanics Explorer açılışta yan görünüm (`Front`) + Fit (`meSideView`, iç fonksiyonlar). Batch'te ME açılmadığından elle doğrulanmalı.
- Karar (kullanıcı): 3B başlık ayrı etiket satırında; araç çubuğuyla çakışmıyor.
- Test: checkcode uyarısız; `Visualize` koşusu batch'te kararlı, ME ayarı sonra `off`; smoke 21/21. Arayüz elle test edilecek (kullanıcı).

## 2026-12-10 – M5 yeniden üretildi (v4: yeni merdiven DF kalibrasyonu + basamak/iniş düzeltmesi)
- Koşu: `run_m5_results`, tek MATLAB oturumu, 1191 s, hata yok. Log: `06_Results/log_20261210_m5_v4.txt`. Çıktılar `06_Results/20261210_m5/` (A, B, C, S, W, Pareto) üzerine yazıldı; eski sürümler git geçmişinde.
- Merdiven, PID %60 (simülasyon sonucu, önceki → yeni):
  - Sağlıklı çıkma: E 362 → 302 J, tepe tork 80 (doyma %2.1) → 57 N·m (doyma yok), RMSE 0.42 → 0.38°.
  - Sağlıklı iniş: E 269 → 173 J, RMSE 0.36 → 0.42°.
  - Zayıf çıkma/iniş: E 365/276 → 301/175 J.
- Seçim (M5_S, en düşük güçle uygun aday): sağlıklı yürüme/merdiven %40, çömelme/eğilme %30; zayıf tümü %30 (PID). Eşit ağırlıklı J: yürüme %60, merdiven çıkma %70 (zayıf %80), iniş %60 (zayıf %80).
- M5_C: taban J_Simscape_kütleli 1.361; PSO 1.316 (destek %59.4, g=2.05); GA 1.320 (%60.8, g=1.96).
- Kod değişikliği yok; checkcode/smoke yeniden koşulmadı (son durum 21/21).

## 2026-12-10 – Test çıktıları düzenlendi
- Karar (kullanıcı): Tekrarlanan test çıktılarının yalnız son sürümü commit edildi; eskileri `_to_delete/20261210_eski_test_ciktilari/` altına taşındı (50 dosya, git dışı, silinmedi).
  - `20261210_m2`: son koşu `200856` (MotionLibrary_checks 24/24 PASS); 6 eski koşu taşındı.
  - `20261210_m4`: son `M4_checks_20261210_143626.csv` (5/5 PASS); 8 eski dosya taşındı.
- Commit edildi: `20261210_opensim/HumanTorque_*_143955` (tek koşu) ve 10.12 günlük logları (`log_20261210_*.txt`).

## 2026-12-10 – M4-görsel adım 1–2: MakeHuman Collada ayrıştırıcı
- Veri: `data/human_male_175/` (MakeHuman 1.2, CC0) git'e eklendi; kaynak ve lisans `docs/Data_Sources.md`.
- Yeni: `01_Human_Model/Human_Mesh_Import.m`:
  - Okunanlar: polylist (üçgenlere bölünüyor), UV, doku → köşe rengi (ten rengi sabit DefaultSkin), deri ağırlıkları, ters bağlama matrisleri, eklem hiyerarşisi.
  - Y_UP → Z_UP: `Rc = [0 0 1; 1 0 0; 0 1 0]` (X ileri, Y sol).
  - `reducepatch` ile 29470 → 20058 üçgen; ağırlık ve renk en yakın köşeden aktarılıyor.
  - Önbellek: `human_mesh_cache.mat` (0.5 MB).
- Yeni: `Human_Mesh_Segments.m`: 137 eklem 13 segmente eşleniyor (pelvis, gövde alt/üst, uyluk/baldır/ayak ×2, üst kol/ön kol ×2). Yüz kemikleri gövde üstüyle katı hareket ediyor.
- Doğrulama: `06_Results/20261211_m4/mesh_bind_pose.png` (bind pose, önden ve yandan). Ağırlık toplamları 1; checkcode uyarısız.
- Not: Mesh'te kalça eklemleri ±0.11 m, ayaklar ±0.20 m (A duruşu).

## 2026-12-10 – M4-görsel adım 3–5: iskelete bağlama, skinning, Exo_Scene, manşet yerleşimi
- Düzeltme (kullanıcı geri bildirimi, `mesh_bind_pose.png`):
  - Yüzdeki siyah noktalar mesh'ten değil, test çiziminde eklem başlarının işaretlenmesinden geliyordu.
  - Karar: kaş mesh'i yine de çizilmiyor (`Skip`); gözler düz renk (`Flat`).
  - Tişörtteki turuncu lekeler dokunun gerçek etek/omuz şeritleri ve logosuydu. Yalnız diffuse doku kullanılıyor (normal map değil); UV yerleşimi doğrulandı.
  - Köşe rengi artık şöyle hesaplanıyor: tam çözünürlükte üçgen içi 28 örnek → köşe başına medyan → bir geçiş 1-halka komşu medyanı. Alfa < 0.5 örnekler dışlanıyor; UV adası dışına taşma yok. Sonuç: `mesh_bind_pose_v2.png`. Önbellek sürümü 3.
- Yeni: `01_Human_Model/Human_Mesh_Rig.m` (`rig`, `frames`, `pose`):
  - 13 segment, linear blend skinning.
  - Uyluk/baldır ekseni düşeye hizalanıyor (mesh'teki 7.3° abdüksiyon kaldırılıyor); eksenel ölçek simülasyondaki `Lt`/`Ls`.
  - Ayak: toe-out kaldırılıyor; taban `B.soleZ`'ye, topuk-parmak uzunluğu `mtpX+0.04-heelX`'e ölçekleniyor.
  - Gövde eğimi alt ve üst gövdeye %50/%50 bölünüyor.
  - Kollar yalnız görsel: A duruşundan indiriliyor, karşı bacakla salınıyor, öne eğilmede düşey sarkıyor.
  - Ölçek: boy `sc = D.Height/mesh boyu`, kesit `g = sqrt((m/h)/(75/1.75))` (VARSAYIMSAL, yalnız görsel).
  - Normaller elle hesaplanıyor; poz başına yaklaşık 2 ms.
- `07_GUI/Exo_Scene.m`:
  - İnsan tek bir patch (19994 üçgen) olarak çiziliyor; mesh yüklenemezse eski yuvarlak segmentler çiziliyor.
  - Kalça yarı aralığı yalnız görselde mesh'ten alınıyor (0.109 m; simülasyon değişmedi).
  - Manşetler deri kesitinin dışbükey zarfı + 4 mm; manşetten çubuğa bağlantı plakası eklendi.
  - Çubuklar deriden 10 mm dışarıda; kemer kalçanın 4 mm arkasında.
  - Eksen sınırları yalnız değişince ayarlanıyor; düz zeminde kamera sabit.
  - Merdiven inişi önden-yandan gösteriliyor (arkadaki sahanlık bacakları kapatıyordu).
  - Yedek: `_backup/20261210/asama19_mesh/`.
- Yeni test: `test_m4_mesh` 20/20 PASS. Her hareket için 4 kare: `06_Results/20261211_m4/mesh_*.png`.
  - Manşet batması 0 mm; çevre medyan boşluğu en fazla 4.3 mm.
  - Çubuk–deri boşluğu 10 mm; taban–zemin ≥ −1 cm (ölçülen +7.4 mm).
  - Hız (görünmez figure): yürüme 41 fps, çömelme 44 fps. Arayüzde elle doğrulanmalı.
- Regresyon: smoke 21/21, `test_stairs_geometry` 10/10, checkcode temiz.

## 2026-12-10 – M4-görsel adım 6: Simscape segment STL'leri (MakeHuman mesh)
- Yeni: `01_Human_Model/Human_Mesh_STL.m`.
  - Mesh nötr pozda (q = 0, kollar yanda) LBS ile poz veriliyor; her üçgen ağırlık toplamı en büyük segmente atanıyor.
  - Gruplar: HAT (pelvis + gövde + kollar → Pelvis_Tilt) ve R/L Thigh, Shank, Foot (eklem çerçeveleri).
  - Her grup malzemeye göre ayrılıyor (ten, saç, göz, tişört, pantolon, ayakkabı), renk medyan. Toplam 19 File Solid (15 insan + 4 manşet).
  - Çıktı `data/human_male_175/stl/h175_m75/` (+ `manifest.mat`); her boy/kilo için ayrı klasörde bir kez üretiliyor.
  - Kalça yarı aralığı: Simscape eklemi OpenSim hz'de (0.0836 m, dinamik); bacak görselleri eklem z ekseni boyunca ±0.025 m kaydırılıyor (mesh kalçası 0.109 m). Kayma dönme ekseni boyunca olduğu için her açıda tutarlı.
- `build_exo_bilateral`: `opts.HumanMesh` (varsayılan true). Mesh STL'leri File Solid, 1 mg nokta kütle; üretilemezse eski görsel. Dış iskelet:
  - Çubuk/motor z ofseti mesh'ten (deri + 10 mm).
  - Manşetler STL halka (deri zarfı + 4 mm, kalınlık 4 mm).
  - Kemer ve sırt kutusu kalçanın arkasında; ayak plakası ayağın altında.
  - Yedek: `_backup/20261210/asama20_stl/`. Modeller `build_exo_bilateral` ile yeniden kaydedildi (eskileri `_backup/20261210/02_Exoskeleton_Model/`).
- Karar: Simscape'te mesh insan opak (opaklık 1; eski yuvarlak segmentler 0.35 idi). Dış iskelet deri dışında olduğundan görünür. `hOpM` ile değiştirilebilir.
- Çapraz doğrulama (kütle/atalet değişmedi):
  - `test_m3_simscape` 4/4, `test_m3_closed_loop` 11/11.
  - `M3_closed_loop` ve `M3_exo_mass` sayıları 20:11 koşusuyla en fazla 1.1e-6 göreli farkla aynı. Fark, görsel 1 mg nokta kütlelerinin sayısının değişmesinden geliyor.
  - Log: `06_Results/log_20261210_stl_val.txt`. Ön izleme: `06_Results/20261211_m4/simscape_stl_preview.png`.
  - Mechanics Explorer batch modunda açılmadığı için görünüm elle doğrulanmalı.

## 2026-12-10 – Son görsel düzeltmeler (özellik dondurmadan önce)
Kullanıcı geri bildirimi (4 madde). Hesaplar değişmedi; yalnız görsel katman ve kütlesiz File Solid'ler değişti.
- (1) Kollar (`Human_Mesh_Rig`, `armMode`):
  - Önce dinlenme pozu: üst kol A duruşundan gövde yanına (omuz abdüksiyonu 7°). Dirsek, bind pose'daki bükülmeden (düzlemi korunarak) hedef açıya getiriliyor; el ön kolla katı.
  - Salınım bu pozun üstüne ekleniyor:
    - yürüme: 0.45 × (karşı kalça − aynı kalça), ±20°; dirsek 17° + 0.4 × öne salınım
    - merdiven: 0.25 × (aynı fark), ±10°; dirsek 20°
    - çömelme: öne 0.45 × ortalama diz fleksiyonu (en çok 60°, denge); dirsek 20°
    - eğilme: sarkık; dirsek 8°
  - Gövde eğiminin %90'ı telafi ediliyor. Simscape STL'leri `rest` pozunda (dirsek 17°).
- (2) Kemer (`Exo_Scene`, `Human_Mesh_STL`, `build_exo_bilateral`):
  - Kemer artık bel kesitinin (tişört dahil; kollar ve bacaklar hariç) dışbükey zarfı + 6 mm olan bir halka, kalça merkezinin 3–9 cm üstünde.
  - Bel bandındaki deri ve tişört köşeleri pelvise bağlandı (bandın 4 cm üstüne kadar yumuşak geçiş). Böylece gövde eğilince kemer batmıyor ve açılmıyor.
  - Sırt kutusu kemerin arka yüzüne bağlı; kemerin yanından kalça motoruna dikey plaka eklendi. Simscape'te `belt.stl` ve tuğlalar kullanılıyor.
- (3) Taban boşluğu: zemin yalnız çizimde, yerdeki ayağın mesh tabanı ile simülasyon tabanı arasındaki medyan fark kadar (−1 mm) kaydırılıyor (`F.floorVisDz`). Arayüz ve Mechanics Explorer zemini (`floorRows`) için geçerli. Basamak uydurması ve `F.floorZ` değişmedi.
- Hata düzeltmesi (önceden vardı, yalnız görsel): `Exo_Scene` düz zemin ve koşu bandında `F.floorZ = min([F.heel(:); F.toe(:)])` topuk/parmak dizilerinin x satırlarını da katıyordu. Artık yalnız düşey satırlar kullanılıyor. Merdiven etkilenmiyordu.
- (4) Simscape renkleri:
  - Mesh File Solid'leri gelişmiş görsel özelliklerle çiziliyor: ortam rengi = renk, öz ışıma = 0.30 × renk, düşük parlaklık.
  - Malzeme rengi artık tüm mesh'teki medyan; ayakkabının bilekteki parçası ayakla aynı tonda.
  - Mechanics Explorer batch modunda açılmadığı için ton elle doğrulanmalı.
- Testler:
  - `test_m4_mesh` 33/33 (yeni: kemer batması 0 mm, medyan boşluk ≤ 10 mm; yerdeki ayakta taban boşluğu medyanı ≤ 3 mm; itme anında batma ≤ 6 mm).
  - smoke 21/21, `test_stairs_geometry` 10/10, `test_m3_simscape` 4/4, `test_m3_closed_loop` 11/11.
  - `M3_closed_loop` önceki koşuyla birebir aynı (göreli fark 0), `M3_exo_mass` 1.7e-12. checkcode temiz.
  - Log: `06_Results/log_20261210_gorsel_son.txt`. Kareler: `06_Results/20261211_m4/mesh_*.png`, `simscape_stl_preview.png`.
- Yedek: `_backup/20261210/asama21_gorsel_son/`.

## 2026-12-11 – Merdiven çıkışı: düz ayakla duruş
- Karar (kullanıcı, 10.12): çıkışta basış ön-orta ayakla, duruşun büyük kısmında taban basamağa paralel, topuk yalnız itmede kalkar. Önceden ayak duruş boyunca ~36° parmak aşağıydı.
- `Motion_Library`:
  - Çıkışa da `flattenStance` + `liftContact` uygulanıyor; yeni `shankUpright`: baldır eğimi DF sınırında (11.5°), pelvis geriye kayıyor.
  - Duruşta bilek, kalibrasyonsuz legacy bilek yoluna (A0) sabitleniyor.
  - Son adım kalibrasyon.
- Hata düzeltmesi (yarım kalan ilk denemede): kalibrasyon her turda duruş bileğini ~2 cm kaydırıyordu. Birikince parmak basamak kenarını geçiyor, bilek 17 cm kaldırılıyordu. Sonuç: batma 5.9 cm, `test_stairs_geometry` 6/10. A0 sabitlemesi bunu çözdü.
- İniş değişmedi (aynı 6 tur, aynı sayılar).
- Testler:
  - `test_motion_library` 24/24: çıkış tepe açıları [67.3 94.6 25.5 11.7]°, hedef [67.5 94.5 25.5 11.5].
  - `test_stairs_geometry` 10/10: çıkışta batma 0.00 cm, ayak duruşta 0°.
  - smoke 21/21, `test_m3_simscape` 4/4, `test_m3_closed_loop` 11/11. checkcode temiz.
  - `test_m4_mesh` 31/33: yalnız yürüme ve çömelme animasyonu 17–19 fps (< 20). Commit'teki eski `Motion_Library` ile de aynı (17.5 fps), yani değişiklikle ilgisiz. Bilgisayar pilde çalışıyordu (%48, şarj olmuyor); önceki 43 fps ölçümü büyük olasılıkla şarjdayken alındı. Şarjda yeniden doğrulanmalı.
  - Log: `06_Results/log_20261211_cikis_duzayak.txt`.
- Uyarı: çıkışın `tau_bio`'su değişti → M5 çıkış sonuçları yeniden üretilmeli.
- Belge: `docs/M2_Motion_Library.md` "Merdiven çıkışı: düz ayakla duruş".
- Yedek: `_backup/20261210/asama22_cikis/` (değişiklik öncesi), `_backup/20261210/asama22_cikis_wip/` (hatalı ilk deneme).

## 2026-12-11 – M5 yeniden üretildi (v5: merdiven çıkışı düz ayak)
- Koşu: `run_m5_results({'A','B','S','C','W'})`, tek MATLAB oturumu, 1129 s, hata yok. Log: `06_Results/log_20261211_m5_v5.txt`. Çıktılar `06_Results/20261210_m5/` üzerine yazıldı (eskiler git geçmişinde).
- Yalnız merdiven çıkma değişti (diğerleri v4 ile aynı). PID %60, önceki → yeni:
  - Sağlıklı: 76 → 106 W, efor azalması %56 → %39, RMSE 0.38 → 0.66°.
  - Zayıf: 75 → 115 W, %59 → %48, RMSE 1.19 → 1.70°.
- Seçim (M5_S): sağlıklı çıkma %50 (90 W), zayıf çıkma %40 (84 W); diğerleri değişmedi (yürüme/iniş %40 sağlıklı, geri kalan %30).
- `docs/M5_Results.md` v5'e güncellendi (v4 sayıları belgeye hiç işlenmemişti; bu sürümde v3→v4→v5 farkları birlikte yazıldı). Yedek: `_backup/20261211/docs/`.

## 2026-12-11 – run_project arayüzü: Exo_Platform_App (madde 5)
- Karar (kullanıcı): `run_project` argümansız ve çıktısız çağrılınca `Exo_Platform_App` açılıyor (önceden `Main_App`). Ad-değer seçenekli toplu (batch) mod değişmedi.
- Eski `07_GUI/Main_App.m` → `legacy/Main_App.m` (git mv; legacy MATLAB yolunda değil). Taşıma, index'te hazır beklediği için yanlışlıkla M5 v5 commit'ine (269c546) girdi.
- Kökteki `Human_exoskeleton_hil.m` da `Main_App` çağırıyordu; artık `Exo_Platform_App` açıyor.
- Test: checkcode temiz; `which Main_App` boş; `run_project('Motion','Yürüme','Controller','PID','Duration',2)` çalıştı; `validate_project` FAIL 0. Arayüzün açılışı batch'te test edilmedi (uifigure); elle doğrulanmalı.
- Yedek: `_backup/20261211/root/`, `_backup/20261211/07_GUI/`.

## 2026-12-11 – Yürüme sahnesinde asılı gri nokta (madde 4)
- Hata: Mechanics Explorer zemini 10 tuğla (`clSteps`). Yürüme ve düz zeminde kullanılmayan 9 satır `[0 -50 0.01 0.01]`, yani 1x1 cm kesitli, 1.2 m derinlikli gri tuğlalar olarak 50 m aşağıda duruyordu. Bunlar asılı gri nokta gibi görünüyor ve Fit görünümünü uzaklaştırıyordu.
- Düzeltme: `clSteps` 10x5 oldu (5. sütun opaklık, `build_exo_bilateral/floorVis` → `GraphicOpacity`). Kullanılmayan satırlar opaklık 0 ve zemin tuğlasının içinde (`Simscape_Simulation_Manager/floorRows`).
- Arayüz sahnesinde (`Exo_Scene`) böyle bir nokta yok (kareler `mesh_Yurume.png`); düzeltme yalnız ME tarafında.
- Test: checkcode temiz; `test_m3_simscape` 4/4, `test_m3_closed_loop` 11/11 (yalnız görsel). ME'deki görünüm video oturumunda doğrulanacak.
- Yedek: `_backup/20261211/02_Exoskeleton_Model/`, `_backup/20261211/05_Simulation/`.

## 2026-12-11 – Motor görselleri (madde 3)
- Karar (kullanıcı): turuncu motorlar çap ~8 cm, kalınlık ~5 cm, eklem ekseni (y) boyunca, çubukların dış tarafında; arayüzde ve Simscape'te.
- `Exo_Parameters`: yeni görsel alanlar `MotorRadius` 0.04, `MotorWidth` 0.05, `BarHalfThick` 0.01 m. Kütle alanları değişmedi.
- `Exo_Scene`: motor iki kapağıyla tek kapalı yüzey (`cylY`). Çubuğun dış yüzünden dışa uzanıyor; diz motoru uyluk/baldır çubuklarından dıştakinin dışında. Önceden çubuğa ortalanmış ve farklı boyutlardaydı (r 4–5 cm).
- `build_exo_bilateral`: aynı yerleşim (z = çubuk + 1 cm + 2.5 cm, r 4 cm, uzunluk 5 cm); yalnız görsel, 1 mg.
- Test:
  - checkcode temiz.
  - `test_m4_mesh`: FAIL yok; şarjda yürüme 40.1, çömelme 44.3 fps. Pildeki 17 fps sonucu böylece doğrulandı: neden güç kısıtıydı.
  - `test_m3_simscape` 4/4, `test_m3_closed_loop` 11/11, sayılar öncekiyle aynı.
  - Yakın plan: `06_Results/20261211_m4/motor_closeup.png`. Log: `06_Results/log_20261211_motor.txt`.
  - Simscape görünümü ME videolarında doğrulanacak.
- Yedek: `_backup/20261211/` (Exo_Scene, build_exo_bilateral, Exo_Parameters).

## 2026-12-11 – Test çıktıları düzenlendi
- Karar (kullanıcı): tekrarlanan, zaman damgalı test çıktıları commit edilmiyor. Her serinin en yeni dosyası yerinde bırakıldı (git dışı, 17 dosya); 57 eski dosya `_to_delete/20261211_eski_test_ciktilari/` altına taşındı (silinmedi).
- `data/human_male_175/stl/h200_m110/` (200 cm / 110 kg profilin STL'leri, bir test koşusundan) dokunulmadı, commit edilmedi.

## 2026-12-11 – Mechanics Explorer: yarı saydam, dar zemin; meSideView kaldırıldı (A)
- Karar (kullanıcı): ME zemini ve basamakları opaklık 0.3, genişlik 0.7 m (önce 1, 1.2 m); insanı örtmez. Yalnız görsel (1 mg).
- Açılış görünümü (yandan-üstten) koddan güvenilir ayarlanamadı; 30 dk sınırı içinde kod kaldırıldı ve elle ayar `docs/M4_GUI.md`'ye yazıldı. Bulgular:
  - Masaüstü modunda `Visualize = true` koşusundan sonra 90 s beklendi; Explorer açılmadı, `setView` her seferinde "Multibody Explorer is not open" hatası verdi. `-nodesktop` ve `-batch` modlarında da aynı.
  - R2026b `sm_lib`'de Camera Frame bloğu yok; kameralar yalnız Explorer'ın Camera Manager'ından.
- Karar (kullanıcı, 11.12): video üretilmiyor; sunum içeriği kullanıcıda.
- Açık nokta: arayüzdeki "Mechanics Explorer" düğmesinin pencereyi açtığı elle doğrulanmalı (otomatik oturumlarda açılmadı).
- Test: checkcode temiz; `test_m3_simscape` 4/4, `test_m3_closed_loop` 11/11 (sayılar aynı). Log: `06_Results/log_20261211_me_floor.txt`.
- Yedek: `_backup/20261211/` (`*_A.m`, `docs/M4_GUI.md`).

## 2026-12-11 – Arayüz sahnesi: sabit kamera ve eksen kilidi (B)
- Hata (kullanıcı): merdivende arayüz kamerası insanı izliyordu ve eksen sınırları her karede değişiyordu. Basamaklar ayağın altından kayıyor gibi görünüyor, sahne yamuluyordu (görünen aralık 1.5–2.4 m).
- Düzeltme (`Exo_Scene`): sınırlar `build`'de bir kez, insanın tüm yolunu kapsayacak şekilde hesaplanıyor. Ayrıca:
  - DataAspectRatio [1 1 1]; limit, oran ve kamera modları manual (konum, hedef, yukarı vektör, görüş açısı sabit).
  - Eksen çizgileri ve tick'ler gizli (`axis off`); `frame` eksene dokunmuyor.
  - Aynı kilitler beş harekete de uygulanıyor.
- Yeni test `test_m4_scene_lock`: 15/15 PASS (5 hareket × sabitlik, kilit, kapsama).
- Hesaplar değişmedi:
  - `test_regression_none` 32/32 birebir aynı; smoke 21/21.
  - `test_motion_library` 24/24, `test_stairs_geometry` 10/10.
  - `test_m4_mesh` FAIL yok (şarjda yürüme 31, çömelme 37 fps).
  - `test_m3_simscape` 4/4, `test_m3_closed_loop` 11/11. checkcode temiz.
  - Log: `06_Results/log_20261211_scene_lock.txt`.
- Yedek: `_backup/20261211/07_GUI/Exo_Scene.m` (madde 3'ten önceki sürüm); motor değişikliği sonrası sürüm git geçmişinde (62f958b).

## 2026-12-11 – ÖZELLİK DONDURMA
- Karar (kullanıcı): bu kayıttan sonra yeni özellik yok. Yalnız hata düzeltmeleri yapılır (CLAUDE.md takvimi: 15–16 Ara hata düzeltme; 18–27 Ara kod değişikliği yalnız hata için).
- Kapsam (kullanıcı, 11.12): sunum içeriği (video, ekran kaydı, slayt, sunum/tez grafikleri, metin) kullanıcıda; proje tarafı kod, model, arayüz ve hesap sonuçları.
- Dondurma anındaki test durumu:
  - regresyon 32/32, smoke 21/21.
  - `test_motion_library` 24/24, `test_stairs_geometry` 10/10.
  - `test_m4_mesh` FAIL yok, `test_m4_scene_lock` 15/15.
  - `test_m3_simscape` 4/4, `test_m3_closed_loop` 11/11.
  - M5 v5 sonuçları `06_Results/20261210_m5/`.
- Açık, elle doğrulanacak:
  - Arayüzün açılışı (`run_project`) ve "Mechanics Explorer" düğmesi: otomatik oturumlarda ME açılmadı.
  - ME görünümü elle ayarlanıyor (`docs/M4_GUI.md`).
- Tekrarlanan zaman damgalı test çıktılarının eskileri `_to_delete/20261211_eski_test_ciktilari/` altına taşındı; en yenileri yerinde, commit edilmedi.

## 2026-12-11 – Arayüz sahnesi: serbest bakış, "Görünümü sıfırla" (B düzeltmesi; görsel hata düzeltmesi, dondurmaya uygun)
- Kullanıcı: önceki kilit fazla katıydı. Başlangıç açısı sabit olmalı, döndürme/yakınlaştırma/kaydırma her zaman serbest kalmalı.
- `Exo_Scene`:
  - Kamera ve sınırlar yalnız `build`'de (animasyon başı) ve yeni `Exo_Scene('reset', H)` ile ayarlanıyor; `frame` bunlara hiç dokunmuyor (kullanıcı bakışı korunuyor).
  - Izgara ve eksen kutusu geri geldi; tick etiketleri gizli.
  - Tüm patch/surface/line nesnelerinde Clipping 'off'.
  - Sınırlar: x/z insanın yolu + 0.5 m, y ±1 m (önce ±0.7), DataAspectRatio [1 1 1].
- `Exo_Platform_App`: başlık satırına "Görünümü sıfırla" düğmesi.
- `test_m4_scene_lock` yeniden yazıldı: 30/30. Kontroller: frame kamera/sınırları değiştirmiyor; camorbit/camzoom/campan + sınır değişikliği oynatmada korunuyor; reset başlangıca dönüyor; ızgara/kutu/tick; Clipping off; sınır payları.
- Hesaplar değişmedi:
  - regresyon 32/32 birebir aynı, smoke 21/21.
  - `test_motion_library` 24/24, `test_stairs_geometry` 10/10.
  - `test_m4_mesh` FAIL yok (41/43 fps).
  - `test_m3_simscape` 4/4, `test_m3_closed_loop` 11/11. checkcode temiz.
  - Log: `06_Results/log_20261211_scene_view.txt`.
- Arayüzdeki fare etkileşimi ve düğme batch'te test edilemez (uifigure); elle doğrulanmalı.
- Yedek: `_backup/20261211/07_GUI/` (`Exo_Scene_B1.m`, `Exo_Platform_App.m`), `_backup/20261211/root/test_m4_scene_lock.m`.

## 2026-12-11 – Arayüz 3B sahnesi fareyle döndürülemiyordu (hata düzeltmesi)
- Kullanıcı elle testi (7759d2f sonrası): sahne döndürülemiyor. Neden: etkileşimler açıkça tanımlanmamıştı.
- `Exo_Scene/setupInteraction`, her `build` sonunda kuruluyor:
  - Etkileşimler: `enableDefaultInteractivity`, ardından `Interactions = [rotateInteraction zoomInteraction]`.
  - Karar: `panInteraction` diziye eklenemiyor; MATLAB "Conflicting interactions found" hatası veriyor, rotate ve pan ikisi de sürükleme. Kaydırma araç çubuğundaki pan düğmesiyle.
  - Araç çubuğu: `axtoolbar(ax,{'rotate','pan','zoomin','zoomout','restoreview'})`. restoreview'in geri çağrımı "Görünümü sıfırla" ile aynı (`resetView`); `InteractionOptions.Restored*` aynı başlangıç bakışı.
  - Denendi: `cla`/`hold` Interactions'ı sıfırlamıyor; `InteractionOptions` bir değer nesnesi, eksene geri yazılması gerekiyor.
- `Exo_Platform_App`: fare basılıyken (`WindowButtonDown/Up`) zamanlayıcı kare güncellemesini atlıyor; `drawnow limitrate` aynı.
- Mechanics Explorer'a dokunulmadı (kullanıcı: çalışıyor).
- Test:
  - `test_m4_scene_lock` 40/40. Yeni kontroller: Interactions'ta Rotate+Zoom; araç çubuğunda 5 düğme; restoreview geri çağrımı başlangıç bakışına dönüyor (fark 0).
  - regresyon 32/32 birebir aynı, smoke 21/21, `test_stairs_geometry` 10/10.
  - `test_m4_mesh` FAIL yok (40.6/43.0 fps), `test_m3_simscape` 4/4, `test_m3_closed_loop` 11/11. checkcode temiz.
  - Log: `06_Results/log_20261211_scene_interact.txt`.
  - Fare testi elle (kullanıcı).
- `docs/M4_GUI.md`'de commit edilmemiş değişiklik bulunmadı; son düzenleme 7759d2f'deydi. Bu düzeltme için belge güncellendi.
- Yedek: `_backup/20261211/07_GUI/*_B2.m`.

## 2026-12-11 – Mechanics Explorer görseli (yalnız görsel; arayüz ve hesaplar değişmedi)
- Kullanıcı: ME çalışıyor. d879b74'teki zemin değişiklikleri geri alındı: derinlik 1.2 m, opaklık 1 (62f958b'deki gibi). Kullanılmayan tuğlalar opaklık 0 kaldı (gri nokta düzeltmesi).
- Gri ağırlık simgeleri: görsel solid'ler (insan STL'leri, zemin/basamak tuğlaları, dış iskelet görselleri) 'PointMass' idi.
  - Artık 'Custom': kütle 1e-6 kg (aynı), kütle merkezi [0 0 0], atalet [1e-12 1e-12 1e-12], ürünler 0 (`build_exo_bilateral/visInertia`).
  - CL modelinde 75 görsel solid'in hepsi Custom; PointMass kalmadı. Gerçek kütleli Inertia bloklarına dokunulmadı.
- Merdivende ME basamakları 4 s'lik yolu kapsamıyordu (sabit 10 basamak, k = -2..7).
  - `floorRows`: basamaklar ayak yolunun tamamını + her iki uçta 2 basamak kapsıyor.
  - Tuğla sayısı 10 → 24 (arayüzün en uzun süresi 8 s); 24'ü aşarsa uyarı.
- İnsan STL segmentleri eklemde birleşmiyordu.
  - `Human_Mesh_STL` (manifest sürüm 3 → 4): kalça (HAT–uyluk), diz ve bilekte, eklem noktasına 12–15 cm içindeki üçgenlerden komşu gruba 2.5 cm'den yakın olanlar o gruba da ekleniyor. 824 üçgen örtüşme; yeni `R/L_Foot_pants.stl`.
  - Görsel kontrol (`06_Results/20261211_m4/stl_overlap.png`): diz 0°'de kesintisiz. Diz 70° / kalça 40°'de dizin önünde ve kalçanın arkasında küçük kama açıklıklar kalıyor (rijit segment; 2–3 cm sınırı aşılmadı).
- Test:
  - checkcode temiz; regresyon 32/32 birebir aynı; smoke 21/21.
  - `test_m3_simscape` 4/4, `test_m3_closed_loop` 11/11, `test_m4_mesh` 33/33.
  - Çapraz doğrulama sayıları önceki koşuyla: hesap sütunlarında en büyük göreli fark 9.7e-7 (`M3_closed_loop`), 9.4e-8 (`M3_exo_mass`). Görsel solid'lerin 1e-12 ataletinden; duvar saati sütunu hariç.
  - Log: `06_Results/log_20261211_me_gorsel.txt`.
  - ME görünümü elle doğrulanacak (kullanıcı).
- Yedek: `_backup/20261211/asama_me_gorsel/`.

## 2026-12-11 – Arayüz: "Yürüme" görünen adı
- `07_GUI/Exo_Platform_App.m`: hareket listesinde `'Yürüme (OpenSim gait2354)'` → `'Yürüme'`. 3B sahne başlığı ve ilerleme/rapor metinleri `dMot.Value`'dan geldiği için onlar da "Yürüme" gösteriyor. Yalnız görünen metin: `motKeys` (`ML_Yurume` …) indeksle eşleniyor, iç anahtarlar/hesaplar değişmedi. Veri kaynağı (OpenSim gait2354) docs/ ve tezde belirtilmeye devam ediyor.
- Test: `checkcode` 0 uyarı, `run_smoke_tests` 21/21 PASS, `test_m4_scene_lock` 37/37 PASS, `test_m4_gui(false)` 5/5 PASS. Log: `06_Results/log_20261211_yurume_label.txt`.
- Yedek: `_backup/20261211/07_GUI/Exo_Platform_App.m`.
