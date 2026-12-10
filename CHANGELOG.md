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
