# M3 — Simscape Multibody bilateral model

Durum: 10.12.2026, adım 1 (gövde ve dinamik doğrulama). Sonuçlar **simülasyon sonucudur**.

## Mevcut modellerin incelemesi (salt okunur)

İki model yüklendi; hiçbiri kaydedilmedi. Dosyaların MD5 değerleri inceleme öncesi ve sonrası aynı.

| Model | Bulgular |
|---|---|
| `Full_Exoskeleton_3D_Bilateral.slx` (209 KB) | 67 blok, 6 revolute eklem. **Sol taraftaki 12 blok hiç bağlı değil** (3 eklem, 4 dönüşüm, 3 katı cisim vb.); toplam 45 port boşta. Sağ eklemlerin tork girişi ve sensör portları da boşta. Yalnız 1 tork girişi (Step) var. Bütün katı cisimler yoğunluğu 1000 kg/m³ olan kutular; antropometri kullanılmamış. Eklem limitleri ±90°. |
| `Full_Exoskeleton_3D.slx` (152 KB) | 55 blok. Yalnız sağ bacak (3 eklem), hareket girişli (kinematik oynatma). Kütleler yine yoğunluk 1000 kg/m³ olan kutular. |

Bu durum CLAUDE.md Bilinen sorun #8'deki şüpheyi doğruluyor: sol taraf blokları kaydedilmiş, ama **bağlanmamış**.

## Karar: modeli betikle yeniden kurmak

Eski modeller onarılmadı. Yeni model `02_Exoskeleton_Model/build_exo_bilateral.m` betiğiyle kuruluyor:

- Model tekrar üretilebilir, parametreleri kodda okunabilir.
- Gövde parametreleri sayısal çekirdekle aynı kaynaktan geliyor (`OpenSim_Body_Model`).
- Eski `.slx` dosyalarına dokunulmuyor. Yeni dosyalar `Exo_Bilateral_M3.slx` (tork girişli) ve `Exo_Bilateral_M3_ID.slx` (hareket girişli). Aynı adlı dosya varsa önce `_backup` altına kopyalanıyor.

**Yapı.** Çerçeve OpenSim ile aynı: x ileri, y yukarı, z sağa; yerçekimi −y.
- Dünya → Prismatic X → Prismatic Y → Revolute Z (pelvis eğimi). Pelvis bu zincirle referanstan kinematik olarak sürülüyor.
- Pelvis çerçevesinin başlangıcı kalça merkezi. Sağ ve sol kalça ±z ofsetinde.
- Her bacak: kalça → uyluk → diz → baldır → bilek → ayak. Üç eklem de z ekseni etrafında revolute.
- Kütle, kütle merkezi ve atalet `Inertia` bloklarında (OpenSim subject01, profile ölçekli).
- Görsel kutular kütlesiz (1 mg nokta kütle).
- Diz işareti model içinde dönüştürülüyor; giriş ve çıkışlar proje işaretinde (diz +fleksiyon).
- Hareket girişlerine konum, hız ve ivme **doğrudan** veriliyor (Simulink-PS `provide` modu). Filtre yok.
  - İlk sürümde 2 ms'lik 2. derece filtre kullanılmıştı. `From Workspace`'in doğrusal enterpolasyonu yüzünden ivme gürültülü çıktı ve merdivende uyum r = 0.986'da kaldı.

## Doğrulama (`test_m3_simscape.m`)

| Kontrol | Sonuç |
|---|---|
| inverse, çömelme: Simscape eklem torku ~ `Sagittal_Inverse_Dynamics` (serbest bacak) | PASS: r = 1.0000, RMSE ≤ %0.02 |
| inverse, merdiven çıkma | PASS: r = 1.0000, RMSE ≤ %0.00002 |
| forward, çömelme: aynı torklar açık çevrimde, ilk 0.5 s | PASS: RMSE < 0.005° |
| forward, merdiven çıkma | PASS: RMSE < 0.005° |

Kabul ölçütleri (Karar): inverse için r ≥ 0.99 ve RMSE ≤ %5; forward için RMSE ≤ 2°.

Sonuç: Simscape modeli ile sayısal 2B ters dinamik aynı gövdeyi ve aynı dinamiği temsil ediyor. Böylece Simscape modeli, M2'deki ters dinamiğin bağımsız bir doğrulaması da oluyor.

## Sonraki adımlar

1. **Kontrolcüler:** PID, Empedans, MPC ve Hibrit, forward modele Simulink MATLAB Function bloklarıyla bağlanacak. Mevcut `Controller_Manager` ve `Hybrid_Controller_Manager` kodu kullanılacak; kontrol periyodu 1 ms (ZOH).
2. **İnsan modeli ve yük:**
   - `tau_h` (V3 tipi, varsayımsal) eklem torkuna eklenecek.
   - Temas yükü `d = tau_bio − tau_serbest_bacak(ref)` bozucu tork olarak uygulanacak. Böylece sayısal çekirdekteki `closed_loop` denklemiyle aynı yapı kurulmuş olur.
3. **Dış iskelet segment kütleleri:** henüz modelde yok; varsayımsal değerler belgelenerek eklenecek.
4. **Çapraz doğrulama:** aynı senaryoda `Simulation_Manager` (`closed_loop`) ile Simscape sonuçları RMSE, enerji ve efor üzerinden karşılaştırılacak.
5. **Görsel:** Mechanics Explorer'da insan segmentlerinin daha gerçekçi görünmesi M4 kapsamında.
