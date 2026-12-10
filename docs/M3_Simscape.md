# M3 — Simscape Multibody bilateral model

Durum: 10.12.2026, adım 1 (gövde ve dinamik doğrulama) ve adım 2 (kapalı çevrim). Sonuçlar **simülasyon sonucudur**.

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

## Adım 2: kapalı çevrim (`Exo_Bilateral_M3_CL.slx`)

Model `build_exo_bilateral('closed', D)` ile kuruluyor. Koşturma: `Simscape_Simulation_Manager` (çıktı alanları sayısal çekirdekteki `closed_loop` ile aynı).

Eklem torku, sayısal çekirdekteki denklemle aynı yapıda:

`tau_eklem = tau_exo + tau_h − d − c·q̇`

- `tau_exo = sat(tc + assist·tau_bio)`. Kontrolcü bir MATLAB Function bloğunda, Zero-Order Hold ile 1 ms periyotta çalışıyor. Blok `coder.extrinsic` ile `Simscape_Controller_Step` fonksiyonunu çağırıyor; bu fonksiyon sayısal çekirdekle **aynı** `Controller_Manager` / `Hybrid_Controller_Manager` kodunu kullanıyor.
- `tau_h = ffAcc·(1−assist)·tau_bio − Kh·e − Dh·ė`. Simulink bloklarıyla sürekli hesaplanıyor. Parametreler `Human_Torque_Model` ile aynı (V3, varsayımsal).
- `d = tau_bio − tau_serbest(ref) − c·q̇_ref`. `tau_serbest`, aynı gövdenin hareket girişli Simscape ters dinamiğinden (`Exo_Bilateral_M3_ID`) alınıyor. Referans tam izlenirse bacaklar referansı izliyor.
- Pelvis `Motion_Library('pelvis')` ile kinematik olarak sürülüyor. Yürümede OpenSim `pelvis_tx/ty/tilt` kullanılıyor. Not: bu denemede `pelvis_tx` 1.2 s'de yalnız −0.9 cm değişiyor (pelvis neredeyse yerinde); sabit ilerleme hızının eklem torkuna etkisi zaten yok.
- Açı limitleri yumuşak mekanik durdurucu (Karar, varsayımsal: 1e4 N·m/rad, 50 N·m·s/rad). Sayısal çekirdekte ise sert kırpma ve hız sıfırlama var. 0.1°'nin altındaki giriş temas sayılıyor, ihlal değil.

**Doğrulama (`test_m3_closed_loop.m`; sağlıklı senaryo, %60 destek, 4 s).** Kabul ölçütleri sonuçlardan önce sabitlendi: Simscape kararlı, |ΔE| ≤ %10, |Δ insan RMS| ≤ %10, Simscape ortalama RMSE ≤ 2°.

| Hareket | Kontrolcü | RMSE sayısal / Simscape (°) | E sayısal / Simscape (J) | İnsan RMS (N·m) | Sonuç |
|---|---|---|---|---|---|
| Yürüme | PID | 0.55 / 0.64 | 318.3 / 324.2 (+%1.9) | 19.40 / 19.59 | PASS |
| Merdiven çıkma | PID | 0.30 / 0.30 | 361.5 / 361.9 (+%0.1) | 16.35 / 16.29 | PASS |
| Merdiven inme | PID | 0.08 / 0.08 | 165.4 / 166.6 (+%0.7) | 12.30 / 12.29 | PASS |
| Çömelme | PID | 0.08 / 0.09 | 338.7 / 339.2 (+%0.1) | 15.36 / 15.36 | PASS |
| Öne eğilme | PID | 0.06 / 0.06 | 152.9 / 153.1 (+%0.1) | 14.31 / 14.32 | PASS |
| Yürüme | Empedans | 0.55 / 0.64 | 318.3 / 324.8 (+%2.1) | 19.41 / 19.62 | PASS |
| Yürüme | MPC | 0.56 / 0.65 | 315.3 / 321.6 (+%2.0) | 19.43 / 19.65 | PASS |
| Yürüme | Hibrit | 0.55 / 0.64 | 317.9 / 324.2 (+%2.0) | 19.41 / 19.62 | PASS |

Yorum: Yürümede fark biraz daha büyük. Bunun nedeni diz limiti: OpenSim referans dizi, sağda zamanın %4'ünde, solda %17'sinde 0°'nin altına iniyor (hiperekstansiyon). Simscape'te diz yumuşak durdurucuya en fazla 0.3° giriyor, sayısal çekirdek ise sert kırpıyor. Diğer hareketlerde iki plant pratikte aynı sonucu veriyor.

Süre: modeller kurulduktan sonra 4 s'lik bir koşu 10–18 s sürüyor. İlk koşuda model kurulumu ve derleme 60–120 s ekliyor.

## Sonraki adımlar

1. YAPILDI (adım 2): kontrolcüler ve insan modeli kapalı çevrimde; sayısal çekirdekle çapraz doğrulama 8/8 PASS.
2. **Dış iskelet segment kütleleri:** henüz modelde yok; varsayımsal değerler belgelenerek eklenecek. Bu, iki plantın ayrıştığı ilk nokta olacak (sayısal çekirdekte karşılığı yok).
3. **Görsel:** Mechanics Explorer'da insan segmentlerinin daha gerçekçi görünmesi M4 kapsamında.
4. **M4 arayüzü** `Simscape_Simulation_Manager`'ı çağırabilir (çıktı alanları sayısal çekirdekle aynı).

## Adım 3: dış iskelet segment kütleleri (VARSAYIMSAL)

`02_Exoskeleton_Model/Exo_Parameters.m`: pelvis 4.0 kg, uyluk 2.2 kg, baldır 1.6 kg, ayak 0.6 kg (taraf başına); toplam 12.8 kg. Değerler ölçülmüş veya üretici verisi değil; tipik alt ekstremite dış iskelet mertebesinde seçilmiş varsayımlar. Kütle merkezi segment boyunun oranı olarak (uyluk 0.60, baldır 0.65); atalet ince çubuk yaklaşımıyla.

- Kütleler yalnız kapalı çevrim modeline eklenir (`opts.ExoMass`). Ters dinamik modeli (`tau_serbest`) kütlesiz kalır; aksi halde `d` yükü dış iskeletin ağırlığını iptal ederdi.
- Böylece dış iskeletin ağırlığı ve ataleti, kontrolcü ile insanın birlikte taşıması gereken ek bir yük olur.
- İnsan görselleri yarı saydam (opaklık 0.35). Dış iskelet çubukları bacağın 9 cm dışında; aktüatörler turuncu.
- Çapraz doğrulama `ExoMass = false` ile yapılır, çünkü sayısal çekirdekte bu kütlelerin karşılığı yok.

| Hareket (PID, %60) | RMSE kütlesiz / kütleli (°) | ΔE | Δ insan RMS |
|---|---|---|---|
| Yürüme | 0.64 / 0.77 | +%1.3 | +%6.3 |
| Merdiven çıkma | 0.30 / 0.61 | −%0.4 | +%5.7 |
| Çömelme | 0.09 / 0.18 | −%0.9 | −%13.4 |

Yorum: Kontrolcünün ileri beslemesi `assist·tau_bio`; dış iskelet kendi ağırlığını bilmiyor. Ek yükü büyük ölçüde insan ve geri besleme taşıyor, motor enerjisi az değişiyor. Çömelmedeki azalma muhtemelen ek kütlenin yerçekimi momentinin o fazda insan momentiyle ters yönde olmasından kaynaklanıyor; bu açıklama ayrıca doğrulanmadı. Olası iyileştirme: kontrolcüye dış iskeletin kendi yerçekimi kompanzasyonu eklemek.

## Görsellik (10.12.2026; yalnız görünüm)

Karar (kullanıcı): Yalnız görsel katılar değişti; kütle ve atalet blokları aynı kaldı.
- **İnsan** (opaklık 0.35):
  - Uyluk ve baldır: yuvarlak uçlu silindir (eklemlerde küre); pantolon rengi.
  - Pelvis: elipsoit. Gövde: silindir (gömlek rengi). Baş: küre (ten rengi). Kollar: silindir.
  - Ayak: koyu ayakkabı kutusu.
- **Dış iskelet** (opak):
  - Bacağın 9 cm dışında metal çubuklar, eklemlerde turuncu silindir motorlar, mavi manşetler, ayak plakası.
  - Pelviste kemer ve sırt kutusu (batarya/elektronik).
- **Zemin** (yalnız `Exo_Bilateral_M3_CL`, dünyaya sabit): 10 tuğla. Konumlar koşu başında `clSteps` ile veriliyor (`Simscape_Simulation_Manager > floorRows`).
  - Geometri arayüz sahnesiyle aynı (`Exo_Scene('prepare')`, referans kinematikten).
  - Yürüme ve düz zemin: tek zemin plakası. Merdiven: basamaklar.
- Görsel katılar 1 mg nokta kütle; dinamiğe etkisi ihmal edilebilir. Çapraz doğrulama sayıları değişmedi (`test_m3_closed_loop` 11/11, `test_m3_simscape` 4/4).
- Mechanics Explorer görüntüsü batch modunda alınamıyor; görünüm arayüzdeki "Mechanics Explorer" düğmesiyle elle kontrol edilmeli.
