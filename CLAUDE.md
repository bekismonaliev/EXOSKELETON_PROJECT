# CLAUDE.md — EXOSKELETON_PROJECT (Claude Code proje talimatları)

Bu dosyayı her oturumun başında oku. Kod yazmadan önce "Bilinen durum" ve "Kurallar" bölümlerine uy.

## Proje
- **Başlık:** Dış İskelet Kontrol Algoritmaları için Sanal Simülasyon Platformu ve Enerji Optimizasyonu
- **Kök:** `C:\Users\W11\Documents\EXOSKELETON_PROJECT` (TEK ana proje budur)
- **Amaç:** Çift alt ekstremite (6 eklem) dış iskeletinde PID, Empedans, MPC ve Hibrit (kalça MPC + diz/bilek PID) kontrolcülerini aynı senaryoda karşılaştırmak; RMSE, insan eforu ve motor enerjisine göre en uygununu seçmek.
- **Ortam:** Windows 11, MATLAB R2026b Update 1 (26.2.0.3433840), Simulink + Simscape + Simscape Multibody kurulu. OpenSim 4.6: `C:\Users\W11\Documents\OpenSim 4.6`. OpenSim örnek modelleri: `C:\Users\W11\Documents\opensim-models-master` (Models, Pipelines, Tutorials).
- **Fiziksel HIL YOK.** Şu an yazılım içi (SIL) sayısal simülasyon ve Simscape prototipi var. Sonuçları her zaman "simülasyon sonucu" diye adlandır.

## TEZ HEDEFİ (kullanıcı onayı 10.12.2026) — tüm işler buna hizmet eder
Bitirme tezi; "şirket düzeyi" değil, ÇALIŞAN bir model yeterli. Teslim edilecek:
1. **Simscape Multibody 3B model (ZORUNLU):** Dış iskelet YALNIZCA pelvis + sağ bacak + sol bacak (kalça, diz, ayak bileği; 6 aktüatörlü revolute eklem). İnsan modeli görsel/yük olarak eşlik eder.
2. **Arayüz (ZORUNLU):** `legacy/Human_exoskeleton_hil.m` demosuna benzer düzen (sol panel: vücut ölçüleri, hareket, yardım oranı, kontrolcü; sağ: 3B görünüm, tork grafiği, ölçü tablosu, metrikler), ama gerçekçi veri ve daha gerçekçi görüntüyle.
3. **Beş hareket:** 1 Yürüme, 2 Merdiven çıkma, 3 Merdiven inme, 4 Çömelme, 5 Öne eğilme. Yürüme = OpenSim gait2354. Diğerleri için gerçekçi kinematik + literatür tepe değerleriyle karşılaştırma.
4. **Kontrolcü karşılaştırması ve enerji:** PID, Empedans, MPC, Hibrit; RMSE, insan eforu, enerji.
Fiziksel HIL tez kapsamı DIŞINDA; "sanal test platformu / SIL" diye adlandır.

**Karar kuralı:** Kullanıcı, Claude'un önerdiği seçenekleri onaylanmış sayıyor. Açık bir seçim gerekiyorsa önerilen (ilk) seçeneği uygula, kararı CHANGELOG'a "Karar:" satırıyla yaz ve devam et. YALNIZCA geri alınamaz işler (silme, .slx üzerine yazma, V3/legacy/00_Original_Source değişikliği) için dur ve sor.

**Onaylanan kararlar (10.12):** insan modeli üç mod (`none` varsayılan → önce `offline`, sonra `closed_loop`); V3 insan parametreleri "varsayımsal" etiketiyle + Kh/Dh ×0.5/×1/×2 hassasiyet taraması; `tau_exo = sat(tc + assist·tau_bio)` (geri besleme assist ile ölçeklenmez; assist=0 için `exoOn=false`); J ağırlıkları sonraya; limitte hız sıfırlama; enerji alt adımda trapz.

**Gerçekçilik düzeltmesi (öncelikli):** Motor modelinde DİŞLİ ORANI yok. Kt=0.25 N·m/A ile 100 N·m eklem torku 400 A ve onlarca kW bakır kaybı demek; demo arayüzü bu yüzden "41175 J/çevrim, 37 kW, 100 Wh bataryada 0.0 saat" gösteriyor. Eklem torku = N·η_g·motor torku olacak şekilde dişli oranı ekle (varsayımsal N≈100, η_g≈0.85–0.9; motor tarafı tork/hız ile akım/gerilim). Hem `Motor_Model.m` hem arayüz enerji hesabına uygula; değerleri "varsayımsal" etiketle.

**Kilometre taşları:**
- M1: closed_loop insan modeli + efor metrikleri + dişli oranlı motor modeli.
- M2: `Motion_Library` — 5 hareket için tek arayüz (`[q,dq,tau_bio] = f(t)`), sağ/sol ayrı, adım periyodu ve pelvis yolu dahil. Yürüme OpenSim; merdiven/çömelme/eğilme için legacy demodaki geometrik ters kinematik + literatür aralıklarıyla doğrulama (kaynakları belgede listele, uydurma sayı yok).
- M3: Simscape bilateral model — `Full_Exoskeleton_3D_Bilateral.slx`'i incele (sol taraf, bağlantılar), YENİ adla kaydet; parametreleri `Human_Parameters` + OpenSim kütleleriyle besle; eklemlere tork girişi + konum/hız sensörü; pelvis hareketi referanstan kinematik olarak sürülür (temas dinamiği yerine yük olarak tau_bio); kontrolcüler Simulink'te MATLAB Function bloğuyla; `sim()` sonucu sayısal çekirdekle çapraz doğrulama.
- M4: Arayüz (`07_GUI`) — demo düzeni; hareket/kontrolcü/yardım seçimi; Simscape'i çalıştırıp sonuçları göster; 3B görünüm (Mechanics Explorer + arayüz içi animasyon); tork/enerji/RMSE/efor paneli.
- M5: Kontrolcü karşılaştırması, destek taraması, PSO/GA ile enerji optimizasyonu, tez grafikleri.

## TAKVİM (KESİN, 10.12.2026) — kapsam buna göre kısılır
- **17 Aralık 2026: FİNAL SUNUM.** Arayüz 5 hareketi Simscape ile çalıştırıyor olmalı.
- **Kapsam kararı (11.12.2026, kullanıcı): sunum içeriği kullanıcıda** (video, ekran kaydı, slayt, sunum/tez grafikleri, metin). Claude yalnız projeyi tamamlar: kod, model, arayüz, hesap sonuçları. Video üretme.
- **28 Aralık 2026: basılı tez teslimi.**
- Mevcut MATLAB lisansı 14 Aralık'ta bitiyor; kullanıcı sonrasında başka lisansla devam edecek. 14 Aralık'tan önce TÜM sonuçlar dosyaya yazılmış olmalı.

Günlük plan:
- 10 Ara: M3 kapanış (dış iskelet kütleleri, en fazla 1 alt adım) → M4 arayüz iskeleti.
- 11–12 Ara: M4 arayüz: 5 hareket, kontrolcü/yardım/senaryo seçimi, animasyon (koşu bandı), metrik paneli. 12 Ara akşamı ÖZELLİK DONDURMA.
- 13 Ara: M5 sonuçları: 4 kontrolcü × 5 hareket × 2 senaryo (%60); destek taraması (0–100 %, en uygun destek oranı = enerji optimizasyonu sonucu). PSO/GA yalnızca vakit kalırsa (tek kontrolcü kazancı, kısa bütçe).
- 14 Ara: `docs/` güncel; hesap sonuçları (CSV) dosyada. Lisans bitmeden her şey commit. Sunum içeriği kullanıcıda.
- 15–16 Ara: yalnızca hata düzeltme. Yeni özellik YOK. (Sunum hazırlığı kullanıcıda.)
- 18–27 Ara: tez metni; kod değişikliği yalnızca hata için.
Kapsam dışı (zaman yoksa): STL/gerçek kemik geometrisi, temas dinamiği, kapsamlı PSO/GA, fiziksel HIL.

## M4-görsel planı (Karar 10.12.2026, kullanıcı: Plan A — MakeHuman CC0 mesh + iskelete bağlama)
Girdi: kullanıcı MakeHuman 1.2'den Collada dışa aktarır → `data/human_mesh/*.dae` ("Default no toes" iskeleti, birim metre, "feet on ground"). Lisans: MakeHuman çıktısı CC0 → `docs/Data_Sources.md`'ye yaz.
Mesh gelmeden (10.12 akşamı): merdiven basamakları Motion_Library ayak temas noktalarından (duruşta batma ≤ 1 cm, salınımda ayak–kenar çakışması yok, inişte basamaklar yürüme yönünde aşağı; arayüz açmayan geometri testi); yürüme tork grafiği hatası; Mechanics Explorer açılışta yan görünüm + Fit; arayüz başlığı araç çubuğuyla çakışmasın; M5'in tamamı yeni merdiven DF kalibrasyonuyla sırayla yeniden.
Mesh gelince (11.12):
1. Collada'yı MATLAB'da ayrıştır: mesh, kıyafetler, iskelet, deri ağırlıkları (skin weights).
2. ~20k üçgene indir (`reducepatch` vb.).
3. MakeHuman kemiklerini simülasyon eklemlerine eşle (pelvis, uyluk, baldır, ayak; gövde, kollar yalnız görsel).
4. Segment uzunluklarını `Human_Parameters`/`OpenSim_Body_Model`'e göre ölçekle.
5. `Exo_Scene`'de linear blend skinning ile ≥ 20 fps oynat; kol salınımı ve gövde eğimi yalnız görsel.
6. Dış iskelet manşetlerini mesh kesitine göre deriye temas edecek şekilde yerleştir.
7. Simscape için mesh'i baskın kemiğe göre segment STL'lerine böl (File Solid); kütle ve atalet DEĞİŞMEZ, çapraz doğrulama aynı kalmalı.
8. Doğrulama: `figure` + `exportgraphics` ile görüntü üret ve görüntülere bak (uifigure/`test_m4_gui(true)` batch'te KULLANILMAZ).

## AÇIK İŞLER (kullanıcı, 11.12.2026)
- YAPILDI (11.12.2026): Arayüzde hareket listesinde ve 3B sahne başlığında "Yürüme (OpenSim gait2354)" yerine yalnız "Yürüme" yazsın (07_GUI/Exo_Platform_App.m motNames ve başlık metni). Yalnız görünen metin; iç hareket anahtarları, testler ve hesaplar değişmesin. Veri kaynağı docs/ ve tezde belirtilmeye devam eder.

## MATLAB'ı çalıştırma
```bat
matlab -sd "C:\Users\W11\Documents\EXOSKELETON_PROJECT" -batch "setup_project; validate_project; run_smoke_tests"
```
- Her batch çağrısı yeni bir MATLAB oturumudur; önce `setup_project` çalışmalı (yolları ekler, `project_config.mat` yazar).
- Uzun işler için çıktıyı dosyaya al: `... -batch "diary('06_Results/log_<tarih>.txt'); ...; diary off"`.
- Hata ayıklarken `checkcode('dosya.m')` kullan.

## Ana akış (çalışan çekirdek)
`setup_project` → `Motion_Generator` (analitik referans, rad) → `Controller_Manager` (PID/IMPEDANCE/MPC) veya `Hybrid_Controller_Manager` → `Simulation_Manager` / `Hybrid_Simulation_Manager` (indirgenmiş 6 eklemli plant: `ddq=(tau-0.7*dq)./J`, yerçekimi YOK) → `Energy_Calculation` + `Motor_Model` → `Results_Manager`.
- Eklem sırası: `[Hip_R; Knee_R; Ankle_R; Hip_L; Knee_L; Ankle_L]`, birim rad, rad/s, N·m, J.
- GUI: `run_project` → `07_GUI/Main_App.m`. Eski 3B demo: `legacy/Human_exoskeleton_hil.m`, `run_exoskeleton` → `+exo` paketi.

## Bilinen durum ve sorunlar (10 Aralık 2026 karşılaştırması)
1. `06_Results/All_Controller_Comparison.csv` (19 Kas 03:45), `PID_Controller.m` iyileştirmesinden (19 Kas 04:11) ÖNCE üretildi → PID ve HYBRID satırları eski PID'ye ait. `Energy_Optimization_Results_Updated.csv` yeni PID ile. Dört kontrolcü karşılaştırması yeniden koşulmalı.
2. `smoke_tests.csv` 14 Kasım'dan; güncel kodla yeniden koşulmalı.
3. Şu dosyalar V3 sürümünden kopyalanmış ve ana çekirdekle UYUMSUZ (farklı imza: `Simulation_Manager(P,opts)`, `R.metrics`, `PSO_Optimization(fun,lb,ub,opt)`): `05_Simulation/Leg_Dynamics.m`, `04_Energy_Optimization/Optimization_Problem.m`, `02_Exoskeleton_Model/Collision_Configuration.m`, `02_Exoskeleton_Model/Joint_Configuration.m`, `06_Results/Performance_Analysis.m`. Çağırma; entegre etmeden önce kullanıcıya sor. Referans V3 kodu: `C:\Users\W11\Documents\EXOSKELETON_PROJECT_V3\EXOSKELETON_PROJECT` (salt okunur kaynak olarak kullan).
4. `05_Simulation/Joint_Parameters.m` bir KLASÖR olarak duruyor (dosya değil) — kullanıcıya sor.
5. Enerji: `sum(P)*dt` (trapz değil) ve gerçek `V*I` değil (verim + bakır kaybı modeli). Hedef tanım E = ∫V·I dt.
6. İnsan eforu metriği ana çekirdekte YOK. Skor J tanımı yalnız `Optimization_Problem.m` içinde (E/Eref + RMSE/Rref + cezalar), çalışmıyor.
7. `Gait2354_JointData.mat` (3 Ara): 0–4 s, ~337 Hz, alanlar `time, hip_angle, knee_angle, ankle_angle` (derece). Değer aralıkları çok dar (kalça −12…−9.5°, diz 75…79°, bilek −61…−59°) → YÜRÜYÜŞ VERİSİ DEĞİL; büyük olasılıkla kontrolsüz ileri simülasyonda çöken model. Referans olarak KULLANMA.
8. Simscape: `Full_Exoskeleton_3D_Bilateral.slx` (209 KB) yedeğinden 56 KB büyük → sol taraf blokları muhtemelen kaydedilmiş; `find_system`/`PortConnectivity` ile doğrula. En son değişen model `Full_Exoskeleton_3D.slx` (3 Ara 02:34) ve `Full_Exoskeleton_3D_Gait2354_Backup.slx`; içerikleri belgelenmedi.
9. `docs/` klasörü yok; oluşturulacak.

## OpenSim 4.6 entegrasyon planı (uygunluk: EVET, çevrimdışı veri kaynağı olarak)
Uygun kullanım:
- **Referans kinematik:** gait2354 yürüyüş IK çıktısı (`*_ik.mot`) → `Motion_Generator` yerine/yanında `OpenSim_Reference_Loader.m`. `.mot/.sto` düz metindir; OpenSim API gerekmeden okunabilir (başlık `endheader` satırıyla biter, açılar derece). Kolonlar: `hip_flexion_r, knee_angle_r, ankle_angle_r, hip_flexion_l, knee_angle_l, ankle_angle_l`. İşaret uyumu: OpenSim'de `knee_angle` fleksiyonda NEGATİF; projede diz +fleksiyon → dönüştür ve belgele.
- **Biyolojik eklem momentleri:** aynı denemenin Inverse Dynamics çıktısı (`*_moment` kolonları, N·m) → insan eforu: `tau_insan = tau_bio − tau_exo`, efor metrikleri: RMS(tau_insan), ∫|tau_insan·dq| dt. Skor: `J = w1·E/Eref + w2·RMSE/RMSEref + w3·Efor/Eforref` (ağırlıkları kullanıcıyla netleştir).
- **Segment parametreleri:** ölçeklenmiş modelden kütle/atalet → `Human_Parameters` doğrulaması.
Uygun DEĞİL (şimdilik): OpenSim ileri dinamiğini her kontrol adımında MATLAB döngüsünde çağırmak (yavaş, karmaşık); kas tabanlı CMC.

Kaynak dosyalar (10.12.2026'da bulundu, `C:\Users\W11\Documents\opensim-models-master\Pipelines\Gait2354_Simbody`):
- `OutputReference\subject01_walk1_ik.mot` — 73 satır, 0.4–1.6 s, 60 Hz, derece.
- `OutputReference\ResultsInverseDynamics\inverse_dynamics.sto` — aynı zaman, N·m.
- `subject01_walk1_grf.mot` — sağ ayak = `ground_force_vy`; sağ topuk teması 0.6183 s ve 1.8533 s → adım periyodu 1.235 s.
- Denek kütlesi 72.6 kg (`subject01_Setup_Scale.xml`); ölçeklenmiş modelde uyluk 8.98 kg, baldır 3.58 kg.

Adımlar:
1. YAPILDI (10.12, test BEKLİYOR): `05_Simulation/OpenSim_Reference_Loader.m` — `.mot/.sto` düz metin okuma, işaret dönüşümü, adım periyodunda Fourier uyumu (açı 8, moment 10 harmonik), t=0 sağ topuk teması, analitik dq. `Motion_Generator` hareket adı `'OpenSim_Gait2354'` (veya `'OpenSim Yürüme'`) ile bu yükleyiciyi çağırır; eski analitik hareketler değişmedi. Yedek: `_backup/20261210/05_Simulation/Motion_Generator.m`.
2. TEST: `matlab -sd "C:\Users\W11\Documents\EXOSKELETON_PROJECT" -batch "test_opensim_reference"`. Beklenen: tüm kontroller PASS; çıktılar `06_Results\OpenSim_*_<zaman>.csv/.png`. Hata olursa düzelt, beklenen sayıları (Python kopyasından) değiştirme; fark varsa kullanıcıya bildir.
   Bilinen not: OpenSim dizi en fazla ~3.2° hiperekstansiyona gidiyor; `Simulation_Manager` diz açısını 0°'de kırptığı için bu küçük bir RMSE katkısı yapar (beklenen, hata değil).
3. OpenSim MATLAB API şu an GEREKMİYOR. Gerekirse: `dir /s /b "C:\Users\W11\Documents\OpenSim 4.6\configureOpenSim.m"` ile betiği bul, MATLAB'da bir kez çalıştır, MATLAB'ı yeniden başlat, `import org.opensim.modeling.*; Model()` ile test et.
4. `04_Energy_Optimization/Human_Effort.m` ve skor J (ağırlıklar kullanıcıdan bekleniyor). `[q,dq,tau_bio] = OpenSim_Reference_Loader('sample',t,0,kütle)`; `tau_insan = tau_bio − tau_exo`.
5. Tüm kontrolcüleri (PID, IMPEDANCE, MPC, HYBRID) OpenSim referansıyla, aynı süre/destek değerleriyle yeniden koş; sonuçları `06_Results/<tarih>_opensim/` altına yaz.

## Graphify notu
- graphifyy 0.9.129 kurulu. 0.9.9 sürüm notuna göre MATLAB `.m` dosyaları artık Objective-C olarak yanlış ayrıştırılmıyor ama MATLAB için AST çıkarıcı da yok; `.m` dosyaları "extractor yok" uyarısıyla listelenir. Önce `graphify . --code-only` ile dene ve uyarıyı kontrol et.
- PowerShell'de `/graphify .` değil `graphify .` yaz.
- `.m` grafiği boş çıkarsa: çağrı ilişkilerini bu dosyadaki "Ana akış" ve `grep -rn "Controller_Manager\|Simulation_Manager"` ile çıkar; graphify'ı yalnızca dokümanlar (`docs/`, `README.md`) için kullan.

## Kurallar
- Mevcut bir dosyayı değiştirmeden önce `_backup/<YYYYMMDD>/<aynı alt klasör>/` altına kopyala (MATLAB yoluna girmez; `_bak.m` dosyalarını proje klasörlerine koyma, fonksiyon adı gölgelenir). `.slx` dosyalarını asla doğrudan üzerine yazma; `save_system(model, yeni_ad)` ile yeni adla kaydet.
- Silme yapma; gereksiz dosyaları `_to_delete/` altına taşı ve kullanıcıya bildir.
- `EXOSKELETON_PROJECT_V3` ve `00_Original_Source`, `legacy` klasörlerini değiştirme (salt okunur referans).
- Bilinmeyen bir ayarı tahminle değiştirme; mevcut değeri yaz, kullanıcıya sor.
- Kazanç, motor ve antropometri değerleri varsayımsaldır; rapor/grafiklerde bunu belirt.
- Her değişiklikten sonra: `checkcode`, `run_smoke_tests`, ilgili karşılaştırma; sonucu `CHANGELOG.md`'ye tarihli satırla ekle.
- **Simscape/MATLAB işlerini ASLA paralel çalıştırma** (10.12.2026, kullanıcı): her zaman sırayla ve tek MATLAB oturumunda, ön planda. İki oturum aynı modeli (`Exo_Bilateral_M3_CL`) aynı anda kurunca 16 GB RAM'de bilgisayar çöküyor; paralel M5-A/M5-B koşusu bu yüzden sonuçsuz kaldı.
- Kullanıcıyla Türkçe konuş.
