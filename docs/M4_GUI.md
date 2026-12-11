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
| Sahne, merdiven inme | PASS (batma 0 cm; 10.12 iniş kinematiği düzeltmesinden sonra) |
| Sahne, çömelme ve öne eğilme | PASS |
| Arayüz, yürüme / PID (Simscape, 3 s) | PASS: RMSE 0.77°, E 238 J, insan RMS 20.7 N·m |
| Arayüz, merdiven çıkma / MPC | PASS: RMSE 0.65°, E 263 J, insan RMS 17.8 N·m |

Ölçüt: sahnede batma ≤ 3 cm ve duruşta temas; arayüzde kararlı koşu, RMSE ≤ 2° ve metriklerin dolu olması.

**Merdiven inme (çözüldü, 10.12.2026):** Önceki sürümde batma 6.5 cm idi; kaynak M2 iniş kinematiğiydi. Kinematik düzeltildi (`docs/M2_Motion_Library.md`). Sahnede ayrıca basamak yüksekliği, en derin nokta tam temas edecek kadar ayarlanıyor.

Çıktılar: `06_Results/20261210_m4/scene_*.png`, `app_1.png`, `app_2.png`, `M4_checks_*.csv`.

Not: Bilek tork sınırı 80 N·m'ye çıkarıldı (`docs/Exo_Design_Requirements.md` §2).

**Test notu (10.12.2026, kullanıcı kararı):** `test_m4_gui(true)` (gizli uifigure + Simscape) batch modunda "unresponsive graphics client / Graphics timeout" ile takılabiliyor. Bu yüzden toplu koşularda çalıştırılmıyor; arayüz elle test ediliyor. Gerekirse yalnız sahne testi (`test_m4_gui(false)`) çalıştırılabilir; o uifigure açmıyor.

**Görünüm (10.12.2026):** Simscape ile aynı. İnsan segmentlerinin uçları yuvarlak (eklemlerde küre). Dış iskelet çubukları, motorları ve manşetleri bacak çerçevesinde doğru yanal konumda; önceki sürümde `y0` iki kez ekleniyordu ve manşetler bacağın yanında çiziliyordu.

**Merdiven basamakları (10.12.2026, Karar):** Basamaklar `Exo_Scene('prepare')` içinde Motion_Library **referans** ayak temas noktalarından üretiliyor:
- Duruş = destek > 0.5.
- Kaba konum, duruştaki ayak orta noktalarının dairesel ortalamasından.
- Sonra kenar ofseti (0.5 cm adım) ve yükseklik (2.5 mm adım) taranıyor. Duruşta batma ≤ 1 cm ve salınımda çakışma ≤ 1 mm olanlar içinde duruş boşluğu en küçük olan seçiliyor.
- Simscape zemini (`floorRows`) aynı geometriyi kullanıyor.
- Kamera alt sınırı artık ayağa göre; inişte öndeki alt basamaklar görünüyor.
- Test (arayüz açmaz): `test_stairs_geometry`, 10/10 PASS. Yan görünüm PNG'leri `06_Results/20261210_m4/stairs_*.png`.

**Düzeltmeler (10.12.2026 akşamı):**
- **Tork/güç grafiği (`07_GUI/Exo_Plot.m`):** Yürümede grafik y 0–1 ve yalnız dikey çizgilerle görünüyordu.
  - Veri doğruydu: dört kontrolcüde de 6x401, NaN yok, −80…41 N·m. Hata canlı uifigure'da oluşuyor ve batch'te yeniden üretilemedi.
  - Çizim ayrı fonksiyona taşındı. Her çizimde eksen sıfırlanıyor (limit modları, görünüm 2B, lejant), veri yönü 6xN'e getiriliyor, y sınırları veriden açıkça ayarlanıyor; veri yoksa eksende uyarı yazıyor.
  - Test: önceden bozulmuş eksende (3B görünüm, y 0–1 elle, dikey çizgiler) dört seçenek doğru çiziliyor: `06_Results/20261210_m4/plot_panel_walking.png`.
- **Mechanics Explorer:** açılış görünümü kodu (`meSideView`) 11.12.2026'da kaldırıldı; aşağıdaki "Mechanics Explorer görünümü (elle)" bölümüne bakın.
- **Başlık:** 3B görünüm başlığı eksenin içinden üstteki ayrı bir etiket satırına taşındı; eksen araç çubuğuyla çakışmıyor.

## Mechanics Explorer görünümü (elle, 11.12.2026)

ME görseli (`build_exo_bilateral`, `Simscape_Simulation_Manager/floorRows`, `Human_Mesh_STL`), 11.12.2026 son durum:
- Zemin ve basamaklar opak (opaklık 1), 1.2 m derinlikte. Kısa süre denenen 0.3 opaklık ve 0.7 m genişlik geri alındı (kullanıcı).
- Merdivende 24 tuğla. Basamaklar insanın tüm ayak yolunu kapsıyor, her iki uçta 2 basamak fazlası var. Kullanılmayan tuğlalar görünmez.
- Görsel solid'ler (insan STL'leri, zemin, dış iskelet görselleri) InertiaType 'Custom': 1e-6 kg, atalet 1e-12. 'PointMass' eklemlerin yanında gri ağırlık simgesi çiziyordu.
- İnsan STL segmentleri eklemde her iki yana ~2.5 cm örtüşüyor (manifest sürüm 4).
  - Büyük bükülmede (ör. diz 70°, kalça 40°) dizin önünde ve kalçanın arkasında küçük kama biçimli açıklıklar kalabilir: rijit segment sınırı.
  - Kontrol görseli: `06_Results/20261211_m4/stl_overlap.png`.
- Bu ayarlar ME'de elle doğrulanmalı (batch'te açılmıyor).

Açılış görünümü koddan ayarlanmıyor:
- Önceki `meSideView` belgelenmemiş iç fonksiyonları (`simmechanics.sli.internal.explorer.setView/fitView`) kullanıyordu.
- 11.12'de masaüstü modunda denendi. Simülasyondan sonra 90 s beklendi; Explorer bu sürede açılmadı ve her çağrı "Multibody Explorer is not open" hatası verdi.
- R2026b `sm_lib`'de Camera Frame bloğu yok; kameralar yalnız Explorer'ın Camera Manager'ından tanımlanıyor.
- Bu yüzden kod kaldırıldı (30 dk sınırı, Karar kullanıcı).

Elle ayar (arayüzde "Mechanics Explorer" düğmesinden sonra, Explorer penceresinde):
1. Araç çubuğunda **View → Standard Views → Front**: yan görünüm (model x-y sagital düzlemde, yerçekimi −y).
2. Yandan-üstten görünüm için sol tuşla sürükleyerek kamerayı yaklaşık 20–30° yukarı döndürün. Ya da **Isometric** seçip yatayda döndürün.
3. **Fit to View** (araç çubuğu): insan ve zemin ekrana sığar; insanı ortalamak için orta tuşla kaydırın, tekerlekle yakınlaştırın.
4. İsteğe bağlı: **Camera Manager → New Camera** ile bu görünümü kaydedin. Kamerayı dünyaya (World) bağlarsanız sabit kalır, pelvise bağlarsanız insanı izler. Kamera Explorer yapılandırmasında saklanır. Model koşuda betikle yeniden kurulduğu için kalıcı olmayabilir.

Not: Otomatik oturumlarda Explorer hiç açılmadı. Arayüzdeki "Mechanics Explorer" düğmesinin pencereyi açtığı elle doğrulanmalı.

## Arayüz 3B sahnesi: başlangıç görünümü ve serbest bakış (11.12.2026)

Karar (kullanıcı): başlangıç kamera açısı sabit; fareyle döndürme, yakınlaştırma ve kaydırma her zaman serbest.
- Kamera ve eksen sınırları yalnız `Exo_Scene('build')` (her simülasyonun animasyon başı) ve `Exo_Scene('reset')` ile ayarlanıyor. `reset`, başlık satırındaki **"Görünümü sıfırla"** düğmesine bağlı.
- `frame` kamera ve sınır özelliklerine dokunmuyor; kullanıcının bakışı oynatma sırasında korunuyor.
- Fare etkileşimi (`Exo_Scene/setupInteraction`, her `build` sonunda kuruluyor):
  - Sürükleme döndürür, tekerlek yakınlaştırır (`ax.Interactions = [rotateInteraction zoomInteraction]`).
  - Kaydırma araç çubuğundaki **pan** düğmesiyle yapılıyor. rotate ile pan aynı Interactions dizisinde olamıyor (MATLAB: "Conflicting interactions found"; ikisi de sürükleme).
  - Eksen araç çubuğunda rotate, pan, zoomin, zoomout ve restoreview var. **restoreview** "Görünümü sıfırla" ile aynı başlangıç bakışına dönüyor; çift tıklama da aynı bakışa döner (`InteractionOptions.Restored*`).
  - Oynatma sırasında fare basılıyken (`WindowButtonDown/Up`) kare güncellemesi duraklıyor, sürükleme kesilmiyor. Kare güncellemesi yalnız sahne nesnelerini değiştiriyor: hgtransform matrisleri, deri köşeleri, koşu bandı çizgileri.
  - Fare davranışı otomatik test edilemiyor; elle doğrulanmalı.
- Önceden merdivende kamera pelvisi izliyor, sınırlar her karede değişiyordu: basamaklar ayağın altından kayıyor, görünen aralık 1.5–2.4 m arasında oynuyordu.
- Başlangıç sınırları geniş: x ve z'de insanın tüm yolu (pelvis, baş üstü, ayaklar) + 0.5 m; koşu bandında bandın tamamı; y ±1 m. DataAspectRatio [1 1 1].
- Görünüm: ızgara ve eksen kutusu açık, tick etiketleri gizli.
- Tüm patch/surface/line nesnelerinde Clipping `off`: kaydırınca ya da döndürünce nesneler kaybolmuyor.
- Test: `test_m4_scene_lock` 40/40 (5 hareket). Etkileşimlerin ve araç çubuğu düğmelerinin tanımlı olduğu ve restoreview'in başlangıca döndüğü de kontrol ediliyor. Diğer kontroller:
  - kare güncellemesi kamera/sınırları değiştirmiyor;
  - kullanıcı bakışı oynatmada korunuyor;
  - sıfırlama başlangıca dönüyor;
  - ızgara/kutu/tick ayarları doğru, Clipping kapalı, sınırlar yeterince geniş.
  - Görseller: `06_Results/20261211_m4/scene_lock_*.png`.
