# M2 — Motion_Library: beş hareket için tek arayüz

Durum: 10.12.2026, ilk sürüm. Tüm sonuçlar **simülasyon sonucudur** (SIL; fiziksel HIL yok).

## Arayüz

```matlab
[q,dq,tau_bio,info] = Motion_Library('sample', ad, t, D)   % D = Human_Parameters(...), isteğe bağlı
Motion_Library('list')                                     % hareketler, periyotlar, kaynaklar
```

- Hareket adları: `Yurume`, `Merdiven_Cikma`, `Merdiven_Inme`, `Comelme`, `One_Egilme`. Türkçe karakterli ya da boşluklu yazılabilir.
- Simülasyonda `ML_` önekiyle çağrılır (`Simulation_Manager(D,'ML_Comelme',...)`). Eski analitik hareketler değişmedi.
- Çıkış sırası `[Hip_R; Knee_R; Ankle_R; Hip_L; Knee_L; Ankle_L]`, birimler rad, rad/s ve N·m.
- `tau_bio` işareti: pozitif değer eklem açısını artıran yöndedir (kalça ve diz için +fleksiyon, bilek için +dorsifleksiyon).
- Sağ ve sol bacak ayrı hesaplanır. Yürüme ve merdivende sol bacak yarım çevrim geridedir; çömelme ve eğilme simetriktir.
- `info` şunları içerir:
  - periyot
  - kalça merkezi yolu `[x; z]`
  - pelvis ve gövde öne eğimi
  - destek payı (sağ/sol)
  - bileğe göre basınç merkezi (CoP)
  - kaynaklar

## Yöntem

| Hareket | Kinematik | tau_bio |
|---|---|---|
| Yürüme | OpenSim gait2354 subject01 IK (`OpenSim_Reference_Loader`) | OpenSim Inverse Dynamics, kütleye ölçekli |
| Merdiven çıkma/inme | **Kalibre edilmiş profil** (aşağıda): `legacy/Human_exoskeleton_hil.m` geometrik ters kinematiğinin (`stairAngles`, `ik2`) dalga biçimi, tepe açılar literatüre kalibre; basamak 17 × 29 cm | **Kalibre edilmiş profil**: `Sagittal_Inverse_Dynamics` dalga biçimi, tepe momentler literatüre ölçekli |
| Çömelme | Kalça, diz ve gövde eğimi en alt noktada Endo 2020'den alındı. Bilek açısı, kütle merkezi ayakta duruştaki konumunda kalacak şekilde **statik dengeden** çözüldü. Ayaklar düz. | `Sagittal_Inverse_Dynamics` (iki ayak eşit yük) |
| Öne eğilme | Dizler düz (stoop). Pelvis ve lomber açılar Tafazzol 2014'ten alındı. Uyluk açısı **statik dengeden** çözüldü. | `Sagittal_Inverse_Dynamics` (iki ayak eşit yük) |

Bütün sinyaller periyot boyunca Fourier serisine oturtulur. Böylece hareket periyodik olur ve `dq` ile `ddq` analitik türevlerden elde edilir. Harmonik sayıları: merdiven 20, çömelme 6, eğilme 8.

### Gövde modeli (`OpenSim_Body_Model.m`)

Gövde parametreleri `opensim-models/Pipelines/Gait2354_Simbody/OutputReference/subject01_simbody.osim` dosyasından okunur. Bu, OpenSim Inverse Dynamics'in kullandığı ölçeklenmiş modeldir (72.6 kg).

- Kütle, kütle merkezi, Izz ve eklem konumları doğrudan dosyadan okunur; elle sayı girilmez.
- Ayak, talus, calcn ve toes cisimlerinin birleşiminden oluşan tek bir rijit cisim olarak alınır.
- Profile ölçekleme izotropiktir (varsayım): uzunluk için `s = (ThighR + ShankR)/(Lt + Ls)`, kütle için `D.Mass/72.6`, atalet için kütle oranı × s².
- Modelin dayandığı kaynaklar (model açıklamasından): Delp ve ark. 1990, Anderson ve Pandy 1999/2001, Yamaguchi ve Zajac 1989.

### Ters dinamik (`Sagittal_Inverse_Dynamics.m`)

2B Newton–Euler: pelvis ve gövdeden oluşan HAT ile iki bacak (uyluk, baldır, ayak).

- Salınımdaki bacak ayaktan yukarı doğru çözülür; yer tepkisi sıfır kabul edilir.
- HAT'ın kalçada gerektirdiği kuvvet ve moment, destekteki bacaklara destek payı oranında paylaştırılır. Her bacak sonra yukarıdan aşağı çözülür.
- Yer tepkisi ve CoP bu hesabın **sonucudur**, girdi değildir. CoP'nin ayak içinde kalması fiziksel tutarlılık kontrolü olarak kullanılır.
- Doğrulama modu: ölçülen yer tepkisi ve CoP verilirse klasik aşağıdan yukarı ID yapılır.

## Literatür değerleri (kaynaklı)

| Kaynak | Değer | Kullanım |
|---|---|---|
| Endo Y, Miura M, Sakamoto M. *J Phys Ther Sci* 2020;32:391. DOI 10.1589/jpts.32.391 (Tablo 1, sağ taraf, 9 sağlıklı erkek, derin çömelme, kollar yukarıda, 2B analiz) | kalça 124.6 ± 13.6°, diz 125.2 ± 24.8°, bilek dorsifleksiyonu 25.9 ± 5.1°, gövde öne eğimi 33.2 ± 8.3° | Çömelme en alt nokta girdisi (kalça, diz, gövde); bilek yalnız karşılaştırma |
| Hemmerich A ve ark. *J Orthop Res* 2006;24:770–781. DOI 10.1002/jor.20114 | topuklar yerde çömelmede kalça en fazla 95 ± 27°; topuklar havada diz en fazla 157 ± 6° | Bağlam (kullanılmadı) |
| Tafazzol A ve ark. *Clin Biomech* 2014;29:7–13. DOI 10.1016/j.clinbiomech.2013.10.021 | istemli en fazla öne eğilmede göğüs kafesi 121°, pelvis 53.0 ± 5.2°, lomber 60.2 ± 8.6° | Öne eğilme girdisi (pelvis, lomber) |
| Esola MA ve ark. *Spine* 1996;21:71–78. DOI 10.1097/00007632-199601010-00017 | toplam öne eğilme 111°: lomber 41.6°, kalça 69.4° | Öne eğilmede kalça karşılaştırması |
| Riener R, Rabuffetti M, Frigo C. *Gait Posture* 2002;15:32–44. DOI 10.1016/S0966-6362(01)00162-X; değerler derlemeden: *Appl Bionics Biomech* 2020, DOI 10.1155/2020/7451683, Tablo 7–8 | 17.0 × 29.0 cm basamakta diz en fazla 95° (çıkış) ve 93° (iniş); diz momenti tepeleri 1.093 N·m/kg (çıkış, E) ve 1.345 N·m/kg (iniş, G) | Merdiven geometrisi ve karşılaştırma |
| Protopapadaki A ve ark. *Clin Biomech* 2007;22:203–210. DOI 10.1016/j.clinbiomech.2006.09.010 | 18 × 28.5 cm basamak; çıkışta kalça açısı inişe göre +28.1°, diz +3.4°; kalça momenti +0.25, diz momenti +0.17 N·m/kg | Merdiven kalibrasyonu (tepe değerler Böhme 2022'den) |
| Böhme M ve ark. *Wearable Technologies* 2022;3:e5. DOI 10.1017/wtc.2022.1, Ek Tablo A1 (çıkış) ve A2 (iniş) | Riener 2002 ve Protopapadaki 2007 dahil çalışmaların kalça, diz ve bilek tepe açı ve momentleri (aşağıdaki tablo) | Merdiven kalibrasyon hedefleri |

Özetler Europe PMC REST API'den alındı (PMID 16514664, 24246115, 9122766, 17126461, 11809579). Derleme tablosu ve Endo 2020 tablosu Europe PMC'deki açık erişimli tam metinden alındı.

**Varsayımsal değerler (kaynağı yok):**
- Periyotlar: merdiven 1.4 s, çömelme ve eğilme 3 s. Legacy demonun `HP.Tdef` değerlerinden alındı.
- Merdivende legacy sabitleri: basma oranı 0.6, gövde eğimi 8° (çıkış) ve 4° (iniş), ayak eğimi eğrileri, kalça salınımı.
- Tüm eklemlerin aynı zamanlamayla doğrusal ölçeklenmesi (eşzamanlılık).
- Çift destekte yük aktarımı (smoothstep).

## Doğrulama (`test_motion_library.m`)

| Kontrol | Sonuç |
|---|---|
| Ters dinamik, ölçülen yer tepkisiyle (aşağıdan yukarı), OpenSim ID'ye karşı (yürüme) | **PASS**: r ≥ 0.966, RMSE ≤ %6.7 tepe-tepe |
| Ters dinamik, yük paylaşımıyla (yukarıdan aşağı), OpenSim ID'ye karşı (yürüme) | Bilgi: r 0.23–0.88, RMSE %20–35. Dinamik yürümede kaba bir yaklaşım; yürümede OpenSim ID kullanılıyor. |
| Çömelme: bilek açısı dengeden 32.5°; Endo 2020'de 25.9 ± 5.1° | Bilgi: Endo'dan 1.3 standart sapma uzakta |
| Çömelme: denge çözümü ve CoP ayak içinde | **PASS** |
| Öne eğilme: kalça açısı dengeden 71.7°; Esola 1996'da 69.4° | Bilgi: bağımsız karşılaştırmada iyi uyum |
| Öne eğilme: CoP ayak içinde | **PASS** |
| Merdiven (kalibre): tepe açılar hedef ±2° (çıkış [67.5 94.5 25.2 11.5], iniş [41.5 93.0 30.0 19.3]) | **PASS** |
| Merdiven (kalibre): tepe momentler hedef ±max(0.05 N·m/kg, %5) (çıkış [0.48 0.54 0.86 1.26], iniş [0.56 0.065 0.875 1.12]) | **PASS** |
| Merdiven: CoP ayak içinde | Uygulanmaz (ölçeklenmiş tau dinamik olarak tutarlı değil) |
| Merdiven diz ekstansör momenti, bağımsız karşılaştırma (derleme Tablo 8, Riener 17 × 29 cm: 1.093 / 1.345 N·m/kg) | Bilgi: 0.86 / 0.86. Hedef iki çalışmanın ortalaması, Protopapadaki değerleri düşük (0.58 / 0.40) |

## Bilinen sorunlar ve sonraki adım

1. **Merdiven: kalibre edilmiş profil kullanılıyor.**
   - Ham legacy eğrileri dinamik olarak tutarsızdı: kütle merkezi ayak dışına çıkıyor, diz momenti literatürün 2–3 katı, bilek dorsifleksiyonu en fazla 69°.
   - 10.12.2026'dan itibaren tepe değerler literatüre kalibre ediliyor; ayrıntılar aşağıda.
   - Profil literatür **tepe değerlerine** uyar, ama zamanlama ve dalga biçimi ölçülmüş değildir. Dinamik tutarlılık (CoP) garanti edilmez.
   - Reznick 2021 kullanılmadı (kullanıcı kararı); bu veri merdivende yalnız kinematik içeriyor.
2. **Dış iskelet açı limitleri (çözüldü).**
   - İlk sürümdeki limitler (kalça −35…65°) çömelmenin %48.6'sını, eğilmenin %23.1'ini kırpıyordu. Kapalı çevrim çömelmede (PID) insan RMS torku 205 N·m'ye çıkıyordu.
   - Yeni aralık kalça −30…130°, diz 0…140°, bilek ±35° (`docs/Exo_Design_Requirements.md`).
   - Yeni aralıkla kapalı çevrim çömelme: RMSE 0.08°, insan RMS torku 15.4 N·m, limite takılma yok.
   - Kalibrasyondan sonra merdiven de limitlerin içinde (%0).
3. **Yukarıdan aşağı ters dinamik** dinamik hareketlerde (yürüme, merdiven) yaklaşık kalıyor. Hatanın kaynağı HAT ivmesi tahmini ve çift destekte moment paylaşımı. Statik ve simetrik hareketlerde (çömelme, eğilme) neredeyse kesin.

## Kalibre edilmiş profil (merdiven çıkma ve inme)

**Tanım.** Dalga biçimi (zamanlama, eğri şekli) legacy geometrik ters kinematikten ve 2B ters dinamikten gelir. Tepe değerler literatüre eşlenir. Profil ölçülmüş bir zaman serisi **değildir**; tez metninde "kalibre edilmiş profil" olarak anılmalıdır.

**Hedefler.** Riener 2002 ve Protopapadaki 2007 tepe değerlerinin ortalaması; yalnız biri değer veriyorsa o değer. Kaynak: Böhme ve ark. 2022, Ek Tablo A1 ve A2.

| | Kalça F (°) | Diz F (°) | Bilek PF (°) | Bilek DF (°) | Kalça F (N·m/kg) | Kalça E (N·m/kg) | Diz E (N·m/kg) | Bilek PF (N·m/kg) |
|---|---|---|---|---|---|---|---|---|
| Çıkış, Riener | 70 | 95 | 20 | 12 | 0.20 | 0.54 | 1.14 | 1.26 |
| Çıkış, Protopapadaki | 65 | 94 | 31 | 11 | 0.76 | – | 0.58 | – |
| **Çıkış hedefi** | **67.5** | **94.5** | **25.5** | **11.5** | **0.48** | **0.54** | **0.86** | **1.26** |
| İniş, Riener | 43 | 95 | 20 | 18 | 0.60 | 0.00 | 1.35 | 1.12 |
| İniş, Protopapadaki | 40 | 91 | 40 | 21 | 0.52 | 0.13 | 0.40 | – |
| **İniş hedefi** | **41.5** | **93** | **30** | **19.5** | **0.56** | **0.065** | **0.875** | **1.12** |

**Yöntem** (`Motion_Library.m`: `calibrateStairAngles`, `calibrateStairMoments`):

1. **Açılar.** Doğrusal eşleme kullanılır; dalga biçimi korunur.
   - Kalça ve diz: minimum korunur, maksimum hedefe getirilir (kaynakta yalnız fleksiyon tepesi var).
   - Bilek: minimum −PF'ye, maksimum +DF'ye eşlenir.
   - Eşleme sağ bacaktan türetilir ve iki bacağa birden uygulanır.
   - Segment açıları kalibre açılardan yeniden kurulur. Böylece ters dinamik ve Simscape kinematiği tutarlı kalır. Kalça yolu legacy'den değişmeden gelir.
2. **Momentler.** Kalibre kinematikle 2B ters dinamik hesaplanır, sonuç ölçeklenir. Hedef N·m/kg × D.Mass'tir.
   - Kalça: pozitif (fleksiyon) ve negatif (ekstansiyon) kısımlar ayrı katsayılarla ölçeklenir.
   - Diz: ekstansiyon tepesine göre tek katsayı.
   - Bilek: plantar fleksiyon tepesine göre tek katsayı.
   - Fourier uyumu (20 harmonik) dar tepeleri yumuşattığı için ölçekleme, uyumlanmış sinyal üzerinde 8 kez tekrarlanır.
3. **Ham değerler** (kalibrasyon öncesi, bilgi için):
   - Çıkış: açı [65.7 103.2 −2.5 69.1]°, moment [1.51 1.56 3.02 1.45] N·m/kg.
   - İniş: açı [36.7 83.4 9.3 60.2]°, moment [2.31 2.20 2.54 1.33] N·m/kg.

**Sınırlar.**
- Ölçeklenmiş `tau_bio` dinamik olarak tutarlı değildir; CoP ve yer tepkisi bu profilden yorumlanmamalı (`info.CoPrel` = NaN).
- Kaynağı olmayan taraflar aynı katsayıyla ölçeklenir: diz fleksiyon ve bilek dorsifleksiyon momentleri.
- İki çalışmanın diz momentleri çok farklı: Riener 1.14 ve 1.35, Protopapadaki 0.58 ve 0.40 N·m/kg. Ortalama bu belirsizliği gizler.
- Derleme tablosundaki Riener 17 × 29 cm değerleri (1.093 / 1.345) Böhme tablosuyla küçük farklar gösteriyor (1.14 / 1.35).

**Kapalı çevrim** (PID, sağlıklı, %60 destek, 4 s, simülasyon sonucu):
- Çıkış: RMSE 0.30°, dış iskelet enerjisi 361.5 J, insan RMS torku 16.3 N·m.
- İniş: RMSE 0.08°, dış iskelet enerjisi 165.4 J, insan RMS torku 12.3 N·m.
- Gerilim aşımı yok.

## Merdiven inişi: duruşta düz ayak ve salınım yolu (10.12.2026)

**Karar (kullanıcı):** Duruş ortasında bilek açısı "ayak basamağa düz" koşulundan hesaplanır; burun önde basış yalnız ilk temasta kalır. Kalibrasyon testleri geçmeye devam etmelidir.

- `flattenStance`: Her bacağın kendi fazında bir pencere (%4–14 arası yükselir, %42–54 arası iner; duruş %0–60) ayak segment açısını `bf → 0` yapıyor. İlk temasta burun önde basış ve itme fazı, kalibre profilde kalıyor.
- **Uzlaşma:** Tam düz ayak bu kalça/diz kinematiğinde bilek dorsifleksiyonunu 47.6°'ye çıkarıyordu (hedef 19.5°). Bu yüzden düz ayak açısı DF hedefinde sınırlanıyor (`bf = bs + min(−bs, DF_hedef)`). Baldır çok öne eğikken topuk hafifçe kalkıyor.
- **Salınım yolu (`stairLeg`, yalnız iniş):** Ayak artık önce basamak kenarını aşıyor, sonra iniyor (iniş `u ≈ 0.45`'te başlıyor). Önceki sürümde ayak ileri gitmeden alçalıyor ve basamak burnunun içinden geçiyordu.
- **Sonuç:**
  - Tepe açılar [41.5 93 30.2 19.6]°, hedef [41.5 93 30 19.5]°; momentler hedefte. `test_motion_library` 22/22.
  - Sağ bilekte açı limiti dışında kalma %20 → %0.
  - Animasyonda ayak–basamak batması 6.5 cm → 0 cm (`test_m4_gui` 5/5).
- Yedek: `_backup/20261210/asama12_inis/`.

## Merdiven bilek dorsifleksiyon momenti (10.12.2026)

**Karar (kullanıcı):** Merdivendeki bilek DF (pozitif) momenti hata sayıldı. Önceki kalibrasyon yalnız PF tepesini hedefliyordu; DF yönü 2B ters dinamikten ölçeklenmeden geliyordu: çıkışta 150 N·m (2.0 N·m/kg), inişte 72 N·m (0.96 N·m/kg).

- **Hedef, ölçülmüş yürüme verisinden:** OpenSim gait2354 subject01 Inverse Dynamics, kütleye ölçekli. Sağ ve sol bilek DF tepe momentlerinin ortalaması alınıyor: sağ 0.17, sol 0.29 N·m/kg (75 kg için 12.4 ve 21.7 N·m) → **0.227 N·m/kg** (75 kg'da 17 N·m).
- Merdiven literatüründen (Böhme 2022 tablosu / Riener 2002) DF momenti için kaynaklı bir değer elimizde yok. Yürüme değeri, ölçülmüş verideki en yakın karşılık olarak kullanılıyor ve bu bir varsayım.
- `calibrateStairMoments`: Bilekte PF (negatif) ve DF (pozitif) kısımlar ayrı katsayılarla ölçekleniyor (`kA`, `kD`). Hedef her model kurulumunda OpenSim verisinden hesaplanıyor (`cal.mAnkleDF`).
- Karar: Kural hem çıkış hem iniş için uygulanıyor; inişteki DF momenti de kalibre edilmemişti.
- Sonuç: DF tepesi iki harekette de 0.227 N·m/kg. Diğer moment ve açı hedefleri değişmedi. `test_motion_library` 24/24 (yeni kontrol: DF tepe = hedef ± max(0.05, %5)).
- Yedek: `_backup/20261210/asama17_bilekDF/`.

## Merdiven inişi: ayak–basamak teması (10.12.2026)

**Sorun:** Legacy ters kinematik bileği duruş boyunca sabit tutuyor. İnişte DF 19.5° ile sınırlı "düz ayak" duruşun ikinci yarısında bilek etrafında dönüyor ve parmak basamağa 7 cm batıyordu; arayüzde ayağın bir kısmı basamağın içinde kalıp "kopuk" görünüyordu. Temasta da parmak (−21°) basamağa 3.7 cm batıyordu.

**Düzeltme (`liftContact`, yalnız inişte; Karar):**
- Basamak yüzeyi sağ ayağın en düz duruş anından tanımlanıyor: üst = taban, ön kenar = parmak ucu + 1 cm, ölçü 17x29 cm.
- Taban yüzeyin altına indiği her örnekte bilek gerektiği kadar yukarı alınıyor. Duruş sonunda bu topuk kalkışı (ayak parmak ucu etrafında döner), temasta ise parmakla basıştan sonra topuğun inmesi demek.
- İki bacağın aynı anda ihtiyaç duyduğu kısım (çift destek) pelvisin yükselmesiyle karşılanıyor. Pelvis payı ±150 örnek, bilek kaldırması ±40 örnek pencereyle yumuşatılıyor; dar pencerede ham ID momentleri sıçrıyordu (diz 15.6 N·m/kg).
- Bilek açısı (a = bf − bs) değişmiyor; uyluk/baldır açıları ters kinematikle yeniden çözülüyor.
- Temas düzeltmesi ile açı kalibrasyonu 6 tur dönüşümlü uygulanıyor; son adım kalibrasyon, bu yüzden tepe açılar hedefte.

**Sonuç (175 cm, 75 kg):**
- Tepe açılar [kalçaF dizF bilekPF bilekDF]: [41.5 93.0 30.4 19.7]°, hedef [41.5 93 30 19.5].
- Momentler hedefte. Ham moment tepeleri düzeltme öncesiyle aynı düzeyde: [0.78 0.63 1.95 0.79 2.20] N·m/kg.
- Pelvis çift destekte en fazla 14 cm daha yüksek. Legacy yolu inişte çömelmiş (alçak) bir duruş veriyordu.
- Sahne geometrisi (`test_stairs_geometry`): duruşta batma 0.4 cm, salınımda çakışma 0, duruş boşluğu medyanı 0.1 cm.
- Uyarı: Bu değişiklik inişin `tau_bio`'sunu değiştirdi. M5 iniş sonuçları yeniden üretildi (`docs/M5_Results.md`).

## Merdiven çıkışı: düz ayakla duruş (10–11.12.2026)

**Önceki durum:** Duruşta ayak ~36° parmak aşağı eğikti; topuk alt basamağın üstünde kalıyordu. Neden: legacy pelvis yolu alçak, duruşta baldır 27–35° öne eğik; literatür DF hedefi (11.5°) ile düz ayak mümkün değildi.

**Karar (kullanıcı):** Basış ön-orta ayakla; duruşun büyük kısmında taban basamağa paralel; topuk yalnız itme fazında kalkar.

**Düzeltme (yalnız çıkışta, inişle aynı çerçeve):**
- `flattenStance` (DF ≤ 11.5° ile düz ayak) ve `liftContact` (batma yok) artık çıkışta da uygulanıyor.
- `shankUpright`: düz ayak penceresinde baldır öne eğimi DF sınırına çekiliyor. Bilek basamakta sabit, kalça yüksekliği korunuyor; pelvis geriye kayıyor (kalça bileğin üstünde, gerçek merdiven çıkışındaki gibi). İki bacak ters kinematikle yeniden çözülüyor.
- Duruşta bilek, kalibrasyonsuz legacy bilek yoluna (A0, basamakta sabit) sabitleniyor. İlk denemede kalibrasyon her turda duruş bileğini ~2 cm kaydırıyordu; birikince parmak basamak kenarını geçiyor ve bilek bir tam basamak kaldırılıyordu (batma 5.9 cm).
- Tur sırası: sabitleme → temas → kalibrasyon → düz ayak, 6 tur. Son adım kalibrasyon olduğu için tepe açılar hedefte.

**Sonuç (175 cm, 75 kg):**
- Tepe açılar [kalçaF dizF bilekPF bilekDF]: [67.3 94.6 25.5 11.7]°, hedef [67.5 94.5 25.5 11.5].
- Momentler hedefte ([0.48 0.54 0.86 1.26] N·m/kg; DF 0.227).
- Sahne geometrisi: duruşta batma 0.00 cm, salınımda çakışma 0, duruş boşluğu medyanı 1.0 cm; ayak duruşta 0° (düz).
- Simscape çapraz doğrulama (`test_m3_closed_loop` 11/11): ΔE +0.2%, RMSE 0.07/0.04°.
- Uyarı: Bu değişiklik çıkışın `tau_bio`'sunu değiştirdi. M5 çıkış sonuçları yeniden üretilmeli.
- Yedekler: `_backup/20261210/asama22_cikis/` (değişiklik öncesi), `_backup/20261210/asama22_cikis_wip/` (hatalı ilk deneme).
