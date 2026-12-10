# Harici veri kaynakları ve lisanslar

## Reznick ve ark. 2021: Lower-limb Kinematics and Kinetics During Continuously Varying Human Locomotion

- **Makale:** E. Reznick, K. Embry, R. Neuman, E. Bolívar, N. Fey, R. D. Gregg, "Lower-limb kinematics and kinetics during continuously varying human locomotion", *Scientific Data*, 2021.
- **Veri:** figshare koleksiyonu 5175254, DOI [10.6084/m9.figshare.c.5175254.v1](https://doi.org/10.6084/m9.figshare.c.5175254.v1).
- **Lisans:** figshare kayıtlarında tüm öğeler **CC0** (kamu malı) olarak işaretli; README, Normalized, Streaming ve Example Script için ayrı ayrı kontrol edildi (10.12.2026, figshare API). CC0 atıf zorunluluğu getirmez; bilimsel uygulama gereği yine de atıf yapılır.
- **Yerel konum:** `data/external/Reznick2021/`. Klasör `.gitignore` ile repoya alınmıyor.

| Dosya | Boyut | Durum |
|---|---|---|
| `R01_Dataset_README.pdf` (figshare 28998039) | 1.3 MB | İndirildi |
| `exampleUseScript.m` (figshare 28998135) | 2.5 kB | İndirildi; `exampleUseScript.m.txt` adıyla kaydedildi, böylece MATLAB yolunda çalışmaz |
| `Normalized.mat` (figshare 28998063) | 1533 MB | **İndirilmedi** (kullanıcı kararı 10.12.2026; merdiven için kalibre edilmiş profil kullanılıyor) |
| `Streaming.mat` (figshare 28998048) | 2195 MB | İndirilmedi |

**İçerik (README'den):**
- 10 sağlıklı katılımcı.
- Merdiven eğimleri ve basamak ölçüleri (yükseklik × derinlik):

  | Eğim | Basamak |
  |---|---|
  | 20° | 97 × 315 mm |
  | 25° | 120 × 305 mm |
  | 30° | 146 × 295 mm |
  | 35° | 162 × 285 mm |

- Merdivende `Normalized.(AB##).Stair.(s#|w2s|s2w|a#|b#).(i##|in##)`; `s3` en periyodik adım.
- **Merdiven için yalnız marker, eklem açısı ve olay verisi var.** README'de `jointMoments`, `jointForces`, `jointPowers` ve `forceplates` için "Not available for stairs or sit-to-stand" yazıyor. Merdiven tau_bio'su bu veriden **alınamaz**.
- Veri ayrı merdiven dosyaları halinde değil; tüm görevler tek bir `Normalized.mat` (1.53 GB) içinde.

## OpenSim örnek modelleri (opensim-models)

- **Yerel konum:** `C:\Users\W11\Documents\opensim-models-master`.
- **Kullanılanlar:** `Pipelines/Gait2354_Simbody` dosyaları (`subject01_walk1_ik.mot`, `inverse_dynamics.sto`, `subject01_walk1_grf.mot`, `subject01_simbody.osim`).
- **Model kaynakları** (model `<credits>` ve `<publications>` alanlarından): Delp ve ark. 1990, Anderson ve Pandy 1999/2001, Yamaguchi ve Zajac 1989; geliştirenler Thelen, Seth, Anderson, Delp.
- **Lisans:** yerel kopyada LICENSE dosyası yok. Lisans, opensim-models deposunun kendisinden doğrulanmalı.

## Literatür değerleri

Literatür değerleri ve kaynakları için bkz. `docs/M2_Motion_Library.md`. Özetler Europe PMC REST API'den alındı.

## MakeHuman insan modeli (`data/human_male_175/`)

- **Kaynak:** MakeHuman 1.2 (makehumancommunity.org) ile kullanıcı tarafından üretildi ve Collada olarak dışa aktarıldı (10.12.2026): `exports.dae` (Y_UP, metre), dokular `textures/`.
- **İçerik:** temel mesh (8712 köşe), `male_casualsuit04` kıyafet, `shoes02` ayakkabı, `short01` saç, `highpolyeyes` gözler, `eyebrow009` kaş; "Default no toes" iskeleti (137 eklem); altı mesh'in hepsinde deri ağırlıkları.
- **Lisans:** **CC0**. MakeHuman'ın ürettiği modeller (temel mesh, hedefler ve sistem varlıkları dahil) CC0 lisanslıdır; çıktı serbestçe kullanılabilir, atıf zorunlu değildir.
- **Kullanım:** yalnız görsel. `Human_Mesh_Import` ile ayrıştırılır (önbellek `human_mesh_cache.mat`, yaklaşık 20 bin üçgene indirilmiş). Simülasyondaki kütle ve atalet değerleri bu mesh'ten **alınmaz** (OpenSim/Human_Parameters, varsayımsal).
