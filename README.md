# Dış İskelet Sanal Test Platformu — geliştirme paketi

## Çalıştırma
1. Bu klasörü MATLAB'ın yazma izni olan bir konuma çıkarın. `C:\Program Files` altında çalışmak Windows izinleri nedeniyle önerilmez.
2. MATLAB Current Folder'ı bu klasör yapısının köküne alın.
3. `setup_project` çalıştırın.
4. `run_project` çalıştırın.

Batch örneği:
```matlab
R = run_project('Motion','Yürüme','Controller','PID','Height',1.75,'Mass',75);
```

Otomatik test:
```matlab
cfg = setup_project();
T = Test_Manager(cfg);
```

## Kaynak dosya hakkında
Orijinal `Human_exoskeleton_hil.m` dosyası `legacy/` altında değiştirilmeden korunur. Orijinal arayüzdeki çizimler grafik nesneleridir; bunlar Simscape Multibody fiziksel katı cisimleri değildir.

## Model kapsamı ve önemli sınırlamalar
Bu teslimdeki çalıştırılabilir çekirdek, altı eklemli indirgenmiş mertebeli sayısal sanal test modelidir. PID, empedans ve MPC kontrol hesapları uygulanır; elektriksel güç ve enerji varsayımsal DC motor parametreleriyle tahmin edilir. İnsan kas-iskelet sistemi, zemin reaksiyonları, çift taraflı temas, yumuşak doku, gerçek çarpışma geometrisi ve tam çok-cisimli dinamikler henüz doğrulanmış değildir.

Bu nedenle bu sürüm gerçek Simscape Multibody/HIL doğrulaması olarak sunulmamalıdır. HIL donanımı yoktur. Bu paket SIL/indirgenmiş mertebeli sanal test prototipidir.

## MPC ve optimizasyon notu
MPC fonksiyonu toolbox bağımsız sonlu ufuklu doğrusal-kuadratik öngörülü kontrol yaklaşımıdır; MATLAB MPC Toolbox nesnesi değildir. GA fonksiyonu toolbox gerektirmeyen evrimsel arama, PSO ise temel parçacık sürüsü uygulamasıdır. Bunlar optimizasyon yöntemlerinin temel algoritmik uygulamalarıdır; güvenlik sertifikalı/üretim kodu değildir.

## Antropometri
Başlangıç segment oranları dosyada belgelenen Winter-tipi yaklaşık oranlardan alınmıştır. Kişiye özel ölçüm, cinsiyete özgü kapsamlı regresyon veya klinik doğrulama değildir. Sağ/sol uzunluklar fonksiyon parametreleriyle ayrı ayrı verilebilir.

## Simscape Multibody entegrasyonu
Orijinal `.slx` dosyaları bu paketin içine otomatik olarak dönüştürülmez veya değiştirilmez. MATLAB/Simscape Multibody'nin yerel blok portları ve sürüm davranışı bu çalışma ortamında çalıştırılamadığından, gerçek altı Revolute Joint içeren bir fiziksel modelin başarıyla üretildiği iddia edilmemektedir. Bu entegrasyon MATLAB R2026b üzerinde ayrıca kurulup doğrulanmalıdır.
