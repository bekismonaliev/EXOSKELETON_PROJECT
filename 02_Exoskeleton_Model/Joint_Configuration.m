function J = Joint_Configuration(P)
%JOINT_CONFIGURATION  Eklem limitleri, tork sınırları ve eksenler (tek kaynak).
%   J = Joint_Configuration(P)
%   Eklem sırası: 1 Kalça, 2 Diz, 3 Ayak bileği. Sağ bacak = P.leg(1), sol = P.leg(2).
%   İşaret kuralı: kalça + = fleksiyon, diz + = fleksiyon, ayak bileği + = dorsifleksiyon.
%   Koordinat: x ileri, y sol, z yukarı. Hareket sagittal (x-z) düzlemindedir.
%   NOT: Mevcut Joint_Parameters.m içeriği görülemediği için bu dosya onun yerini
%   alır; çelişen değerler varsa bu dosya esas alınmalıdır.
J.names   = {'Kalça','Diz','Ayak bileği'};
J.limDeg  = [-20 120; 0 140; -35 25];     % [deg] [min max] anatomik hareket sınırı
J.limMargin = 1;                          % [deg] referans için güvenlik payı
J.qdMax   = [6 14 10];                    % [rad/s] açısal hız sınırı
J.tauMax  = [70 70 40];                   % [N·m] aktüatör tepe tork sınırı (VARSAYIM)
J.visc    = P.neuro.visc;                 % [N·m·s/rad] pasif viskozite
J.limK    = 2000;                         % [N·m/rad] eklem sınırı yay sertliği
J.limD    = 20;                           % [N·m·s/rad] eklem sınırı sönümü
J.tauLag  = 0.005;                        % [s] aktüatör tork döngüsü zaman sabiti
J.axisSagittal = [0 1 0];                 % dönme ekseni (+y); Simscape aşaması için
J.exoAnkleActuated = true;                % TASARIM KARARI: mevcut kodda bilek pasifti
end
