function report = test_m4_scene_lock()
%TEST_M4_SCENE_LOCK  Arayüz 3B sahnesinde kamera ve eksen kilidi (Karar 11.12.2026, kullanıcı). Arayüz AÇMAZ.
%   Beş hareketin her biri için (Motion_Library referans kinematiği, 4 s):
%     1) kareler boyunca eksen sınırları, DataAspectRatio ve kamera (konum, hedef, yukarı vektör, görüş açısı)
%        DEĞİŞMİYOR (her 4. kare, frame + drawnow sonrası; fark tam 0)
%     2) kilitler: limit/oran/kamera modları 'manual', DataAspectRatio [1 1 1], eksen görünmez (çizgi/tick yok)
%     3) kapsama: tüm karelerde pelvis, baş üstü (pelvis + 0.85 x boy/1.75) ve ayak (topuk/parmak) noktaları
%        eksen sınırlarının içinde
%   Görseller: figure + exportgraphics (uifigure yok), 06_Results\20261211_m4\scene_lock_<hareket>.png
%   (ilk / orta / son kare aynı kamerayla). Simülasyon sonucu; dış iskelet ölçüleri varsayımsal.

cfg = setup_project();  root = cfg.Root;
addpath(fullfile(root,'07_GUI'));
outDir = fullfile(root,'06_Results','20261211_m4');  if ~isfolder(outDir), mkdir(outDir); end
D = Human_Parameters(1.75,75);  sc = D.Height/1.75;
mots = {'ML_Yurume','ML_Merdiven_Cikma','ML_Merdiven_Inme','ML_Comelme','ML_One_Egilme'};
props = {'XLim','YLim','ZLim','DataAspectRatio','CameraPosition','CameraTarget','CameraUpVector','CameraViewAngle'};
modes = {'XLimMode','YLimMode','ZLimMode','DataAspectRatioMode','CameraPositionMode','CameraTargetMode', ...
         'CameraUpVectorMode','CameraViewAngleMode'};
checks = {};  status = {};  detail = {};
    function add(n, ok, m), checks{end+1} = n; status{end+1} = pf(ok); detail{end+1} = m; end

for m = 1:numel(mots)
    mot = mots{m};
    t = 0:0.01:4;  q = Motion_Library('sample', mot, t, D);
    F = Exo_Scene('prepare', struct('Time',t(:),'Q',q,'Motion',mot), D);
    f = figure('Visible','off','Position',[0 0 1500 560],'Color','w');
    tl = tiledlayout(f,1,3,'TileSpacing','compact');
    ax = nexttile(tl);  H = Exo_Scene('build', ax, F);  drawnow;
    L0 = state(ax, props);  dmax = 0;  modeOK = true;  ks = 1:4:F.N;
    for k = ks
        Exo_Scene('frame', H, F, k);  drawnow;
        L = state(ax, props);
        for i = 1:numel(props), dmax = max(dmax, max(abs(L.(props{i}) - L0.(props{i})))); end
        modeOK = modeOK && all(cellfun(@(p) strcmp(get(ax,p),'manual'), modes));
    end
    add([mot ': eksen sınırları ve kamera kareler boyunca sabit'], dmax == 0, ...
        sprintf('%d kare, en büyük fark %.3g', numel(ks), dmax));
    add([mot ': limit/oran/kamera modları manual, DataAspectRatio [1 1 1], eksen gizli'], ...
        modeOK && isequal(ax.DataAspectRatio,[1 1 1]) && strcmp(ax.Visible,'off'), ...
        sprintf('DAR %s, Visible %s', mat2str(ax.DataAspectRatio), ax.Visible));
    % kapsama: insanın tüm yolu sınırların içinde
    X = [F.pel(1,:), F.heel(1,:), F.heel(3,:), F.toe(1,:), F.toe(3,:)];
    Z = [F.pel(2,:), F.pel(2,:) + 0.85*sc, F.heel(2,:), F.heel(4,:), F.toe(2,:), F.toe(4,:)];
    xl = ax.XLim;  zl = ax.ZLim;
    ok = all(X >= xl(1) & X <= xl(2)) && all(Z >= zl(1) & Z <= zl(2));
    add([mot ': insanın tüm yolu (pelvis, baş üstü, ayaklar) sınırların içinde'], ok, ...
        sprintf('x [%.2f %.2f] (veri %.2f..%.2f), z [%.2f %.2f] (veri %.2f..%.2f) m', xl, min(X), max(X), zl, min(Z), max(Z)));
    % görsel: ilk / orta / son kare, aynı kamera
    kk = [1 round(F.N/2) F.N];
    Exo_Scene('frame', H, F, kk(1));  title(ax, sprintf('%s  t = %.2f s', mot, F.t(kk(1))), 'Interpreter','none','Visible','on');
    for j = 2:3
        a2 = nexttile(tl);  H2 = Exo_Scene('build', a2, F);  Exo_Scene('frame', H2, F, kk(j));
        title(a2, sprintf('t = %.2f s', F.t(kk(j))), 'Visible','on');
    end
    exportgraphics(f, fullfile(outDir, sprintf('scene_lock_%s.png', regexprep(mot,'^ML_',''))), 'Resolution', 100);
    close(f);
end
report = table(checks', status', detail', 'VariableNames', {'Check','Status','Detail'});
writetable(report, fullfile(outDir, 'scene_lock_checks.csv'));
disp(report);
fprintf('%d/%d kontrol PASS\n', sum(strcmp(status,'PASS')), numel(status));
end

function L = state(ax, props)
L = struct();  for i = 1:numel(props), L.(props{i}) = get(ax, props{i}); end
end
function s = pf(ok), if ok, s = 'PASS'; else, s = 'FAIL'; end, end
