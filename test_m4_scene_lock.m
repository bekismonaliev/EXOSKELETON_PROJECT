function report = test_m4_scene_lock()
%TEST_M4_SCENE_LOCK  Arayüz 3B sahnesi: başlangıç görünümü + serbest bakış (Karar 11.12.2026, kullanıcı). Arayüz AÇMAZ.
%   Beş hareketin her biri için (Motion_Library referans kinematiği, 4 s):
%     1) kare güncellemesi (frame) eksen sınırlarını, DataAspectRatio'yu ve kamerayı (konum, hedef, yukarı
%        vektör, görüş açısı) DEĞİŞTİRMİYOR (her 4. kare, frame + drawnow; fark tam 0)
%     2) kullanıcı bakışı korunuyor: kamera döndürülüp (camorbit), yakınlaştırılıp (camzoom), kaydırılıp (campan)
%        sınırlar değiştirildikten sonra kareler oynatılınca kullanıcının değerleri aynen kalıyor
%     3) Exo_Scene('reset') başlangıç görünümüne tam olarak dönüyor ("Görünümü sıfırla")
%     4) görünüm: ızgara ve eksen kutusu açık, eksen görünür, tick etiketleri gizli, DataAspectRatio [1 1 1]
%     5) tüm patch/surface/line nesnelerinde Clipping 'off'
%     6) başlangıç sınırları: y en az ±1 m; x ve z'de insanın tüm yolu (pelvis, baş üstü, ayaklar) + 0.5 m pay
%   Görseller: figure + exportgraphics (uifigure yok), 06_Results\20261211_m4\scene_lock_<hareket>.png
%   (ilk / orta / son kare, başlangıç görünümü). Simülasyon sonucu; dış iskelet ölçüleri varsayımsal.

cfg = setup_project();  root = cfg.Root;
addpath(fullfile(root,'07_GUI'));
outDir = fullfile(root,'06_Results','20261211_m4');  if ~isfolder(outDir), mkdir(outDir); end
D = Human_Parameters(1.75,75);  sc = D.Height/1.75;
mots = {'ML_Yurume','ML_Merdiven_Cikma','ML_Merdiven_Inme','ML_Comelme','ML_One_Egilme'};
props = {'XLim','YLim','ZLim','DataAspectRatio','CameraPosition','CameraTarget','CameraUpVector','CameraViewAngle'};
checks = {};  status = {};  detail = {};
    function add(n, ok, m), checks{end+1} = n; status{end+1} = pf(ok); detail{end+1} = m; end

for m = 1:numel(mots)
    mot = mots{m};
    t = 0:0.01:4;  q = Motion_Library('sample', mot, t, D);
    F = Exo_Scene('prepare', struct('Time',t(:),'Q',q,'Motion',mot), D);
    f = figure('Visible','off','Position',[0 0 1500 560],'Color','w');
    tl = tiledlayout(f,1,3,'TileSpacing','compact');
    ax = nexttile(tl);  H = Exo_Scene('build', ax, F);  drawnow;
    ks = 1:4:F.N;
    % 1) frame kamera/sınırlara dokunmuyor
    L0 = state(ax, props);
    d1 = playDiff(H, F, ax, ks, L0, props);
    add([mot ': kare güncellemesi kamera/sınırları değiştirmiyor'], d1 == 0, sprintf('%d kare, en büyük fark %.3g', numel(ks), d1));
    % 2) kullanıcı bakışı korunuyor
    camorbit(ax, 35, -10);  camzoom(ax, 1.6);  campan(ax, 3, 2);  set(ax,'XLim',ax.XLim + 0.3);  drawnow;
    Lu = state(ax, props);
    d2 = playDiff(H, F, ax, ks, Lu, props);
    moved = max(abs(Lu.CameraPosition - L0.CameraPosition)) > 0.1;
    add([mot ': kullanıcının döndürme/yakınlaştırma/kaydırma bakışı oynatmada korunuyor'], d2 == 0 && moved, ...
        sprintf('kullanıcı kamerayı %.2f m oynattı; oynatma sonrası fark %.3g', max(abs(Lu.CameraPosition - L0.CameraPosition)), d2));
    % 3) sıfırlama
    Exo_Scene('reset', H);  drawnow;  Lr = state(ax, props);  d3 = 0;
    for i = 1:numel(props), d3 = max(d3, max(abs(Lr.(props{i}) - L0.(props{i})))); end
    add([mot ': "Görünümü sıfırla" başlangıç görünümüne dönüyor'], d3 < 1e-9, sprintf('fark %.3g', d3));
    % 3b) etkileşimler ve araç çubuğu (fare testi elle; burada tanımlı oldukları test edilir)
    ic = arrayfun(@class, ax.Interactions, 'UniformOutput', false);
    okI = any(contains(ic,'RotateInteraction')) && any(contains(ic,'ZoomInteraction'));
    tags = {};  if ~isempty(ax.Toolbar), tags = get(ax.Toolbar.Children,'Tag'); end
    need = {'rotate','pan','zoomin','zoomout','restoreview'};
    okT = all(ismember(need, tags)) && strcmp(ax.Toolbar.Visible,'on');
    add([mot ': etkileşimler (döndürme, tekerlek yakınlaştırma) ve araç çubuğu (rotate, pan, zoomin, zoomout, restoreview)'], ...
        okI && okT, sprintf('Interactions: %s | araç çubuğu: %s', strjoin(regexprep(ic,'.*\.',''),', '), strjoin(tags(:)',', ')));
    camorbit(ax, -50, 15);  camzoom(ax, 0.5);  drawnow;
    rb = findobj(ax.Toolbar.Children,'Tag','restoreview');  rb.ButtonPushedFcn(rb, []);  drawnow;
    Lb = state(ax, props);  d4 = 0;
    for i = 1:numel(props), d4 = max(d4, max(abs(Lb.(props{i}) - L0.(props{i})))); end
    io = ax.InteractionOptions;
    okR = d4 < 1e-9 && isequal(io.RestoredXLimits, L0.XLim) && isequal(io.RestoredZLimits, L0.ZLim);
    add([mot ': araç çubuğu restoreview = "Görünümü sıfırla" (aynı başlangıç bakışı)'], okR, sprintf('fark %.3g', d4));
    % 4) görünüm
    ok4 = strcmp(ax.XGrid,'on') && strcmp(ax.YGrid,'on') && strcmp(ax.ZGrid,'on') && strcmp(ax.Box,'on') && ...
        strcmp(ax.Visible,'on') && isempty(ax.XTickLabel) && isempty(ax.YTickLabel) && isempty(ax.ZTickLabel) && ...
        isequal(ax.DataAspectRatio,[1 1 1]);
    add([mot ': ızgara + kutu açık, tick etiketleri gizli, DataAspectRatio [1 1 1]'], ok4, ...
        sprintf('grid %s, box %s, DAR %s', ax.XGrid, ax.Box, mat2str(ax.DataAspectRatio)));
    % 5) Clipping kapalı
    hh = findall(ax,'Type','patch','-or','Type','surface','-or','Type','line');
    nOn = sum(strcmp(get(hh,'Clipping'),'on'));
    add([mot ': tüm patch/surface/line nesnelerinde Clipping off'], nOn == 0 && numel(hh) > 0, ...
        sprintf('%d nesne, Clipping on: %d', numel(hh), nOn));
    % 6) başlangıç sınırları geniş
    X = [F.pel(1,:), F.heel(1,:), F.heel(3,:), F.toe(1,:), F.toe(3,:)];
    Z = [F.pel(2,:), F.pel(2,:) + 0.85*sc, F.heel(2,:), F.heel(4,:), F.toe(2,:), F.toe(4,:)];
    xl = L0.XLim;  yl = L0.YLim;  zl = L0.ZLim;  tol = 1e-9;
    ok6 = yl(1) <= -1 + tol && yl(2) >= 1 - tol && xl(1) <= min(X) - 0.5 + tol && xl(2) >= max(X) + 0.5 - tol && ...
        zl(1) <= min(Z) - 0.5 + tol && zl(2) >= max(Z) + 0.5 - tol;
    add([mot ': başlangıç sınırları y >= ±1 m, x/z = yol + 0.5 m'], ok6, ...
        sprintf('x [%.2f %.2f] (veri %.2f..%.2f), y [%.1f %.1f], z [%.2f %.2f] (veri %.2f..%.2f) m', ...
        xl, min(X), max(X), yl, zl, min(Z), max(Z)));
    % görsel: ilk / orta / son kare, başlangıç görünümü
    kk = [1 round(F.N/2) F.N];
    Exo_Scene('frame', H, F, kk(1));  title(ax, sprintf('%s  t = %.2f s', mot, F.t(kk(1))), 'Interpreter','none');
    for j = 2:3
        a2 = nexttile(tl);  H2 = Exo_Scene('build', a2, F);  Exo_Scene('frame', H2, F, kk(j));
        title(a2, sprintf('t = %.2f s', F.t(kk(j))));
    end
    exportgraphics(f, fullfile(outDir, sprintf('scene_lock_%s.png', regexprep(mot,'^ML_',''))), 'Resolution', 100);
    close(f);
end
report = table(checks', status', detail', 'VariableNames', {'Check','Status','Detail'});
writetable(report, fullfile(outDir, 'scene_lock_checks.csv'));
disp(report);
fprintf('%d/%d kontrol PASS\n', sum(strcmp(status,'PASS')), numel(status));
end

function d = playDiff(H, F, ax, ks, Lref, props)
% Kareleri oynatır; kamera/sınırların Lref'ten en büyük sapması
d = 0;
for k = ks
    Exo_Scene('frame', H, F, k);  drawnow;
    L = state(ax, props);
    for i = 1:numel(props), d = max(d, max(abs(L.(props{i}) - Lref.(props{i})))); end
end
end
function L = state(ax, props)
L = struct();  for i = 1:numel(props), L.(props{i}) = get(ax, props{i}); end
end
function s = pf(ok), if ok, s = 'PASS'; else, s = 'FAIL'; end, end
