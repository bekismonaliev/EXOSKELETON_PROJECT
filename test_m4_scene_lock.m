function report = test_m4_scene_lock()
%TEST_M4_SCENE_LOCK  Arayüz 3B sahnesi: sabit eksen sınırları, varsayılan kamera/fare davranışı (Karar 11.12.2026,
%   kullanıcı: 62f958b'deki kamera/fare davranışı). Arayüz AÇMAZ; fare testi elle (kullanıcı).
%   Beş hareketin her biri için (Motion_Library referans kinematiği, 4 s):
%     1) kare güncellemesi (frame) eksen sınırlarını ve bakış açısını (view) DEĞİŞTİRMİYOR (her 4. kare; fark 0)
%     2) kamera modları auto (CameraPosition/Target/UpVector/ViewAngle hiçbir yerde set edilmiyor)
%     3) kullanıcı bakışı korunuyor: view ve sınırlar değiştirildikten sonra oynatma bunları aynen bırakıyor
%     4) Exo_Scene('reset') ("Görünümü sıfırla") başlangıç view'ına ve XLim/YLim/ZLim'e dönüyor; kamera modları auto
%     5) görünüm: ızgara açık, tick etiketleri gizli, DataAspectRatio [1 1 1] (axis equal)
%     6) tüm patch/surface/line nesnelerinde Clipping 'off'
%     7) başlangıç sınırları: y ±1 m; x ve z'de insanın tüm yolu (pelvis, baş üstü, ayaklar) + 0.5 m
%   Ayrıca kaynak kontrolü: Exo_Scene.m ve Exo_Platform_App.m kamera özelliği set etmiyor, Interactions /
%   InteractionOptions / enableDefaultInteractivity / axtoolbar / WindowButtonDown-Up kullanmıyor.
%   Görseller: figure + exportgraphics (uifigure yok), 06_Results\20261211_m4\scene_lock_<hareket>.png.
%   Simülasyon sonucu; dış iskelet ölçüleri varsayımsal.

cfg = setup_project();  root = cfg.Root;
addpath(fullfile(root,'07_GUI'));
outDir = fullfile(root,'06_Results','20261211_m4');  if ~isfolder(outDir), mkdir(outDir); end
D = Human_Parameters(1.75,75);  sc = D.Height/1.75;
mots = {'ML_Yurume','ML_Merdiven_Cikma','ML_Merdiven_Inme','ML_Comelme','ML_One_Egilme'};
props = {'XLim','YLim','ZLim','View'};
camModes = {'CameraPositionMode','CameraTargetMode','CameraUpVectorMode','CameraViewAngleMode'};
checks = {};  status = {};  detail = {};
    function add(n, ok, m), checks{end+1} = n; status{end+1} = pf(ok); detail{end+1} = m; end

% kaynak kontrolü (yorum satırları hariç)
bad = {'CameraPosition''','CameraTarget''','CameraUpVector''','CameraViewAngle''','campos(','camtarget(', ...
       'Interactions','InteractionOptions','enableDefaultInteractivity','axtoolbar','WindowButtonDownFcn','WindowButtonUpFcn'};
for fn = {'Exo_Scene.m','Exo_Platform_App.m'}
    L = splitlines(fileread(fullfile(root,'07_GUI',fn{1})));
    L = regexprep(L, '%.*$', '');                              % yorumları çıkar
    hit = bad(cellfun(@(b) any(contains(L, b)), bad));
    add([fn{1} ': kamera özelliği / etkileşim / araç çubuğu / fare olayı kodu yok'], isempty(hit), ...
        ternary(isempty(hit), 'yok', strjoin(hit, ', ')));
end

for m = 1:numel(mots)
    mot = mots{m};
    t = 0:0.01:4;  q = Motion_Library('sample', mot, t, D);
    F = Exo_Scene('prepare', struct('Time',t(:),'Q',q,'Motion',mot), D);
    f = figure('Visible','off','Position',[0 0 1500 560],'Color','w');
    tl = tiledlayout(f,1,3,'TileSpacing','compact');
    ax = nexttile(tl);  H = Exo_Scene('build', ax, F);  drawnow;
    ks = 1:4:F.N;
    % 1) frame sınırlara ve view'a dokunmuyor
    L0 = state(ax, props);
    d1 = playDiff(H, F, ax, ks, L0, props);
    add([mot ': kare güncellemesi sınırları ve view''ı değiştirmiyor'], d1 == 0, sprintf('%d kare, en büyük fark %.3g', numel(ks), d1));
    % 2) kamera modları auto
    okA = all(cellfun(@(p) strcmp(get(ax,p),'auto'), camModes));
    add([mot ': kamera modları auto'], okA, strjoin(cellfun(@(p) get(ax,p), camModes, 'UniformOutput', false), ', '));
    % 3) kullanıcı bakışı korunuyor
    view(ax, [20 35]);  set(ax,'XLim',ax.XLim + 0.3);  drawnow;
    Lu = state(ax, props);
    d2 = playDiff(H, F, ax, ks, Lu, props);
    add([mot ': kullanıcının bakışı (view, sınırlar) oynatmada korunuyor'], d2 == 0, sprintf('oynatma sonrası fark %.3g', d2));
    % 4) sıfırlama
    Exo_Scene('reset', H);  drawnow;  Lr = state(ax, props);  d3 = 0;
    for i = 1:numel(props), d3 = max(d3, max(abs(Lr.(props{i}) - L0.(props{i})))); end
    okA2 = all(cellfun(@(p) strcmp(get(ax,p),'auto'), camModes));
    add([mot ': "Görünümü sıfırla" başlangıç view ve sınırlarına dönüyor, kamera modları auto'], d3 < 1e-9 && okA2, ...
        sprintf('fark %.3g', d3));
    % 5) görünüm
    ok5 = strcmp(ax.XGrid,'on') && strcmp(ax.YGrid,'on') && strcmp(ax.ZGrid,'on') && ...
        isempty(ax.XTickLabel) && isempty(ax.YTickLabel) && isempty(ax.ZTickLabel) && isequal(ax.DataAspectRatio,[1 1 1]);
    add([mot ': ızgara açık, tick etiketleri gizli, DataAspectRatio [1 1 1]'], ok5, ...
        sprintf('grid %s, DAR %s', ax.XGrid, mat2str(ax.DataAspectRatio)));
    % 6) Clipping kapalı
    hh = findall(ax,'Type','patch','-or','Type','surface','-or','Type','line');
    nOn = sum(strcmp(get(hh,'Clipping'),'on'));
    add([mot ': tüm patch/surface/line nesnelerinde Clipping off'], nOn == 0 && numel(hh) > 0, ...
        sprintf('%d nesne, Clipping on: %d', numel(hh), nOn));
    % 7) başlangıç sınırları geniş
    X = [F.pel(1,:), F.heel(1,:), F.heel(3,:), F.toe(1,:), F.toe(3,:)];
    Z = [F.pel(2,:), F.pel(2,:) + 0.85*sc, F.heel(2,:), F.heel(4,:), F.toe(2,:), F.toe(4,:)];
    xl = L0.XLim;  yl = L0.YLim;  zl = L0.ZLim;  tol = 1e-9;
    ok7 = yl(1) <= -1 + tol && yl(2) >= 1 - tol && xl(1) <= min(X) - 0.5 + tol && xl(2) >= max(X) + 0.5 - tol && ...
        zl(1) <= min(Z) - 0.5 + tol && zl(2) >= max(Z) + 0.5 - tol;
    add([mot ': başlangıç sınırları y ±1 m, x/z = yol + 0.5 m'], ok7, ...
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
% Kareleri oynatır; sınırların ve view'ın Lref'ten en büyük sapması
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
function y = ternary(c,a,b), if c, y = a; else, y = b; end, end
