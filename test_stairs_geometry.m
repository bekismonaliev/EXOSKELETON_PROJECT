function report = test_stairs_geometry()
%TEST_STAIRS_GEOMETRY  Merdiven sahnesi geometri testi, arayüz AÇMAZ (Karar 10.12.2026, kullanıcı).
%   Basamaklar Exo_Scene('prepare') içinde Motion_Library referans ayak temas noktalarından üretilir.
%   Kontroller (her iki merdiven hareketi):
%     1) referans kinematik, duruşta (destek > 0.5) taban batması <= 1 cm
%     2) referans kinematik, salınımda ayak tabanı (topuk-parmak çizgisi, 25 nokta) basamak/kenarla çakışmaz (<= 1 mm)
%     3) duruşta taban basamak yüzeyinde: boşluk medyanı <= 2 cm
%     4) basamaklar yürüme yönünde: çıkışta yukarı, inişte aşağı (pelvis ilerleme ve yükseklik değişimiyle aynı işaret)
%     5) simüle edilen kinematik (sayısal çekirdek, PID %60, sağlıklı) aynı basamaklarla: duruşta batma <= 1 cm
%   Görseller: figure + exportgraphics (uifigure yok), 06_Results\20261210_m4\stairs_*.png
%   Simülasyon sonucu; basamak ölçüsü 17x29 cm (Riener 2002), dış iskelet ölçüleri varsayımsal.

cfg = setup_project();  root = cfg.Root;
addpath(fullfile(root,'07_GUI'));
outDir = fullfile(root,'06_Results','20261210_m4');  if ~isfolder(outDir), mkdir(outDir); end
D = Human_Parameters(1.75,75);  o = Human_Torque_Model('scenario','saglikli');
checks = {};  status = {};  detail = {};
    function add(n, ok, m), checks{end+1} = n; status{end+1} = pf(ok); detail{end+1} = m; end

for nm = {'ML_Merdiven_Cikma','ML_Merdiven_Inme'}
    mot = nm{1};
    t = 0:0.005:4;  q = Motion_Library('sample', mot, t, D);
    F = Exo_Scene('prepare', struct('Time',t(:),'Q',q,'Motion',mot), D);
    [g, st] = soleGap(F, F.heel, F.toe, F.stance);
    pen = max(0, -min(g(st)));  col = max(0, -min(g(~st)));  gap = median(g(st));
    add([mot ': referans, duruşta batma <= 1 cm'], pen <= 0.01, sprintf('%.2f cm', 100*pen));
    add([mot ': referans, salınımda ayak-kenar çakışması yok (<= 1 mm)'], col <= 0.001, sprintf('%.2f cm', 100*col));
    add([mot ': duruşta taban basamak yüzeyinde (boşluk medyanı <= 2 cm)'], abs(gap) <= 0.02, sprintf('%.2f cm', 100*gap));
    % BİLGİ: duruş ortasında ayak eğimi ve topuğun basamak üstünden yüksekliği (çıkışta ön ayak teması, bkz. docs/M4_GUI.md)
    mid = [];  for s = 1:2, mid = [mid find(F.stance(s,:)) + (s-1)*F.N]; end %#ok<AGROW>
    hx = [F.heel(1,:) F.heel(3,:)];  hz = [F.heel(2,:) F.heel(4,:)];  tx = [F.toe(1,:) F.toe(3,:)];  tz = [F.toe(2,:) F.toe(4,:)];
    ang = atan2(tz - hz, tx - hx)*180/pi;  hh = hz - (F.floorZ + floor((hx - F.stairX0)/F.tread)*F.rise);
    checks{end+1} = [mot ': duruşta ayak eğimi ve topuk yüksekliği (medyan)'];  status{end+1} = 'BILGI'; %#ok<AGROW>
    detail{end+1} = sprintf('ayak %.0f deg (negatif: parmak aşağı), topuk basamak üstünden %.1f cm', median(ang(mid)), 100*median(hh(mid))); %#ok<AGROW>
    dz = F.pel(2,end) - F.pel(2,1);  dx = F.pel(1,end) - F.pel(1,1);
    add([mot ': basamaklar yürüme yönünde (' ternary(F.rise > 0,'yukarı','aşağı') ')'], ...
        dx > 0 && sign(F.rise) == sign(dz) && abs(dz) > 0.5, sprintf('rise %+.2f m, pelvis dx %+.2f, dz %+.2f m', F.rise, dx, dz));
    % simüle edilen kinematik, aynı basamaklar
    R = Simulation_Manager(D, mot, 'PID', 4, 0.6, cfg, o);
    Fs = Exo_Scene('prepare', R, D);                      % simüle açılar, arayüzün gösterdiği taban noktaları
    [gS, stS] = soleGap(F, Fs.heel, Fs.toe, Fs.stance);   % basamaklar referanstan (F)
    penS = max(0, -min(gS(stS)));  colS = max(0, -min(gS(~stS)));
    add([mot ': simüle (sayısal çekirdek PID %60), duruşta batma <= 1 cm'], penS <= 0.01, ...
        sprintf('batma %.2f cm, salınım çakışma %.2f cm (RMSE %.2f deg)', 100*penS, 100*colS, mean(R.RMSE)*180/pi));
    plotSide(F, outDir, mot);
end
report = table(checks', status', detail', 'VariableNames', {'Check','Status','Detail'});
writetable(report, fullfile(outDir, ['stairs_checks_' char(datetime('now','Format','yyyyMMdd_HHmmss')) '.csv']));
disp(report);
fprintf('%d/%d kontrol PASS (%d bilgi)\n', sum(strcmp(status,'PASS')), sum(~strcmp(status,'BILGI')), sum(strcmp(status,'BILGI')));
end

function [g, st] = soleGap(F, heel, toe, stn)
% Taban çizgisinde 25 nokta, her örnekte en küçük (taban - basamak üstü); 1 x (2N)
u = linspace(0,1,25)';  g = [];  st = [];
for s = 1:2
    r = 2*s-1;
    PX = heel(r,:) + u.*(toe(r,:) - heel(r,:));  PZ = heel(r+1,:) + u.*(toe(r+1,:) - heel(r+1,:));
    k = floor((PX - F.stairX0)/F.tread);
    g = [g min(PZ - (F.floorZ + k*F.rise), [], 1)]; %#ok<AGROW>
    st = [st stn(s,:)]; %#ok<AGROW>
end
st = logical(st);
end

function plotSide(F, outDir, mot)
fig = figure('Visible','off','Position',[0 0 1500 560],'Color','w');
tl = tiledlayout(fig,1,3,'TileSpacing','compact');
ax = nexttile(tl,[1 2]);  hold(ax,'on');  axis(ax,'equal');  grid(ax,'on');
c = {double([0x25 0x7d 0xe0])/255, double([0xf4 0x72 0x30])/255};
xr = [min(F.heel([1 3],:),[],'all') - 0.3, max(F.toe([1 3],:),[],'all') + 0.3];
for k = floor((xr(1) - F.stairX0)/F.tread):ceil((xr(2) - F.stairX0)/F.tread)
    x0 = F.stairX0 + k*F.tread;  zt = F.floorZ + k*F.rise;
    fill(ax, [x0 x0+F.tread x0+F.tread x0], [zt zt zt-1.5 zt-1.5], [0.85 0.84 0.80], 'EdgeColor',[0.3 0.3 0.3]);
end
nm = {'sağ','sol'};  hl = gobjects(1,2);
for s = 1:2
    r = 2*s-1;
    for i = 1:8:F.N
        lw = 0.5 + 1.5*F.stance(s,i);
        plot(ax, [F.heel(r,i) F.toe(r,i)], [F.heel(r+1,i) F.toe(r+1,i)], '-', 'Color', [c{s} 0.35+0.5*F.stance(s,i)], 'LineWidth', lw);
    end
    hl(s) = plot(ax, NaN, NaN, '-', 'Color', c{s}, 'LineWidth', 2, 'DisplayName', [nm{s} ' ayak tabanı']);
end
xlim(ax, xr);  ylim(ax, [min([F.heel([2 4],:); F.toe([2 4],:)],[],'all') - 0.1, max([F.heel([2 4],:); F.toe([2 4],:)],[],'all') + 0.1]);
legend(ax, hl, 'Location','northwest');  xlabel(ax,'x ileri (m)');  ylabel(ax,'z (m)');
title(ax, sprintf('%s: ayak tabanı (kalın = duruş) ve basamaklar 17x29 cm', mot), 'Interpreter','none');
ax2 = nexttile(tl);  H = Exo_Scene('build', ax2, F);
[~, k] = max(sum(F.stance,1) == 1 & F.t > 1);  Exo_Scene('frame', H, F, k);  view(ax2, [-30 12]);
title(ax2, sprintf('sahne, t = %.2f s', F.t(k)));
title(tl, 'Merdiven geometrisi (Motion_Library referans kinematiği) — simülasyon sonucu', 'Interpreter','none');
exportgraphics(fig, fullfile(outDir, sprintf('stairs_%s.png', mot)), 'Resolution', 110);
close(fig);
end

function s = pf(ok), if ok, s = 'PASS'; else, s = 'FAIL'; end, end
function y = ternary(c,a,b), if c, y = a; else, y = b; end, end
