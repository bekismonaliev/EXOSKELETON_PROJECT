function report = test_m4_mesh()
%TEST_M4_MESH  MakeHuman mesh'i + dış iskelet sahnesi doğrulaması; arayüz AÇMAZ (figure + exportgraphics).
%   Her hareket (5) için referans kinematikle (Motion_Library) sahne kurulur ve:
%     1) manşetler deriye temas eder, içine girmez: manşet bandındaki deri köşeleri elipsin içinde
%        (batma 0 mm) ve 24 açısal dilimde deri-manşet boşluğunun medyanı <= 10 mm (manşet = deri zarfı + 4 mm); poz verilmiş 4 karede, segment çerçevesinde.
%     2) dış yan çubuklar derinin dışında: çubuk şeridindeki (|x| < 15 mm) deri ile en az 5 mm boşluk.
%     3) düz zemin / koşu bandında, yerdeki ayağın mesh tabanı GÖRSEL zemine: boşluk medyanı <= 3 mm
%        (taban boşluğu kapatıldı; F.floorVisDz, yalnız çizim) ve en derin batma <= 6 mm (itme anı).
%     5) kemer tişörtün dışında: bel bandındaki gövde derisi/tişört kemer halkasının içinde (batma 0 mm),
%        çevre medyan boşluğu <= 10 mm (4 karede, pelvis çerçevesinde).
%     4) animasyon hızı: frame() + drawnow ortalaması >= 20 fps (görünmez figure; arayüzde elle doğrulanmalı).
%   Görseller: 06_Results\20261211_m4\mesh_<hareket>.png (4 kare: periyodun 0, 1/4, 1/2, 3/4'ü).
%   Simülasyon sonucu değil, referans kinematik; antropometri ve dış iskelet ölçüleri VARSAYIMSAL.

cfg = setup_project();  root = cfg.Root;
addpath(fullfile(root,'07_GUI'));
outDir = fullfile(root,'06_Results','20261211_m4');  if ~isfolder(outDir), mkdir(outDir); end
D = Human_Parameters(1.75,75);
mots = {'ML_Yurume',1.235; 'ML_Merdiven_Cikma',1.4; 'ML_Merdiven_Inme',1.4; 'ML_Comelme',3.0; 'ML_One_Egilme',3.0};
checks = {};  status = {};  detail = {};
    function add(n, ok, m), checks{end+1} = n; status{end+1} = pf(ok); detail{end+1} = m; end

for i = 1:size(mots,1)
    mot = mots{i,1};  Tp = mots{i,2};
    t = 0:0.02:4;  q = Motion_Library('sample', mot, t, D);
    F = Exo_Scene('prepare', struct('Time',t(:),'Q',q,'Motion',mot), D);
    assert(~isempty(F.Rig), 'mesh yüklenemedi');
    Rg = F.Rig;
    ks = arrayfun(@(x) find(t >= x, 1), Tp*[0 0.25 0.5 0.75] + 0.5);
    fig = figure('Visible','off','Position',[0 0 1600 560],'Color','w');
    tl = tiledlayout(fig,1,4,'TileSpacing','compact','Padding','compact');
    pen = 0;  gapMax = 0;  barMin = inf;  bPen = 0;  bGap = 0;
    for j = 1:4
        ax = nexttile(tl);  H = Exo_Scene('build',ax,F);  Exo_Scene('frame',H,F,ks(j));
        title(ax,sprintf('%s  t = %.2f s',strrep(F.Name,'_',' '),t(ks(j))));
        [p1, g1, b1] = cuffBarCheck(F, H, ks(j));
        pen = max(pen, p1);  gapMax = max(gapMax, g1);  barMin = min(barMin, b1);
        [p2, g2] = beltCheck(F, H, ks(j));  bPen = max(bPen, p2);  bGap = max(bGap, g2);
    end
    exportgraphics(fig, fullfile(outDir, ['mesh_' F.Name '.png']), 'Resolution', 110);
    add([mot ': manşet deriye girmiyor (batma 0 mm)'], pen <= 1e-4, sprintf('en derin %.1f mm', 1000*pen));
    add([mot ': manşet deriye temas ediyor (çevre medyan boşluğu <= 10 mm)'], gapMax <= 0.010, sprintf('en büyük medyan boşluk %.1f mm', 1000*gapMax));
    add([mot ': çubuklar deri dışında (>= 5 mm)'], barMin >= 0.005, sprintf('en küçük boşluk %.1f mm', 1000*barMin));
    add([mot ': kemer tişörtün dışında (batma 0 mm)'], bPen <= 1e-4, sprintf('en derin %.1f mm', 1000*bPen));
    add([mot ': kemer bele oturuyor (medyan boşluk <= 10 mm)'], bGap <= 0.010, sprintf('en büyük medyan boşluk %.1f mm', 1000*bGap));
    if ~strcmp(F.Floor,'stairs')
        idx = find(strcmp(Rg.partNames(Rg.part), 'shoes02'));  fz = F.floorZ + F.floorVisDz;
        gk = zeros(2,F.N);  con = false(2,F.N);
        for k = 1:F.N
            T = Human_Mesh_Rig('frames', Rg, F.pel(:,k), F.q(:,k), F.trunkRel(k), F.trunkWorld(k), F.armMode);
            V = Human_Mesh_Rig('pose', Rg, T, idx);
            gk(1,k) = min(V(V(:,2) < 0,3)) - fz;  gk(2,k) = min(V(V(:,2) >= 0,3)) - fz;
            con(:,k) = [min(F.heel(2,k),F.toe(2,k)); min(F.heel(4,k),F.toe(4,k))] < F.floorZ + 0.005;  % yer teması (simülasyon)
        end
        add([mot ': yerdeki ayakta taban boşluğu medyanı <= 3 mm'], abs(median(gk(con))) <= 0.003, sprintf('%.1f mm (görsel zemin kayması %.1f mm)', 1000*median(gk(con)), 1000*F.floorVisDz));
        add([mot ': taban zemine en çok 6 mm girer (itme anı)'], min(gk(:)) >= -0.006, sprintf('en derin %.1f mm', -1000*min(gk(:))));
    end
    % fps (yalnız yürüme ve çömelme; görünmez figure)
    if any(strcmp(mot,{'ML_Yurume','ML_Comelme'}))
        f2 = figure('Visible','off','Position',[0 0 800 700]);  ax = axes('Parent',f2);  H = Exo_Scene('build',ax,F);
        Exo_Scene('frame',H,F,1);  drawnow;  n = 60;  tic;
        for k = 1:n, Exo_Scene('frame',H,F,k);  drawnow; end
        fps = n/toc;  close(f2);
        add([mot ': animasyon >= 20 fps (görünmez figure)'], fps >= 20, sprintf('%.1f fps, %d üçgen', fps, size(Rg.F,1)));
    end
    close(fig);
end
report = table(checks(:), status(:), detail(:), 'VariableNames', {'Check','Status','Detail'});
disp(report);
writetable(report, fullfile(outDir, ['M4_mesh_checks_' datestr(now,'yyyymmdd_HHMMSS') '.csv'])); %#ok<TNOW1,DATST>
fprintf('PASS %d / %d\n', sum(strcmp(report.Status,'PASS')), height(report));
end

function [pen, gapMax, barMin] = cuffBarCheck(F, H, k)
% Poz verilmiş deriyi segment çerçevesine geri dönüştürüp manşet elipsi ve çubuk şeridiyle karşılaştır.
Rg = F.Rig;  V = H.mesh.Vertices;  T = Human_Mesh_Rig('frames', Rg, F.pel(:,k), F.q(:,k), F.trunkRel(k), F.trunkWorld(k), F.armMode);
[~, dom] = max(Rg.W,[],2);
pen = 0;  gapMax = 0;  barMin = inf;  sd = 'RL';
for s = 1:2
    for L = {'thigh','shank'}
        nm = [L{1} '_' sd(s)];  si = find(strcmp(Rg.segNames, nm));
        vl = (T(:,:,si) \ [V(dom == si,:) ones(nnz(dom == si),1)]')';
        cf = Rg.cuff.(nm);
        band = vl(abs(vl(:,3) - cf.z) < 0.025, :);                      % manşet yüksekliği 50 mm
        th = atan2(band(:,2)-cf.c(2), band(:,1)-cf.c(1));  rho = hypot(band(:,1)-cf.c(1), band(:,2)-cf.c(2));
        rc = interp1([cf.th-2*pi; cf.th; cf.th+2*pi], [cf.r; cf.r; cf.r], th);
        pen = max(pen, max(0, max(rho - rc)));
        % açısal 24 dilimde deriden manşete radyal boşluk; çevre boyunca medyanı "temas" ölçütü
        bins = discretize(th, linspace(-pi,pi,25));
        gb = accumarray(bins, rc - rho, [24 1], @min, NaN);
        gapMax = max(gapMax, median(gb(~isnan(gb))));
        yo = Rg.barY.(nm);  Lz = Rg.(['L' L{1}(1)]);
        strip = vl(abs(vl(:,1)) < 0.015 & vl(:,3) < -0.1*Lz & vl(:,3) > -0.9*Lz, :);
        barMin = min(barMin, min(abs(yo) - 0.01 - sign(yo)*strip(:,2)));
    end
end
end

function [pen, gapMed] = beltCheck(F, H, k)
% Bel bandındaki gövde köşeleri (kollar/bacaklar hariç) pelvis çerçevesinde kemer halkasıyla karşılaştırılır.
Rg = F.Rig;  T = Human_Mesh_Rig('frames', Rg, F.pel(:,k), F.q(:,k), F.trunkRel(k), F.trunkWorld(k), F.armMode);
Tp = T(:,:,strcmp(Rg.segNames,'pelvis'));  V = H.mesh.Vertices(Rg.beltTrunkIdx,:);
vl = (Tp \ [V ones(size(V,1),1)]')';  cf = Rg.belt;
band = vl(abs(vl(:,3) - cf.z) < Rg.beltH/2, :);
th = atan2(band(:,2)-cf.c(2), band(:,1)-cf.c(1));  rho = hypot(band(:,1)-cf.c(1), band(:,2)-cf.c(2));
rc = interp1([cf.th-2*pi; cf.th; cf.th+2*pi], [cf.r; cf.r; cf.r], th);
pen = max(0, max(rho - rc));
gb = accumarray(discretize(th, linspace(-pi,pi,25)), rc - rho, [24 1], @min, NaN);
gapMed = median(gb(~isnan(gb)));
end

function s = pf(ok), if ok, s = 'PASS'; else, s = 'FAIL'; end, end
