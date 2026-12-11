function S = Human_Mesh_STL(D, varargin)
%HUMAN_MESH_STL  MakeHuman mesh'ini Simscape için segment STL'lerine böler (M4-görsel adım 6, 10.12.2026).
%   S = Human_Mesh_STL(D)                  D: Human_Parameters; çıktı data/human_male_175/stl/h<cm>_m<kg>/
%   S = Human_Mesh_STL(D, 'Rebuild', true)
%
%   Yöntem: mesh Human_Mesh_Rig ile NÖTR pozda (q = 0, gövde dik; kollar 'rest' dinlenme pozunda: yanda,
%   7° abdüksiyon, dirsek 17°) LBS ile poz verilir;
%   her üçgen ağırlık toplamı en büyük segmente atanır ve o segmentin simülasyon çerçevesine taşınır.
%   Gruplar (build_exo_bilateral çerçeveleri):
%     HAT      : pelvis + gövde alt/üst + kollar  -> Pelvis_Tilt çerçevesi (kalça merkezi)
%     R/L_Thigh, R/L_Shank, R/L_Foot            -> ilgili Revolute eklem çerçevesi (proksimal eklem)
%   Her grup malzemeye göre ayrı STL (ten, saç, göz, tişört, pantolon, ayakkabı); renk malzemenin tüm mesh'teki
%   medyanı (segment sınırında aynı malzeme aynı tonda);
%   Eklemde her iki yana ~2.5 cm üçgen örtüşmesi (11.12.2026; aralık görünmesin).
%   File Solid'ler 1 mg kütleli (yalnız görsel): KÜTLE VE ATALET Inertia bloklarındadır, DEĞİŞMEZ.
%   Eksen dönüşümü: sahne (X ileri, Y sol, Z yukarı) -> Simscape (x ileri, y yukarı, z sağa): [X, Z, -Y].
%   Kalça yarı aralığı: Simscape eklemi OpenSim hz'de (dinamik), mesh bacağı mesh kalçasında (görsel).
%   Bacak görselleri eklem ekseni (z) boyunca ±(hz_mesh - hz_sim) kaydırılır; z ekseni dönme ekseni
%   olduğundan bu kayma tüm açılarda tutarlıdır. Dış iskelet çubuk/manşet/kemer yerleri de mesh'e göre döner.

p = inputParser;  addParameter(p,'Rebuild',false);  parse(p,varargin{:});
root = fileparts(fileparts(mfilename('fullpath')));
outDir = fullfile(root,'data','human_male_175','stl',sprintf('h%03d_m%03d',round(100*D.Height),round(D.Mass)));
man = fullfile(outDir,'manifest.mat');
if ~p.Results.Rebuild && isfile(man)
    L = load(man,'S');
    if isfield(L.S,'Version') && L.S.Version == 4, S = L.S; return; end
end
if ~isfolder(outDir), mkdir(outDir); end

M = Human_Mesh_Import();  B = OpenSim_Body_Model(D);  X = Exo_Parameters(B);
R = Human_Mesh_Rig('rig', M, B, D, X);
T0 = Human_Mesh_Rig('frames', R, [0;0;0], zeros(6,1), 0, 0, 'rest');
V = Human_Mesh_Rig('pose', R, T0);
hzSim = 0.0855522*B.LengthScale;  dz = R.hz - hzSim;            % bacak görsellerinin z kayması (sağ +, sol -)

segs = R.segNames;
grpOfSeg = repmat({'HAT'},1,numel(segs));
for k = 1:numel(segs)
    t = regexp(segs{k},'^(thigh|shank|foot)_([RL])$','tokens','once');
    if ~isempty(t), grpOfSeg{k} = [t{2} '_' upper(t{1}(1)) t{1}(2:end)]; end
end
Wf = R.W(R.F(:,1),:) + R.W(R.F(:,2),:) + R.W(R.F(:,3),:);
[~, fseg] = max(Wf,[],2);
fpart = R.part(R.F(:,1));
pn = R.partNames;
mat = cell(size(R.F,1),1);
for f = 1:size(R.F,1)
    nm = pn{fpart(f)};
    switch nm
        case 'base',               mat{f} = 'skin';
        case 'short01',            mat{f} = 'hair';
        case 'highpolyeyes',       mat{f} = 'eyes';
        case 'shoes02',            mat{f} = 'shoes';
        case 'male_casualsuit04'                       % tek mesh: pelvis ve bacaklar pantolon, gövde/kollar tişört
            if any(strcmp(segs{fseg(f)},{'spineLow','spineUp','upperarm_R','upperarm_L','forearm_R','forearm_L'}))
                mat{f} = 'shirt';
            else
                mat{f} = 'pants';
            end
        otherwise,                 mat{f} = nm;
    end
end
fgrp = grpOfSeg(fseg)';
groups = unique(grpOfSeg,'stable');
% Eklem örtüşmesi (11.12.2026, kullanıcı: segmentler eklemde birleşmiyor, aralık görünüyordu). Komşu iki grubun
% (kalça: HAT-uyluk, diz: uyluk-baldır, bilek: baldır-ayak) eklem noktasına r'den yakın üçgenlerinden, diğer
% gruba ov = 2.5 cm'den yakın olanlar O gruba da eklenir (her iki yana ~2.5 cm). Yalnız görsel; kütle değişmez.
member = false(size(R.F,1), numel(groups));
for g = 1:numel(groups), member(:,g) = strcmp(fgrp, groups{g}); end
Cf = (V(R.F(:,1),:) + V(R.F(:,2),:) + V(R.F(:,3),:))/3;        % nötr poz üçgen merkezleri (sahne)
ov = 0.025;  ovl = 0;
for sd = 'RL'
    pr = {'HAT',[sd '_Thigh'],['thigh_' sd],0.15; [sd '_Thigh'],[sd '_Shank'],['shank_' sd],0.12; ...
          [sd '_Shank'],[sd '_Foot'],['foot_' sd],0.15};
    for i = 1:size(pr,1)
        J = T0(1:3,4,strcmp(segs,pr{i,3}))';                    % distal segment çerçevesinin orijini = eklem
        near = vecnorm(Cf - J, 2, 2) < pr{i,4};
        ia = find(strcmp(fgrp,pr{i,1}) & near);  ib = find(strcmp(fgrp,pr{i,2}) & near);
        if isempty(ia) || isempty(ib), continue; end
        d2 = (Cf(ib,1) - Cf(ia,1)').^2 + (Cf(ib,2) - Cf(ia,2)').^2 + (Cf(ib,3) - Cf(ia,3)').^2;
        gA = strcmp(groups,pr{i,1});  gB = strcmp(groups,pr{i,2});
        addA = ib(min(d2,[],2) < ov^2);  addB = ia(min(d2,[],1)' < ov^2);
        member(addA, gA) = true;  member(addB, gB) = true;  ovl = ovl + numel(addA) + numel(addB);
    end
end
solids = struct('group',{},'material',{},'file',{},'color',{},'nTris',{});
for g = 1:numel(groups)
    G = groups{g};
    if strcmp(G,'HAT'), Tg = T0(:,:,strcmp(segs,'pelvis'));
    else, Tg = T0(:,:,strcmp(segs, [lower(G(3:end)) '_' G(1)]));   % 'R_Thigh' -> 'thigh_R'
    end
    Vl = (Tg \ [V ones(size(V,1),1)]')';
    Vs = [Vl(:,1) Vl(:,3) -Vl(:,2)];                           % Simscape ekseni
    if G(1) == 'R', Vs(:,3) = Vs(:,3) + dz; elseif G(1) == 'L', Vs(:,3) = Vs(:,3) - dz; end
    for mt = unique(mat(member(:,g)))'
        sel = member(:,g) & strcmp(mat,mt{1});
        if nnz(sel) < 20, continue; end
        Fg = R.F(sel,:);  [u, ~, ic] = unique(Fg(:));
        Fn = reshape(ic, size(Fg));
        file = fullfile(outDir, sprintf('%s_%s.stl', G, mt{1}));
        stlwrite(triangulation(Fn, Vs(u,:)), file, 'binary');
        um = unique(R.F(strcmp(mat,mt{1}),:));                    % renk: malzemenin TÜM mesh'teki medyanı
        solids(end+1) = struct('group',G,'material',mt{1},'file',file, ...
            'color',median(R.C(um,:),1),'nTris',size(Fn,1)); %#ok<AGROW>
    end
end

% --- dış iskelet yerleşimi (Simscape çerçeveleri) ---
ex = struct();
ex.hzSim = hzSim;  ex.hzMesh = R.hz;  ex.dz = dz;
sd = 'RL';  sg = [1 -1];                                       % Simscape z: sağ +, sol -
for k = 1:2
    for L = {'thigh','shank'}
        nm = [L{1} '_' sd(k)];
        ex.zo.(nm) = sg(k)*(dz + abs(R.barY.(nm)));               % çubuk/motor z ofseti, eklem çerçevesinde
        cf = R.cuff.(nm);
        file = fullfile(outDir, sprintf('cuff_%s.stl', nm));
        writeCuff(cf, 0.004, 0.05, sg(k)*dz, file);
        ex.cuffFile.(nm) = file;
    end
end
ex.wy = R.hz + max(abs([R.barY.thigh_R R.barY.thigh_L]));       % kalça motoru merkezinin |z|'si (Simscape)
% kemer: bel kesiti (tişört dahil) zarfı + 6 mm, kalınlık 6 mm (Exo_Scene ile aynı); pelvis çerçevesi
bf = R.belt;  ex.beltFile = fullfile(outDir,'belt.stl');
writeCuff(bf, 0.006, R.beltH, 0, ex.beltFile);
xo = bf.c(1) + (bf.r + 0.006).*cos(bf.th);  yo = bf.c(2) + (bf.r + 0.006).*sin(bf.th);
xbk = min(xo);  ztop = bf.z + R.beltH/2;
ex.box = struct('center',[xbk-0.035 bf.z 0],'dims',[0.07 0.14 0.24]);          % kemerin arka yüzüne bağlı
zSide = [-min(yo) -max(yo)];                                      % Simscape z: sağ (+), sol (-) kemer yanı
zA = [ex.wy -ex.wy];
for k = 1:2                                                       % kemer yanından kalça motoruna dikey plaka
    ex.link(k) = struct('center',[0 (ztop - 0.01)/2 (zSide(k) + zA(k))/2], ...
        'dims',[0.04 ztop + 0.01 abs(zA(k) - zSide(k))]);
end
S = struct('Version',4,'OverlapTris',ovl,'Dir',outDir,'D',D,'solids',solids,'exo',ex,'nTris',sum([solids.nTris]), ...
    'Note','Yalnız görsel; kütle/atalet OpenSim_Body_Model ve Exo_Parameters (VARSAYIMSAL).');
save(man,'S');
end

% =============================================================================================
function writeCuff(cf, th, hgt, zshift, file)
% Manşet halkası (kalınlık th, yükseklik hgt) STL; profil sahne yerel çerçevesinde -> Simscape ekseni.
n = numel(cf.th);  a = cf.th(:);
ri = cf.r(:);  ro = ri + th;
xi = cf.c(1) + ri.*cos(a);  yi = cf.c(2) + ri.*sin(a);
xo = cf.c(1) + ro.*cos(a);  yo = cf.c(2) + ro.*sin(a);
zb = cf.z - hgt/2;  zt = cf.z + hgt/2;
P = [xo yo zb*ones(n,1); xo yo zt*ones(n,1); xi yi zb*ones(n,1); xi yi zt*ones(n,1)];   % sahne
idx = @(blk,i) (blk-1)*n + mod(i-1,n) + 1;
F = zeros(0,3);
for i = 1:n
    j = i + 1;
    F = [F; idx(1,i) idx(1,j) idx(2,j); idx(1,i) idx(2,j) idx(2,i)];   %#ok<AGROW> dış yüz
    F = [F; idx(3,i) idx(4,j) idx(3,j); idx(3,i) idx(4,i) idx(4,j)];   %#ok<AGROW> iç yüz
    F = [F; idx(2,i) idx(2,j) idx(4,j); idx(2,i) idx(4,j) idx(4,i)];   %#ok<AGROW> üst
    F = [F; idx(1,i) idx(3,j) idx(1,j); idx(1,i) idx(3,i) idx(3,j)];   %#ok<AGROW> alt
end
Ps = [P(:,1) P(:,3) -P(:,2) + zshift];
stlwrite(triangulation(F, Ps), file, 'binary');
end
