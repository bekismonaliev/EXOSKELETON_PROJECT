function M = Human_Mesh_Import(daeFile, varargin)
%HUMAN_MESH_IMPORT  MakeHuman Collada (.dae) dışa aktarımını MATLAB yapısına çevirir (10.12.2026).
%   M = Human_Mesh_Import()                 varsayılan: data/human_male_175/exports.dae (önbellek varsa onu okur)
%   M = Human_Mesh_Import(file, 'Rebuild',true, 'TargetTris',20000)
%
%   Okunanlar: mesh'ler (polylist -> üçgen), UV, dokular (köşe rengine aktarılır), deri ağırlıkları,
%   ters bağlama matrisleri (bind pose), eklem hiyerarşisi.
%   Koordinat: Collada Y_UP (MakeHuman: +Z ön, +X figürün solu) -> sahne Z_UP (X ileri, Y sol, Z yukarı):
%       [X;Y;Z]_sahne = Rc * [x;y;z]_dae,  Rc = [0 0 1; 1 0 0; 0 1 0]  (det = +1).
%   Eklemler 13 "segment"e toplanır (Human_Mesh_Segments); 137 MakeHuman eklemi, eşlenen segmentin
%   bind pose'a göre katı parçası sayılır (yüz kemikleri bind pose'da sabit, başla birlikte hareket eder).
%   Bu nedenle LBS ağırlıkları segment düzeyine toplanır: Wseg = W * A (A: eklem -> segment).
%   Model: MakeHuman 1.2 çıktısı, CC0 (bkz. docs/Data_Sources.md). Antropometri VARSAYIMSAL ölçeklenir.

p = inputParser;
addParameter(p,'Rebuild',false);  addParameter(p,'TargetTris',20000);  addParameter(p,'Cache','');
addParameter(p,'Skip',{'eyebrow'});                 % çizilmeyen parçalar (ad öneki): kaş alfa dokulu, nokta gibi görünüyor
addParameter(p,'Flat',struct('highpolyeyes',[0.30 0.24 0.20]));  % düz renkle çizilen parçalar
if nargin < 1 || isempty(daeFile)
    daeFile = fullfile(fileparts(fileparts(mfilename('fullpath'))),'data','human_male_175','exports.dae');
end
parse(p,varargin{:});  o = p.Results;
VERSION = 3;                                 % önbellek biçimi (3: medyan renk + komşu medyanı, kaş yok, düz göz)
cacheFile = o.Cache;
if isempty(cacheFile), cacheFile = fullfile(fileparts(daeFile),'human_mesh_cache.mat'); end
if ~o.Rebuild && isfile(cacheFile)
    d = dir(daeFile);  c = dir(cacheFile);
    if c.datenum >= d.datenum
        S = load(cacheFile,'M');
        if isfield(S.M,'Version') && S.M.Version == VERSION && S.M.TargetTris == o.TargetTris, M = S.M; return; end
    end
end

txt = fileread(daeFile);
Rc = [0 0 1; 1 0 0; 0 1 0];
Rc4 = blkdiag(Rc,1);

% ---------------- eklemler: hiyerarşi (visual_scene) ----------------
[jn, par] = jointHierarchy(txt);
nJ = numel(jn);
[segNames, segOfJoint] = Human_Mesh_Segments(jn, par);

% ---------------- parçalar ----------------
geo = regexp(txt,'<geometry id="exports-([^"]+)Mesh"','tokens');  geo = [geo{:}];
geo = geo(~cellfun(@(n) any(startsWith(n, o.Skip)), geo));
dae = fileparts(daeFile);
parts = struct('name',{},'V',{},'F',{},'C',{},'W',{},'material',{},'texture',{});
Wbind = [];
for g = 1:numel(geo)
    nm = geo{g};
    gb = regexp(txt,['<geometry id="exports-' nm 'Mesh".*?</geometry>'],'match','once');
    P = reshape(floatArray(gb,['exports-' nm '-Position-array']),3,[]);
    UV = reshape(floatArray(gb,['exports-' nm '-UV-array']),2,[]);
    pl = regexp(gb,'<polylist.*?</polylist>','match','once');
    offs = regexp(pl,'<input offset="(\d+)" semantic="(\w+)"','tokens');
    st = numel(offs);  oV = 0;  oT = 0;
    for k = 1:st
        if strcmp(offs{k}{2},'VERTEX'), oV = str2double(offs{k}{1}); end
        if strcmp(offs{k}{2},'TEXCOORD'), oT = str2double(offs{k}{1}); end
    end
    vc = sscanf(tok1(pl,'<vcount>([^<]*)</vcount>'),'%d');
    pp = sscanf(tok1(pl,'<p>([^<]*)</p>'),'%d');
    pp = reshape(pp,st,[]);
    vi = pp(oV+1,:)' + 1;  ti = pp(oT+1,:)' + 1;
    % fan üçgenleme
    F = zeros(sum(vc-2),3);  FT = F;  c0 = 0;  r = 0;
    for f = 1:numel(vc)
        n = vc(f);  ids = c0 + (1:n);
        for k = 2:n-1
            r = r + 1;  F(r,:) = vi(ids([1 k k+1]));  FT(r,:) = ti(ids([1 k k+1]));
        end
        c0 = c0 + n;
    end
    % malzeme / doku
    mat = regexp(txt,['<instance_controller url="#exports-' nm '-skin">.*?target="#([^"]+)"'],'tokens','once');
    mat = mat{1};
    eff = regexp(txt,['<material id="' mat '"[^>]*>\s*<instance_effect url="#([^"]+)"'],'tokens','once');  eff = eff{1};
    eb = regexp(txt,['<effect id="' eff '">.*?</effect>'],'match','once');
    tx = regexp(eb,'<diffuse>\s*<texture texture="([^"]+)-sampler"','tokens','once');
    texFile = '';
    if isempty(tx)
        cc = regexp(eb,'<diffuse>\s*<color>([^<]*)</color>','tokens','once');
        cc = sscanf(cc{1},'%f')';  C = repmat(cc(1:3),size(P,2),1);
    else
        im = regexp(txt,['<image id="' tx{1} '"[^>]*>\s*<init_from>([^<]*)</init_from>'],'tokens','once');
        texFile = fullfile(dae, strrep(im{1},'./',''));
        C = vertexColors(texFile, UV, F, FT, size(P,2));
    end
    if isfield(o.Flat, nm), C = repmat(o.Flat.(nm), size(P,2), 1); end
    % deri ağırlıkları
    cb = regexp(txt,['<controller id="exports-' nm '-skin">.*?</controller>'],'match','once');
    jl = regexp(cb,'<IDREF_array[^>]*>([^<]*)</IDREF_array>','tokens','once');
    jl = strsplit(strtrim(jl{1}));
    wt = floatArray(cb,['exports-' nm '-skin-weights-array']);
    ibm = reshape(floatArray(cb,['exports-' nm '-skin-poses-array']),16,[]);
    bsm = sscanf(tok1(cb,'<bind_shape_matrix>([^<]*)</bind_shape_matrix>'),'%f');
    assert(max(abs(bsm - reshape(eye(4)',[],1))) < 1e-6, 'Human_Mesh_Import: bind_shape_matrix birim değil');
    vw = regexp(cb,'<vertex_weights.*?</vertex_weights>','match','once');
    wvc = sscanf(tok1(vw,'<vcount>([^<]*)</vcount>'),'%d');
    wv = reshape(sscanf(tok1(vw,'<v>([^<]*)</v>'),'%d'),2,[]);
    [~, gj] = ismember(jl, jn);
    assert(all(gj > 0), 'Human_Mesh_Import: hiyerarşide olmayan eklem');
    rows = repelem((1:numel(wvc))', wvc);
    W = sparse(rows, gj(wv(1,:)+1), wt(wv(2,:)+1), size(P,2), nJ);
    W = spdiags(1./max(sum(W,2),eps),0,size(W,1),size(W,1))*W;      % satır toplamı 1
    if isempty(Wbind)                                               % bind pose (dünya) = inv(IBM), ilk parçadan
        Wbind = repmat(eye(4),1,1,nJ);
        for k = 1:numel(jl)
            Wbind(:,:,gj(k)) = Rc4 * inv(reshape(ibm(:,k),4,4)') * Rc4'; %#ok<MINV>
        end
    end
    parts(end+1) = struct('name',nm,'V',(Rc*P)','F',F,'C',C,'W',W,'material',mat,'texture',texFile); %#ok<AGROW>
end

% ---------------- üçgen sayısını indir (reducepatch) ----------------
nT = arrayfun(@(s) size(s.F,1), parts);
keep = min(1, o.TargetTris/sum(nT));
for i = 1:numel(parts)
    fr = keep;
    if fr < 0.999 && size(parts(i).F,1) > 400
        parts(i) = reducePart(parts(i), fr);
    end
end

% ---------------- segment ağırlıkları ----------------
A = sparse(1:nJ, segOfJoint, 1, nJ, numel(segNames));
for i = 1:numel(parts)
    parts(i).Wseg = full(parts(i).W*A);
end
heads = squeeze(Wbind(1:3,4,:))';

M = struct('Source',daeFile,'Version',VERSION,'Skipped',{o.Skip},'License','CC0 (MakeHuman 1.2 çıktısı)','Rc',Rc,'TargetTris',o.TargetTris, ...
    'parts',parts,'joints',{jn},'parent',par,'bindWorld',Wbind,'heads',heads, ...
    'segNames',{segNames},'segOfJoint',segOfJoint);
M.nTris = sum(arrayfun(@(s) size(s.F,1), parts));
M.nTrisOriginal = sum(nT);
save(cacheFile,'M','-v7');
end

% =============================================================================================
function v = floatArray(blk, id)
tok = regexp(blk,['<float_array[^>]*id="' id '"[^>]*>([^<]*)<'],'tokens','once');
assert(~isempty(tok), 'Human_Mesh_Import: dizi yok: %s', id);
v = sscanf(tok{1},'%f');
end

function [names, parent] = jointHierarchy(txt)
vs = regexp(txt,'<library_visual_scenes>.*?</library_visual_scenes>','match','once');
tok = regexp(vs,'<node[^>]*>|</node>','match');
names = {};  parent = [];  stack = [];
for k = 1:numel(tok)
    t = tok{k};
    if startsWith(t,'</')
        stack(end) = [];
    else
        if contains(t,'type="JOINT"')
            nm = regexp(t,'name="([^"]+)"','tokens','once');  names{end+1} = nm{1}; %#ok<AGROW>
            pj = stack(stack > 0);  if isempty(pj), parent(end+1) = 0; else, parent(end+1) = pj(end); end %#ok<AGROW>
            stack(end+1) = numel(names); %#ok<AGROW>
        else
            stack(end+1) = 0; %#ok<AGROW>
        end
    end
end
assert(isempty(stack), 'Human_Mesh_Import: node etiketleri dengesiz');
parent = parent(:);  names = names(:);
end

function C = vertexColors(texFile, UV, F, FT, nV)
% UV ile diffuse dokudan köşe rengi (normal map kullanılmaz: yalnız <diffuse><texture>).
% Her üçgenin içinde 28 barisentrik örnek (tam çözünürlük, yalnız UV adası içi: ada dışına taşma yok);
% örnek, barisentrik ağırlığı en büyük köşeye atanır ve köşe rengi bu örneklerin MEDYANIdır.
% Böylece dokudaki ince şeritler/logo (ör. tişört etek ve omuz şeridi) düşük çözünürlüklü mesh'te leke
% oluşturmaz. Saydam pikseller (alfa < 0.5; saç) örneklerden çıkarılır.
[I, ~, Al] = imread(texFile);
I = im2double(I);  if size(I,3) == 1, I = repmat(I,1,1,3); end
if isempty(Al), Al = ones(size(I,1),size(I,2)); else, Al = im2double(Al); end
[h, w, ~] = size(I);
op = Al > 0.5;  if ~any(op(:)), op(:) = true; end
mc = [mean(I(:,:,1).*op,'all') mean(I(:,:,2).*op,'all') mean(I(:,:,3).*op,'all')]/mean(op(:));
n = 6;  [i1, i2] = meshgrid(0:n);  k = i1 + i2 <= n;
bc = [i1(k) i2(k) n - i1(k) - i2(k)]'/n;                          % 3 x 28
nT = size(F,1);
u = reshape(UV(1,FT'),3,nT);  v = reshape(UV(2,FT'),3,nT);      % 3 x nT
us = bc'*u;  vs = bc'*v;                                          % nS x nT
[~, kv] = max(bc,[],1);                                           % örneğin sahibi köşe
own = F(:,kv)';                                                   % nS x nT köşe indisi
col = min(w, max(1, round(mod(us(:),1)*(w-1)) + 1));
row = min(h, max(1, round((1 - mod(vs(:),1))*(h-1)) + 1));
li = sub2ind([h w], row, col);
c = [I(li) I(li + h*w) I(li + 2*h*w)];
ok = Al(li) > 0.5;
C = nan(nV,3);
for q = 1:3, C(:,q) = accumarray(own(ok), c(ok,q), [nV 1], @median, NaN); end
bad = any(isnan(C),2);  C(bad,:) = repmat(mc, nnz(bad), 1);
% bir geçiş 1-halka komşu medyanı: tek köşeye düşen küçük desenler (logo) bastırılır
E = unique(sort([F(:,[1 2]); F(:,[2 3]); F(:,[3 1])],2),'rows');
E = [E; fliplr(E); repmat((1:nV)',1,2)];
C0 = C;
for q = 1:3, C(:,q) = accumarray(E(:,1), C0(E(:,2),q), [nV 1], @median); end
end

function P = reducePart(P, fr)
% reducepatch sonrası yeni köşeleri en yakın eski köşeye eşle (ağırlık ve renk aktarımı).
[F2, V2] = reducepatch(P.F, P.V, fr);
idx = knnsearch(P.V, V2);
P.F = F2;  P.V = V2;  P.C = P.C(idx,:);  P.W = P.W(idx,:);
end

function s = tok1(blk, pat)
t = regexp(blk, pat, 'tokens', 'once');
assert(~isempty(t), 'Human_Mesh_Import: bulunamadı: %s', pat);
s = t{1};
end
