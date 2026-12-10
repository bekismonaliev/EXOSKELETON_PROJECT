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
if nargin < 1 || isempty(daeFile)
    daeFile = fullfile(fileparts(fileparts(mfilename('fullpath'))),'data','human_male_175','exports.dae');
end
parse(p,varargin{:});  o = p.Results;
cacheFile = o.Cache;
if isempty(cacheFile), cacheFile = fullfile(fileparts(daeFile),'human_mesh_cache.mat'); end
if ~o.Rebuild && isfile(cacheFile)
    d = dir(daeFile);  c = dir(cacheFile);
    if c.datenum >= d.datenum
        S = load(cacheFile,'M');
        if isfield(S.M,'TargetTris') && S.M.TargetTris == o.TargetTris, M = S.M; return; end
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
    if any(strcmp(parts(i).name,{'eyebrow009'})), fr = 1; end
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

M = struct('Source',daeFile,'License','CC0 (MakeHuman 1.2 çıktısı)','Rc',Rc,'TargetTris',o.TargetTris, ...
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
% UV ile dokudan köşe rengi: her köşe için kendisine değen üçgen köşelerinin doku rengi ortalaması.
% Saydam (alfa < 0.5) piksellerde parçanın opak ortalama rengi kullanılır. Doku 512 px'e indirilir (yumuşatma).
[I, ~, Al] = imread(texFile);
I = im2double(I);  if size(I,3) == 1, I = repmat(I,1,1,3); end
if isempty(Al), Al = ones(size(I,1),size(I,2)); else, Al = im2double(Al); end
s = 512/max(size(I,1),size(I,2));
if s < 1, I = imresize(I,s,'box');  Al = imresize(Al,s,'box'); end
[h, w, ~] = size(I);
op = Al > 0.5;  if ~any(op(:)), op(:) = true; end
mc = [mean(I(:,:,1).*op,'all') mean(I(:,:,2).*op,'all') mean(I(:,:,3).*op,'all')]/mean(op(:));
uv = UV(:, FT(:));                                              % köşe başına
col = min(w, max(1, round(mod(uv(1,:),1)*(w-1)) + 1));
row = min(h, max(1, round((1 - mod(uv(2,:),1))*(h-1)) + 1));
li = sub2ind([h w], row, col);
c = [I(li) ; I(li + h*w) ; I(li + 2*h*w)]';
a = Al(li)';
c(a < 0.5,:) = repmat(mc, nnz(a < 0.5), 1);
vi = F(:);
C = zeros(nV,3);
for k = 1:3, C(:,k) = accumarray(vi, c(:,k), [nV 1], @mean, NaN); end
bad = any(isnan(C),2);  C(bad,:) = repmat(mc, nnz(bad), 1);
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
