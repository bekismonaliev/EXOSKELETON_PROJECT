function varargout = Human_Mesh_Rig(op, varargin)
%HUMAN_MESH_RIG  MakeHuman mesh'ini simülasyon iskeletine bağlar ve linear blend skinning ile poz verir (10.12.2026).
%   R = Human_Mesh_Rig('rig', M, B, D, X)     M: Human_Mesh_Import, B: OpenSim_Body_Model, D: Human_Parameters,
%                                            X: Exo_Parameters (manşet/çubuk yerleşimi için, isteğe bağlı)
%   T = Human_Mesh_Rig('frames', R, pel, q, trunkRel, trunkWorld)
%                                            13 segmentin dünya dönüşümleri (4x4xS); pel = [x; z; eğim]
%   [V, VN] = Human_Mesh_Rig('pose', R, T)  derinin köşeleri (N x 3) ve köşe normalleri (alan ağırlıklı)
%
%   Eksenler (Exo_Scene ile aynı): X ileri, Y sol, Z yukarı. Simülasyon segment çerçeveleri:
%     pelvis = translate([x 0 z])*Ry(-eğim); uyluk = pelvis*translate([0 ±hz 0])*Ry(-q_kalça);
%     baldır = uyluk*translate([0 0 -Lt])*Ry(+q_diz); ayak = baldır*translate([0 0 -Ls])*Ry(-q_bilek).
%   Her segment için C_s: mesh bind pose -> segment yerel çerçevesi (öteleme, hizalama dönmesi, ölçek).
%     Uyluk/baldır: kemik ekseni (kalça->diz, diz->bilek) düşey -Z'ye hizalanır (bind pose'daki A duruşu
%     kaldırılır), eksenel ölçek = Lt/L_mesh, Ls/L_mesh (simülasyon uzunlukları birebir).
%     Ayak: yalnız sapma (toe-out) kaldırılır; taban -> B.soleZ, topuk-parmak uzunluğu -> B.mtpX+0.04-B.heelX.
%     Pelvis/gövde/kollar: tek C_p (boy ölçeği sc; en/derinlik ölçeği sc*g).
%   Ölçekler: sc = D.Height / mesh boyu; g = sqrt((D.Mass/D.Height)/(75/1.75)) (kesit alanı ~ kütle/boy;
%   75 kg/1.75 m mesh'in varsayılan karşılığı sayıldı; VARSAYIMSAL, yalnız görsel). Kütle ve atalet etkilenmez.
%   Gövde eğimi iki segmente bölünür (alt %50, üst %50). Kollar yalnız görsel: A duruşundan yanlara indirilir,
%   salınım = 0.5*(karşı kalça - aynı kalça), gövde öne eğilince kollar gövdeye göre öne döner (düşey sarkar).

switch lower(op)
    case 'rig',    varargout{1} = rig(varargin{:});
    case 'frames', varargout{1} = frames(varargin{:});
    case 'pose',   [varargout{1:max(1,nargout)}] = pose(varargin{:});
    otherwise, error('Human_Mesh_Rig:op','Bilinmeyen işlem: %s',op);
end
end

% =============================================================================================
function R = rig(M, B, D, X)
if nargin < 4, X = struct('LateralOffset',0.09); end
J = @(n) M.heads(strcmp(M.joints,n),:)';
seg = @(n) find(strcmp(M.segNames,n));
V = vertcat(M.parts.V);  W = vertcat(M.parts.Wseg);  C = vertcat(M.parts.C);
Fc = cell(numel(M.parts),1);  off = 0;  pid = zeros(size(V,1),1);
for i = 1:numel(M.parts)
    Fc{i} = M.parts(i).F + off;  pid(off+(1:size(M.parts(i).V,1))) = i;  off = off + size(M.parts(i).V,1);
end
F = vertcat(Fc{:});
isShoe = startsWith(reshape({M.parts(pid).name},[],1),'shoes');
iBase = find(strcmp({M.parts.name},'base'));
soleMesh = min(V(isShoe,3));
Hmesh = max(M.parts(iBase).V(:,3)) - soleMesh;
sc = D.Height/Hmesh;
g = min(1.35, max(0.8, sqrt((D.Mass/D.Height)/(75/1.75))));

% --- pelvis/gövde/kollar: ortak C_p ---
hR = J('upperleg01_R');  hL = J('upperleg01_L');  m = (hR + hL)/2;
Sp = diag([sc*g sc*g sc 1]);
Cp = Sp*tr(-m);
hz = abs(hR(2) - m(2))*sc*g;
S = numel(M.segNames);  Cs = repmat(eye(4),1,1,S);
for n = {'pelvis','spineLow','spineUp','upperarm_R','forearm_R','upperarm_L','forearm_L'}
    Cs(:,:,seg(n{1})) = Cp;
end
% --- bacaklar ---
sides = 'RL';
info = struct();
for k = 1:2
    sd = sides(k);
    h = J(['upperleg01_' sd]);  kn = J(['lowerleg01_' sd]);  a = J(['foot_' sd]);  to = J(['toe1-1_' sd]);
    Rt = alignTo(kn - h, [0;0;-1]);
    Cs(:,:,seg(['thigh_' sd])) = diag([sc*g sc*g B.Lt/norm(kn-h) 1])*rot4(Rt)*tr(-h);
    Rs = alignTo(a - kn, [0;0;-1]);
    Cs(:,:,seg(['shank_' sd])) = diag([sc*g sc*g B.Ls/norm(a-kn) 1])*rot4(Rs)*tr(-kn);
    % ayak: sapma kaldırılır, taban ve uzunluk simülasyon ayağına
    yaw = atan2(to(2)-a(2), to(1)-a(1));
    Rf = [cos(-yaw) -sin(-yaw) 0; sin(-yaw) cos(-yaw) 0; 0 0 1];
    fs = seg(['foot_' sd]);
    vf = (Rf*(V(W(:,fs) > 0.5 & isShoe,:)' - a))';
    sz = -B.soleZ/(a(3) - min(vf(:,3) + a(3)));
    sx = (B.mtpX + 0.04 - B.heelX)/(max(vf(:,1)) - min(vf(:,1)));
    Cs(:,:,fs) = diag([sx sc*g sz 1])*rot4(Rf)*tr(-a);
    info.(['footHeel_' sd]) = sx*min(vf(:,1));  info.(['footToe_' sd]) = sx*max(vf(:,1));
    info.(['abduction_deg_' sd]) = acosd(-(kn(3)-h(3))/norm(kn-h));
    info.(['toeOut_deg_' sd]) = yaw*180/pi;
end
% --- gövde ve kol pivotları (C_p uzayında) ---
P = @(n) Cp(1:3,:)*[J(n);1];
R = struct('V0',[V ones(size(V,1),1)],'F',F,'C',C,'W',W,'Cs',Cs,'segNames',{M.segNames},'part',pid, ...
    'partNames',{{M.parts.name}},'sc',sc,'g',g,'hz',hz,'Lt',B.Lt,'Ls',B.Ls,'Hmesh',Hmesh,'info',info);
R.pivLow = P('spine04');  R.pivUp = P('spine02');
for k = 1:2
    sd = sides(k);
    R.(['sho_' sd]) = P(['upperarm01_' sd]);  R.(['elb_' sd]) = P(['lowerarm01_' sd]);
    u = R.(['elb_' sd]) - R.(['sho_' sd]);
    ab = atan2(abs(u(2)), -u(3));                      % kolun düşeyden yana açısı (bind)
    R.(['armAdd_' sd]) = (ab - 6*pi/180) * (2*(sd=='R')-1);   % sağ: +X ekseni etrafında
    fa = P(['wrist_' sd]) - R.(['elb_' sd]);
    R.(['elbAxis_' sd]) = unit(cross(u, [1;0;0]));
    R.(['foreBind_' sd]) = fa;
end
R.order = M.segNames;
% --- dış iskelet yerleşimi: manşet (elips) ve çubuk yanal ofseti, segment yerel çerçevesinde ---
dom = dominant(W);
legs = {'thigh',0.45,B.Lt; 'shank',0.40,B.Ls};
for k = 1:2
    sd = sides(k);  sgn = 2*(sd=='L') - 1;                       % dış yan: sağ -Y, sol +Y
    for L = 1:2
        s = seg([legs{L,1} '_' sd]);
        vl = (Cs(1:3,:,s)*R.V0(dom == s,:)')';
        zc = -legs{L,2}*legs{L,3};
        sl = vl(abs(vl(:,3) - zc) < 0.025,:);                     % manşet yüksekliği 50 mm
        R.cuff.([legs{L,1} '_' sd]) = cuffProfile(sl(:,1:2), zc, 0.004);
        band = vl(vl(:,3) < -0.05*legs{L,3} & vl(:,3) > -0.95*legs{L,3},:);
        R.barY.([legs{L,1} '_' sd]) = sgn*max(X.LateralOffset, max(sgn*band(:,2)) + 0.020);   % çubuk yarı genişliği 10 mm + 10 mm boşluk
    end
end
vp = (Cp(1:3,:)*R.V0(dom == seg('pelvis'),:)')';
bk = vp(vp(:,3) > 0.0 & vp(:,3) < 0.12,:);
R.pelvisBackX = min(bk(:,1));                               % kemer bunun arkasına (dışına) konur
R.pelvisHalfY = max(abs(bk(:,2)));
R.soleZ = B.soleZ;
end

% =============================================================================================
function T = frames(R, pel, q, trunkRel, trunkWorld)
% pel = [x; z; eğim], q = 6x1 [kalça R; diz R; bilek R; kalça L; diz L; bilek L]
S = numel(R.segNames);  T = repmat(eye(4),1,1,S);
id = @(n) find(strcmp(R.segNames,n));
Tp = tr([pel(1);0;pel(2)])*ry(-pel(3));
T(:,:,id('pelvis')) = Tp;
Tl = Tp*about(ry(-0.5*trunkRel), R.pivLow);
Tu = Tl*about(ry(-0.5*trunkRel), R.pivUp);
T(:,:,id('spineLow')) = Tl;  T(:,:,id('spineUp')) = Tu;
sides = 'RL';  ys = [-1 1];
for k = 1:2
    sd = sides(k);  j = 3*(k-1);
    Tt = Tp*tr([0; ys(k)*R.hz; 0])*ry(-q(j+1));
    Ts = Tt*tr([0;0;-R.Lt])*ry(q(j+2));
    Tf = Ts*tr([0;0;-R.Ls])*ry(-q(j+3));
    T(:,:,id(['thigh_' sd])) = Tt;  T(:,:,id(['shank_' sd])) = Ts;  T(:,:,id(['foot_' sd])) = Tf;
    % kol: karşı bacakla salınım; gövde öne eğilince kol gövdeye göre öne döner (eğimin %90'ı),
    % böylece yerçekimiyle düşeye yakın sarkar (gövdeyle katı dönseydi geriye kalkardı)
    jc = 3*(2-k);
    sw = 0.5*(q(jc+1) - q(j+1)) + 0.9*trunkWorld;
    Ta = Tu*about(ry(-sw)*rx(R.(['armAdd_' sd])), R.(['sho_' sd]));
    ax = R.(['elbAxis_' sd]);
    fl = 0.25 + 0.3*max(0, 0.5*(q(jc+1) - q(j+1)));
    T(:,:,id(['upperarm_' sd])) = Ta;
    T(:,:,id(['forearm_' sd])) = Ta*about(axang(ax, fl), R.(['elb_' sd]));
end
end

function [V, VN] = pose(R, T)
V = zeros(size(R.V0,1),3);
for s = 1:size(T,3)
    w = R.W(:,s);  nz = w > 0;
    if ~any(nz), continue; end
    Ms = T(:,:,s)*R.Cs(:,:,s);
    V(nz,:) = V(nz,:) + w(nz).*(R.V0(nz,:)*Ms(1:3,:)');
end
if nargout > 1
    F = R.F;  N = cross(V(F(:,2),:) - V(F(:,1),:), V(F(:,3),:) - V(F(:,1),:));
    VN = zeros(size(V));
    for c = 1:3, VN(:,c) = accumarray(F(:), repmat(N(:,c),3,1), [size(V,1) 1]); end
end
end

% =============================================================================================
function cf = cuffProfile(xy, zc, gap)
% Manşet kesiti: deri kesitinin dışbükey zarfı, merkezden radyal olarak 'gap' kadar dışa (72 açı).
% Zarf dışbükey olduğundan radyal öteleme deriyi içerir (batma yok); temas boşluğu ~gap.
k = convhull(xy(:,1), xy(:,2));  P = xy(k,:);
c0 = mean(P(1:end-1,:),1);
u = linspace(0,1,40)';  Q = [];
for i = 1:size(P,1)-1, Q = [Q; P(i,:) + u.*(P(i+1,:) - P(i,:))]; end %#ok<AGROW>
th = atan2(Q(:,2)-c0(2), Q(:,1)-c0(1));  rr = hypot(Q(:,1)-c0(1), Q(:,2)-c0(2));
nb = 72;  edges = linspace(-pi, pi, nb+1);  b = discretize(th, edges);
r = accumarray(b, rr, [nb 1], @max, NaN);
ok = ~isnan(r);  thc = (edges(1:end-1) + edges(2:end))'/2;
r(~ok) = interp1([thc(ok)-2*pi; thc(ok); thc(ok)+2*pi], [r(ok); r(ok); r(ok)], thc(~ok));
cf = struct('c',c0,'z',zc,'th',thc,'r',r + gap);
end

function d = dominant(W), [~, d] = max(W,[],2); end
function A = tr(p), A = eye(4); A(1:3,4) = p(:); end
function A = rot4(Rm), A = eye(4); A(1:3,1:3) = Rm; end
function A = ry(b), c = cos(b); s = sin(b); A = [c 0 s 0; 0 1 0 0; -s 0 c 0; 0 0 0 1]; end
function A = rx(b), c = cos(b); s = sin(b); A = [1 0 0 0; 0 c -s 0; 0 s c 0; 0 0 0 1]; end
function A = about(Rm4, p), A = tr(p)*Rm4*tr(-p); end
function u = unit(v), u = v/norm(v); end
function A = axang(a, th)
a = unit(a);  K = [0 -a(3) a(2); a(3) 0 -a(1); -a(2) a(1) 0];
A = rot4(eye(3) + sin(th)*K + (1-cos(th))*K*K);
end
function Rm = alignTo(u, v)
% u'yu v'ye götüren en küçük dönme
u = unit(u);  v = unit(v);  c = dot(u,v);  w = cross(u,v);  s = norm(w);
if s < 1e-9, Rm = eye(3); return; end
K = [0 -w(3) w(2); w(3) 0 -w(1); -w(2) w(1) 0]/s;  th = atan2(s,c);
Rm = eye(3) + sin(th)*K + (1-cos(th))*K*K;
end
