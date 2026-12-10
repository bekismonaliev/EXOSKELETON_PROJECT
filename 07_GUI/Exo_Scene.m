function varargout = Exo_Scene(op, varargin)
%EXO_SCENE  M4 arayüzünün 3B sahnesi: yarı saydam insan + dış iskelet (pelvis + iki bacak) (10.12.2026).
%   F = Exo_Scene('prepare', R, D)        simülasyon sonucundan animasyon kareleri (simüle edilen q kullanılır)
%   H = Exo_Scene('build', ax, F)          sahneyi kurar (hgtransform hiyerarşisi: pelvis -> uyluk -> baldır -> ayak)
%   Exo_Scene('frame', H, F, k)            k. kareyi çizer (zemin/koşu bandı ve kamera dahil)
%   Exo_Scene('visible', H, showHuman, showExo)
%   Çizim eksenleri: X ileri, Y sola, Z yukarı (Simscape: x ileri, y yukarı, z sağa).
%   Yürüme: koşu bandı görünümü (pelvis veride neredeyse yerinde; zemin çizgileri bant hızıyla kayar,
%   bant hızı duruş fazındaki ayak hızından tahmin edilir). Merdiven: pelvis Motion_Library yolundan ilerler,
%   basamaklar Motion_Library tanımından (rise/tread). Dış iskelet ölçüleri Exo_Parameters (VARSAYIMSAL).

switch lower(op)
    case 'prepare', varargout{1} = prepare(varargin{:});
    case 'build',   varargout{1} = build(varargin{:});
    case 'frame',   frame(varargin{:});
    case 'visible'
        [H, sh, se] = varargin{1:3};
        set(H.human, 'Visible', onoff(sh));  set(H.exo, 'Visible', onoff(se));
    otherwise, error('Exo_Scene:op','Bilinmeyen işlem: %s',op);
end
end

% =============================================================================================
function F = prepare(R, D)
name = regexprep(char(string(R.Motion)),'^(?i)ml_','');
if any(strcmpi(name,{'OpenSim_Gait2354','OpenSim Yürüme'})), name = 'Yurume'; end
t = R.Time(:)';  N = numel(t);
B = OpenSim_Body_Model(D);  X = Exo_Parameters(B);
P = Motion_Library('pelvis', ['ML_' name], t, D);
[~,~,~,info] = Motion_Library('sample', ['ML_' name], t, D);
F = struct('Name',name,'t',t,'N',N,'B',B,'X',X,'D',D,'q',R.Q,'pel',P([1 2 3],:));
F.trunkRel = -info.TrunkForwardDeg*pi/180 - P(3,:);         % gövde, pelvise göre (CCW +)
F.hz = 0.0855522*B.LengthScale;                             % kalça yarı aralığı (Simscape modeliyle aynı)
% Ayak tabanı noktaları (dünya, Simscape düzlemi x-y)
[F.heel, F.toe, F.ankle] = fk(F);
switch name
    case 'Yurume'
        F.Floor = 'treadmill';
        F.floorZ = min([F.heel(:); F.toe(:)]);
        % bant hızı: duruştaki ayağın (zemine 1.5 cm'den yakın) geriye doğru hızı
        v = [];
        for s = 1:2
            ax = F.ankle(2*s-1,:);  dx = gradient(ax, t);
            onG = min(F.heel(2*s,:), F.toe(2*s,:)) < F.floorZ + 0.015;
            v = [v -dx(onG)]; %#ok<AGROW>
        end
        F.beltSpeed = median(v(v > 0));  if isempty(F.beltSpeed) || ~isfinite(F.beltSpeed), F.beltSpeed = 1.2; end
    case {'Merdiven_Cikma','Merdiven_Inme'}
        F.Floor = 'stairs';
        M = Motion_Library('build', name, D);
        F.rise = M.Def.rise;  F.tread = M.Def.tread;
        % Basamaklar Motion_Library REFERANS ayak temas noktalarından (Karar 10.12.2026): duruş = destek > 0.5.
        % 1) duruştaki ayak orta noktası ve taban yüksekliğinden kaba konum (dairesel ortalama),
        % 2) kenar ofseti ve yükseklik taraması: duruşta batma <= 1 cm ve salınımda ayak-kenar çakışması <= 1 mm
        %    olanlar içinde duruş boşluğu medyanı en küçük (ayak basamak yüzeyinde); yoksa ihlali en küçük olan.
        [qr,~,~,mi] = Motion_Library('sample', ['ML_' name], t, D);
        G = F;  G.q = qr;  [hr, tr] = fk(G);
        stn = mi.Support > 0.5;
        xa = [];  zl = [];
        for s = 1:2
            r = 2*s-1;  k = stn(s,:);
            xa = [xa (hr(r,k) + tr(r,k))/2];  zl = [zl min(hr(r+1,k), tr(r+1,k))]; %#ok<AGROW>
        end
        x0 = F.tread*angle(mean(exp(1i*2*pi*xa/F.tread)))/(2*pi);
        kk = round((xa - x0)/F.tread);
        x0 = median(xa - kk*F.tread);  z0 = median(zl - kk*F.rise);
        [PX, PZ, ST] = solePoints(hr, tr, stn);
        best = inf;
        for ox = 0:0.005:F.tread-0.005
            for oz = -0.05:0.0025:0.05
                kq = floor((PX - (x0 - ox))/F.tread);  gq = min(PZ - (z0 + oz + kq*F.rise), [], 1);
                pen = max(0, -min(gq(ST)));  col = max(0, -min(gq(~ST)));  gap = max(0, median(gq(ST)));
                if pen <= 0.01 && col <= 0.001, J = abs(median(gq(ST)));   % ölçüt sağlanıyor: taban yüzeye en yakın
                else, J = 1 + max(pen, col) + 0.5*gap; end
                if J < best, best = J;  F.stairX0 = x0 - ox;  F.floorZ = z0 + oz;  F.stairCheck = [pen col gap]; end
            end
        end
        F.stairPenetration = F.stairCheck(1);               % [duruş batma, salınım çakışma, duruş boşluk medyanı] m
        F.stance = stn;
    otherwise
        F.Floor = 'flat';
        F.floorZ = min([F.heel(:); F.toe(:)]);
end
end

function [PX, PZ, ST] = solePoints(heel, toe, stn)
% Her iki ayağın taban çizgisinde 25 nokta (topuk -> parmak); ST: o noktanın ayağı duruşta mı
u = linspace(0,1,25)';  PX = [];  PZ = [];  ST = [];
for s = 1:2
    r = 2*s-1;
    PX = [PX heel(r,:) + u.*(toe(r,:) - heel(r,:))];  PZ = [PZ heel(r+1,:) + u.*(toe(r+1,:) - heel(r+1,:))]; %#ok<AGROW>
    ST = [ST stn(s,:)]; %#ok<AGROW>
end
ST = logical(ST);
end

function [heel, toe, ank] = fk(F)
% 2B ileri kinematik; satırlar [R_x; R_y; L_x; L_y]
B = F.B;  N = F.N;  heel = zeros(4,N);  toe = heel;  ank = heel;
for s = 1:2
    j = 3*(s-1);
    bt = F.q(j+1,:) + F.pel(3,:);  bs = bt - F.q(j+2,:);  bf = bs + F.q(j+3,:);
    kx = F.pel(1,:) + B.Lt*sin(bt);  ky = F.pel(2,:) - B.Lt*cos(bt);
    axx = kx + B.Ls*sin(bs);         ayy = ky - B.Ls*cos(bs);
    r = 2*s-1;
    ank(r,:) = axx;  ank(r+1,:) = ayy;
    heel(r,:) = axx + cos(bf)*B.heelX - sin(bf)*B.soleZ;  heel(r+1,:) = ayy + sin(bf)*B.heelX + cos(bf)*B.soleZ;
    toe(r,:)  = axx + cos(bf)*(B.mtpX+0.04) - sin(bf)*B.soleZ;  toe(r+1,:) = ayy + sin(bf)*(B.mtpX+0.04) + cos(bf)*B.soleZ;
end
end

% =============================================================================================
function H = build(ax, F)
cla(ax);  hold(ax,'on');
B = F.B;  X = F.X;  sc = F.D.Height/1.75;
skin = [0.94 0.78 0.66];  pants = [0.32 0.37 0.52];  shirt = [0.55 0.66 0.82];  shoe = [0.14 0.14 0.17];
metal = X.Color;  motor = X.MotorColor;  cuff = [0.20 0.50 0.85];  aH = 0.35;
H = struct('human',gobjects(0),'exo',gobjects(0),'ax',ax);
H.pel = hgtransform('Parent',ax);
% --- insan: pelvis, gövde, baş, kollar ---
H.human(end+1) = ellip(H.pel,[-0.01 0 0.05],[0.11 F.hz+0.07 0.10]*[sc 0 0;0 1 0;0 0 sc],pants,aH);
H.tor = hgtransform('Parent',H.pel);
H.tor.UserData = [B.backRel(1) 0 B.backRel(2)];
Lto = 0.50*sc;
H.human(end+1) = tube(H.tor,[0 0 0],-Lto,0.13*sc,0.15*sc,shirt,aH);
H.human(end+1) = ellip(H.tor,[0 0 Lto+0.13*sc],[0.10 0.085 0.115]*sc,skin,aH);
for yy = [-1 1]
    H.human(end+1) = tube(H.tor,[0 yy*(0.19*sc) Lto-0.03],0.55*sc,0.045*sc,0.035*sc,shirt,aH);
end
% --- dış iskelet: pelvis kemeri + kalça aktüatörleri + bel kutusu ---
wy = F.hz + X.LateralOffset;
H.exo(end+1) = box(H.pel,[-0.15 -0.10],[-wy wy],[0.02 0.10],metal,1);
H.exo(end+1) = box(H.pel,[-0.22 -0.15],[-0.12 0.12],[0.00 0.16],[0.20 0.25 0.35],1);   % batarya/elektronik
sides = [-1 1];                                              % R: -Y, L: +Y
for s = 1:2
    y0 = sides(s)*F.hz;  yo = sides(s)*X.LateralOffset;
    th = hgtransform('Parent',H.pel);  sh = hgtransform('Parent',th);  ft = hgtransform('Parent',sh);
    th.UserData = [0 y0 0];  sh.UserData = [0 0 -B.Lt];  ft.UserData = [0 0 -B.Ls];
    H.th(s) = th;  H.sh(s) = sh;  H.ft(s) = ft;
    % insan bacağı (bacak çerçevesinde: Y = 0 bacak ekseni; çerçeve zaten [0 y0 0] ötelenmiş)
    H.human(end+1) = tube(th,[0 0 0],B.Lt,0.075*sc,0.075*sc,pants,aH);
    H.human(end+1) = tube(sh,[0 0 0],B.Ls,0.05*sc,0.05*sc,pants,aH);
    H.human(end+1) = box(ft,[B.heelX B.mtpX+0.04],[-0.045 0.045],[B.soleZ -0.02],shoe,0.6);
    % yuvarlak uçlar (Simscape görünümüyle aynı): kalça, diz, bilek küreleri
    H.human(end+1) = ellip(th,[0 0 0],[1 1 1]*0.075*sc,pants,aH);
    H.human(end+1) = ellip(sh,[0 0 0],[1 1 1]*0.05*sc,pants,aH);
    H.human(end+1) = ellip(ft,[0 0 0],[1 1 1]*0.045*sc,skin,aH);
    % dış iskelet: dış yanda çubuklar (yo), manşetler, aktüatörler, ayak plakası
    H.exo(end+1) = cylY(H.pel,[0 y0+yo 0],0.05,0.05,motor);                 % kalça aktüatörü (pelvis çerçevesi)
    H.exo(end+1) = box(th,[-0.015 0.015],yo+[-0.01 0.01],[-B.Lt 0],metal,1);
    H.exo(end+1) = cuffRing(th,[0 0 -0.45*B.Lt],0.087*sc,0.05,cuff);
    H.exo(end+1) = cylY(sh,[0 yo 0],0.045,0.05,motor);                      % diz aktüatörü
    H.exo(end+1) = box(sh,[-0.015 0.015],yo+[-0.01 0.01],[-B.Ls 0],metal,1);
    H.exo(end+1) = cuffRing(sh,[0 0 -0.40*B.Ls],0.062*sc,0.05,cuff);
    H.exo(end+1) = cylY(ft,[0 yo 0],0.04,0.045,motor);                      % bilek aktüatörü
    H.exo(end+1) = box(ft,[B.heelX B.mtpX],[-0.055 0.055],B.soleZ+[-0.012 0],metal,1);
    H.exo(end+1) = box(ft,[-0.015 0.015],yo+[-0.01 0.01],[B.soleZ 0],metal,1);
end
% --- zemin ---
H.floor = hgtransform('Parent',ax);  H.lines = gobjects(0);
fz = F.floorZ;
switch F.Floor
    case 'treadmill'
        box(H.floor,[-1.0 1.0],[-0.45 0.45],[fz-0.06 fz-0.002],[0.18 0.18 0.20],1);
        box(H.floor,[-1.1 1.1],[-0.55 -0.45],[fz-0.10 fz+0.03],[0.55 0.57 0.60],1);
        box(H.floor,[-1.1 1.1],[0.45 0.55],[fz-0.10 fz+0.03],[0.55 0.57 0.60],1);
        H.lineX = -1:0.2:1;
        for i = 1:numel(H.lineX)
            H.lines(i) = plot3(ax,[0 0],[-0.45 0.45],[fz fz],'-','Color',[0.75 0.75 0.78],'LineWidth',2);
        end
    case 'stairs'
        nS = ceil((max(F.pel(1,:)) + 1.2)/F.tread) + 3;  zb = min(0, nS*F.rise) + fz - 0.3;
        for k = -3:nS
            x0 = F.stairX0 + k*F.tread;  zt = fz + k*F.rise;
            box(H.floor,[x0 x0+F.tread],[-0.6 0.6],[zb zt],[0.72 0.70 0.66],1);
        end
    otherwise
        box(H.floor,[-1.2 1.2],[-0.7 0.7],[fz-0.05 fz],[0.72 0.72 0.70],1);
end
axis(ax,'equal');  grid(ax,'on');  view(ax,[-38 16]);
xlabel(ax,'x ileri (m)');  ylabel(ax,'y sol (m)');  zlabel(ax,'z (m)');
light(ax,'Position',[1 -2 3]);  light(ax,'Position',[-2 2 2]);  lighting(ax,'gouraud');
H.zlim = [fz-0.15, max(F.pel(2,:)) + 0.95*sc];
H.F = F;
end

function frame(H, F, k)
k = max(1, min(F.N, k));
p = F.pel(:,k);
H.pel.Matrix = makehgtform('translate',[p(1) 0 p(2)],'yrotate',-p(3));
H.tor.Matrix = makehgtform('translate',H.tor.UserData,'yrotate',-F.trunkRel(k));
for s = 1:2
    j = 3*(s-1);
    H.th(s).Matrix = makehgtform('translate',H.th(s).UserData,'yrotate',-F.q(j+1,k));
    H.sh(s).Matrix = makehgtform('translate',H.sh(s).UserData,'yrotate', F.q(j+2,k));
    H.ft(s).Matrix = makehgtform('translate',H.ft(s).UserData,'yrotate',-F.q(j+3,k));
end
switch F.Floor
    case 'treadmill'                                       % bant çizgileri geriye kayar
        sp = 0.2;  off = mod(-F.beltSpeed*F.t(k), sp);
        for i = 1:numel(H.lines)
            x = -1 + mod(H.lineX(i) + 1 + off, 2);
            set(H.lines(i),'XData',[x x] + 0*p(1));
        end
        cx = 0;
    otherwise
        cx = p(1);
end
zl = H.zlim;
if strcmp(F.Floor,'stairs')                             % merdivende kamera pelvisle iner/çıkar; alt sınır ayaktan
    zl = [min([F.heel([2 4],k); F.toe([2 4],k)]) - 0.40, p(2) + H.zlim(2) - max(F.pel(2,:))];
end
set(H.ax,'XLim',cx + [-0.9 0.9],'YLim',[-0.7 0.7],'ZLim',zl);
end

% =============================================================================================
function h = tube(par, base, len, r1, r2, col, alp)
% Taban 'base' noktasından -Z yönünde 'len' boyunca konik tüp (len < 0 -> yukarı)
[xc, yc, zc] = cylinder([r1 r2], 20);
h = surface(xc + base(1), yc + base(2), base(3) - zc*len, 'Parent', par, 'FaceColor', col, ...
    'EdgeColor', 'none', 'FaceAlpha', alp, 'FaceLighting', 'gouraud', 'AmbientStrength', 0.5);
end
function h = ellip(par, c, r, col, alp)
if ~isvector(r), r = diag(r)'; end
[x, y, z] = sphere(16);
h = surface(c(1) + r(1)*x, c(2) + r(2)*y, c(3) + r(3)*z, 'Parent', par, 'FaceColor', col, ...
    'EdgeColor', 'none', 'FaceAlpha', alp, 'FaceLighting', 'gouraud', 'AmbientStrength', 0.5);
end
function h = box(par, xr, yr, zr, col, alp)
[V, Fc] = deal([xr(1) yr(1) zr(1); xr(2) yr(1) zr(1); xr(2) yr(2) zr(1); xr(1) yr(2) zr(1); ...
               xr(1) yr(1) zr(2); xr(2) yr(1) zr(2); xr(2) yr(2) zr(2); xr(1) yr(2) zr(2)], ...
               [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8]);
h = patch('Parent', par, 'Vertices', V, 'Faces', Fc, 'FaceColor', col, 'EdgeColor', 'none', ...
    'FaceAlpha', alp, 'FaceLighting', 'flat', 'AmbientStrength', 0.5);
end
function h = cylY(par, c, r, w, col)
% Y ekseni boyunca disk biçimli aktüatör
[xc, yc, zc] = cylinder(r, 20);
h = surface(c(1) + xc, c(2) + (zc - 0.5)*w*sign(c(2) + eps), c(3) + yc, 'Parent', par, 'FaceColor', col, ...
    'EdgeColor', 'none', 'FaceLighting', 'gouraud', 'AmbientStrength', 0.5);
end
function h = cuffRing(par, c, r, hgt, col)
[xc, yc, zc] = cylinder(r, 24);
h = surface(c(1) + xc, c(2) + yc, c(3) + (zc - 0.5)*hgt, 'Parent', par, 'FaceColor', col, ...
    'EdgeColor', 'none', 'FaceAlpha', 0.9, 'FaceLighting', 'gouraud');
end
function s = onoff(tf), if tf, s = 'on'; else, s = 'off'; end, end
