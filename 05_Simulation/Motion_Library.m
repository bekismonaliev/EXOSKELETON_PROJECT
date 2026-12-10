function varargout = Motion_Library(op, varargin)
%MOTION_LIBRARY  Beş hareket için tek arayüz (M2, 10.12.2026).
%
%   [q,dq,tau_bio,info] = Motion_Library('sample', ad, t)        geçerli profil (varsayılan 1.75 m, 75 kg)
%   [q,dq,tau_bio,info] = Motion_Library('sample', ad, t, D)     profil D (Human_Parameters)
%   Motion_Library('profile', D)      geçerli profili ayarlar (Motion_Generator 'ML_' hareketleri bunu kullanır)
%   T = Motion_Library('list')        hareket listesi, periyot ve kaynaklar
%   M = Motion_Library('build', ad, D) iç model (önbellekli)
%   P = Motion_Library('pelvis', ad, t, D) kalça merkezi yolu + pelvis eğimi ve türevleri (9xN, M3 Simscape)
%   Motion_Library('clear')
%
%   Hareket adları (Türkçe karakterli, boşluklu ya da 'ML_' önekli yazılabilir):
%     Yurume, Merdiven_Cikma, Merdiven_Inme, Comelme, One_Egilme
%   Çıkış sırası ve birimleri proje ile aynı: [Hip_R; Knee_R; Ankle_R; Hip_L; Knee_L; Ankle_L],
%   q rad, dq rad/s, tau_bio N·m (POZİTİF = açıyı artıran yön; kalça/diz +fleksiyon, bilek +dorsifleksiyon).
%   info: Period, Pelvis (kalça merkezi yolu [x;z] m, pelvis öne eğimi deg), TrunkDeg, Support [sağ;sol],
%         CoPrel (bileğe göre CoP x, m), Source, TauSource.
%
%   Yöntem ve kaynaklar: docs/M2_Motion_Library.md. Özet:
%     Yurume        : OpenSim gait2354 IK + Inverse Dynamics (OpenSim_Reference_Loader).
%     Merdiven_*    : legacy/Human_exoskeleton_hil.m geometrik ters kinematiği (stairAngles/ik2), basamak
%                     17 x 29 cm (Riener ve ark. 2002 geometrilerinden biri); tau_bio = Sagittal_Inverse_Dynamics.
%     Comelme       : en alt nokta açıları Endo ve ark. 2020 (J Phys Ther Sci 32:391) Tablo 1, sağ taraf;
%                     ayaklar düz; tau_bio = Sagittal_Inverse_Dynamics (iki ayak eşit yük).
%     One_Egilme    : dizler düz (stoop); pelvis 53.0 deg ve lomber 60.2 deg (Tafazzol ve ark. 2014);
%                     uyluk açısı STATİK DENGEDEN çözülür (kütle merkezi ayakta duruştaki konumunda kalır).
%   Varsayımsal değerler (kaynağı olmayan): periyotlar ve merdiven sabitleri legacy demodan; eklemlerin
%   eşzamanlı (doğrusal) ölçeklenmesi; çift destekte yük aktarımı (smoothstep).

persistent CACHE PROF
if isempty(PROF), PROF = Human_Parameters(1.75,75); end
switch lower(op)
    case 'profile'
        PROF = varargin{1};
    case 'clear'
        CACHE = [];
    case 'list'
        names = {'Yurume';'Merdiven_Cikma';'Merdiven_Inme';'Comelme';'One_Egilme'};
        ref = OpenSim_Reference_Loader('load');
        P = [ref.Period; cellfun(@(n) defs(n).T, names(2:end))];
        src = cellfun(@(n) defs(n).Source, names, 'UniformOutput', false);
        varargout{1} = table(names, P, src, 'VariableNames', {'Hareket','Periyot_s','Kaynak'});
    case 'build'
        name = canon(varargin{1});
        if nargin >= 3 && ~isempty(varargin{2}), D = varargin{2}; else, D = PROF; end
        [M, CACHE] = getModel(CACHE, name, D);
        varargout{1} = M;
    case 'sample'
        name = canon(varargin{1});  t = varargin{2};
        if nargin >= 4 && ~isempty(varargin{3}), D = varargin{3}; else, D = PROF; end
        [M, CACHE] = getModel(CACHE, name, D);
        [varargout{1:max(nargout,1)}] = sampleModel(M, t(:)', D);
    case 'kin'
        % K = Motion_Library('kin', ad, t, D): segment açıları β, türevleri ve kalça merkezi yolu
        % (Sagittal_Inverse_Dynamics girdi biçimi). Yalnız sentetik hareketler (yürüme hariç).
        name = canon(varargin{1});  t = varargin{2};
        if nargin >= 4 && ~isempty(varargin{3}), D = varargin{3}; else, D = PROF; end
        [M, CACHE] = getModel(CACHE, name, D);
        if strcmp(M.Kind,'opensim'), error('Motion_Library:kin','kin yürüme için tanımlı değil'); end
        K = kinFromCoef(M, t(:)');
        ph = mod(t(:)', M.T);
        K.w = [interp1([M.tGrid M.T], [M.wGrid(1,:) M.wGrid(1,1)], ph); ...
               interp1([M.tGrid M.T], [M.wGrid(2,:) M.wGrid(2,1)], ph)];
        K.Body = M.Body;
        varargout{1} = K;
    case 'pelvis'
        % P = Motion_Library('pelvis', ad, t, D): kalça merkezi yolu ve pelvis eğimi, analitik türevlerle
        % (M3 Simscape pelvis sürücüsü). P 9xN = [x; y; β_p; dx; dy; dβ_p; ddx; ddy; ddβ_p] (m, rad; β_p CCW +).
        % Yürüme: OpenSim pelvis_tx/ty/tilt (Fourier) + R(β_p)·hipOff, profile ölçekli. 10.12.2026.
        name = canon(varargin{1});  t = varargin{2}(:)';
        if nargin >= 4 && ~isempty(varargin{3}), D = varargin{3}; else, D = PROF; end
        [M, CACHE] = getModel(CACHE, name, D);
        if strcmp(M.Kind,'opensim')
            B = OpenSim_Body_Model(D);  s = B.LengthScale;  h = B.hipOff(1:2);
            [th,dth,ddth] = fev(M.cTilt, t, M.T, M.H);
            [ox,dox,ddox] = fev(M.cTx, t, M.T, M.H);  [oy,doy,ddoy] = fev(M.cTy, t, M.T, M.H);
            ox = s*(ox + M.vx*t);  dox = s*(dox + M.vx);  ddox = s*ddox;
            oy = s*oy;  doy = s*doy;  ddoy = s*ddoy;
            c = cos(th);  sn = sin(th);
            Rh  = [c*h(1) - sn*h(2); sn*h(1) + c*h(2)];      % R(θ)h
            RSh = [-sn*h(1) - c*h(2); c*h(1) - sn*h(2)];     % R(θ)·S·h = dR/dθ·h
            P = [ox + Rh(1,:); oy + Rh(2,:); th; ...
                 dox + dth.*RSh(1,:); doy + dth.*RSh(2,:); dth; ...
                 ddox + ddth.*RSh(1,:) - dth.^2.*Rh(1,:); ddoy + ddth.*RSh(2,:) - dth.^2.*Rh(2,:); ddth];
        else
            K = kinFromCoef(M, t);
            P = [K.hip; K.bP; K.dhip; K.dbP; K.ddhip; K.ddbP];
        end
        varargout{1} = P;
    otherwise
        error('Motion_Library:op','Bilinmeyen işlem: %s',op);
end
end

% =============================================================================================
function n = canon(s)
s = lower(char(string(s)));
s = regexprep(s,'^ml_','');
s = strrep(strrep(strrep(strrep(strrep(strrep(s,'ü','u'),'ç','c'),'ö','o'),'ı','i'),'ğ','g'),'ş','s');
s = regexprep(s,'[\s\-]+','_');
map = {'yurume','Yurume'; 'opensim_gait2354','Yurume'; 'opensim_yurume','Yurume'; ...
       'merdiven_cikma','Merdiven_Cikma'; 'merdiven_inme','Merdiven_Inme'; ...
       'comelme','Comelme'; 'one_egilme','One_Egilme'};
k = find(strcmp(map(:,1),s),1);
if isempty(k), error('Motion_Library:name','Tanımsız hareket: %s',s); end
n = map{k,2};
end

function d = defs(name)
% Hareket tanımları. Kaynaklı değerler ve varsayımlar ayrı alanlarda.
switch name
    case 'Yurume'
        d = struct('T',[],'H',[],'Source','OpenSim gait2354 subject01 IK + ID (opensim-models)');
    case {'Merdiven_Cikma','Merdiven_Inme'}
        d = struct('T',1.4,'H',20,'Source', ...
            ['KALİBRE EDİLMİŞ PROFİL: legacy stairAngles/ik2 dalga biçimi, tepe açı ve momentler Riener 2002 + ' ...
             'Protopapadaki 2007 ortalamasına kalibre (Böhme 2022 Tablo A1/A2); basamak 17x29 cm; T=1.4 s legacy (varsayımsal)']);
        d.rise = 0.17;  d.tread = 0.29;  d.stance = 0.6;              % basamak: Riener 2002 17.0x29.0 cm
        d.trunkDeg = 8;  if strcmp(name,'Merdiven_Inme'), d.trunkDeg = 4; d.rise = -0.17; end  % legacy (varsayımsal)
        d.xsFrac = 0.6;                                               % duruş ayağı basış noktası / tread (legacy)
        % Kalibrasyon hedefleri: Riener 2002 ve Protopapadaki 2007 tepe değerlerinin ortalaması (yalnız biri
        % varsa o). Kaynak tablo: Böhme ve ark. 2022, Wearable Technologies 3:e5, DOI 10.1017/wtc.2022.1, Tablo A1-A2.
        % Açı (deg): kalça F, diz F, bilek PF, bilek DF.  Moment (N·m/kg): kalça F, kalça E, diz E, bilek PF.
        if strcmp(name,'Merdiven_Cikma')    % Riener / Protopapadaki
            d.cal = struct('hipF',mean([70 65]),'kneeF',mean([95 94]),'anklePF',mean([20 31]),'ankleDF',mean([12 11]), ...
                'mHipF',mean([0.20 0.76]),'mHipE',0.54,'mKneeE',mean([1.14 0.58]),'mAnklePF',1.26);
        else
            d.cal = struct('hipF',mean([43 40]),'kneeF',mean([95 91]),'anklePF',mean([20 40]),'ankleDF',mean([18 21]), ...
                'mHipF',mean([0.60 0.52]),'mHipE',mean([0.00 0.13]),'mKneeE',mean([1.35 0.40]),'mAnklePF',1.12);
        end
    case 'Comelme'
        d = struct('T',3.0,'H',6,'Source', ...
            'Endo 2020 Tablo 1 (sağ): kalça 124.6, diz 125.2, gövde 33.2 deg; bilek statik dengeden (Endo 25.9 karşılaştırma); T=3 s legacy (varsayımsal)');
        d.hipDeg = 124.6;  d.kneeDeg = 125.2;  d.ankleDeg = 25.9;  d.trunkDeg = 33.2;
    case 'One_Egilme'
        d = struct('T',3.0,'H',8,'Source', ...
            'Tafazzol 2014: pelvis 53.0, lomber 60.2 deg; diz 0 (stoop); uyluk statik dengeden; T=3 s legacy (varsayımsal)');
        d.pelvisDeg = 53.0;  d.lumbarDeg = 60.2;
end
end

function [M, CACHE] = getModel(CACHE, name, D)
key = sprintf('%s_%d_%d', name, round(1000*D.Height), round(1000*D.Mass));
if isstruct(CACHE) && isfield(CACHE,key), M = CACHE.(key); return; end
switch name
    case 'Yurume', M = buildWalk(D);
    otherwise,     M = buildSynthetic(name, D);
end
CACHE.(key) = M;
end

% =============================================================================================
function M = buildWalk(D)
ref = OpenSim_Reference_Loader('load');
M = struct('Name','Yurume','Kind','opensim','T',ref.Period,'T0',ref.T0);
d = defs('Yurume');  M.Source = d.Source;
M.TauSource = sprintf('OpenSim Inverse Dynamics, kütle %.1f kg''a ölçekli',D.Mass);
% Pelvis yolu (bilgi amaçlı): IK pelvis_tilt, pelvis_tx (doğrusal + Fourier), pelvis_ty
root = 'C:\Users\W11\Documents\opensim-models-master\Pipelines\Gait2354_Simbody';
[h,X] = readSto(fullfile(root,'OutputReference','subject01_walk1_ik.mot'));
tq = X(:,strcmp(h,'time')) - ref.T0;  H = 8;  A = fbasis(tq, M.T, H);
M.H = H;
M.cTilt = A \ (X(:,strcmp(h,'pelvis_tilt'))*pi/180);
M.cLum  = A \ (X(:,strcmp(h,'lumbar_extension'))*pi/180);
M.cTy   = A \ X(:,strcmp(h,'pelvis_ty'));
c = [A tq] \ X(:,strcmp(h,'pelvis_tx'));  M.cTx = c(1:end-1);  M.vx = c(end);
[hg,G] = readSto(fullfile(root,'subject01_walk1_grf.mot'));
M.grf = struct('t',G(:,strcmp(hg,'time')) - ref.T0,'R',G(:,strcmp(hg,'ground_force_vy')),'L',G(:,strcmp(hg,'1_ground_force_vy')));
end

function M = buildSynthetic(name, D)
d = defs(name);  B = OpenSim_Body_Model(D);
T = d.T;  H = d.H;  Ng = 1000;  g = (0:Ng-1)/Ng;  tg = g*T;
z = zeros(1,Ng);
zsoleDepth = D.AnkleHeight;  unbal = false(1,Ng);  calA = [];   % dengeden çözülemeyen örnekler
switch name
    case {'Merdiven_Cikma','Merdiven_Inme'}
        [R, hip] = stairLeg(g, d, B, D);
        Lg = stairLeg(mod(g+0.5,1), d, B, D);
        bP = -d.trunkDeg*pi/180 + z;  bT = bP;
        [R, Lg, calA] = calibrateStairAngles(R, Lg, bP, d.cal);
        % Duruşta düz ayak (iniş: Karar 10.12.2026; çıkış: Karar 10.12.2026, kullanıcı: basış ön-orta ayakla,
        % duruşun büyük kısmında taban basamağa paralel, topuk yalnız itme fazında kalkar).
        dfMax = d.cal.ankleDF*pi/180;
        R = flattenStance(R, g, d.stance, dfMax);  Lg = flattenStance(Lg, mod(g+0.5,1), d.stance, dfMax);
        % Temas düzeltmesi: taban basamağa batmaz (topuk kalkar, çift destekte pelvis yükselir) ve tepe açılar
        % literatürde kalır: temas düzeltmesi ile kalibrasyon dönüşümlü, 6 tur, son adım kalibrasyon.
        % Çıkışta ek olarak (shankUpright): legacy dalga biçiminde diz duruşta kalçadan 20°'ye kadar fazla bükük,
        % baldır öne 18-29° yatık; düz ayak DF hedefini (11.5°) aşardı. Düz ayak penceresinde baldır eğimi
        % DF sınırına çekilir: ayak basamakta sabit, kalça yüksekliği korunur, pelvis ileri-geri ayarlanır
        % (kalça ayağın üstünde geride kalır); salınan bacak kendi ayak yolunu ters kinematikle izler.
        % Kalibrasyon kalça yolunu sabit tutup eklem açılarını ölçeklediği için duruş bileğini her turda ~2 cm
        % kaydırır; çıkışta bu birikince parmak basamak kenarını geçiyordu. Bu yüzden çıkışta düz ayak penceresinde
        % bilek her turun başında legacy geometrinin basamaktaki sabit noktasına (A0) sabitlenir; son adım yine
        % kalibrasyon (tepe açılar hedefte; tek turluk kayma temas testinde ≤ 1 cm). Son tepeler: d.lift.anglesFinal.
        [R0, hip0] = stairLeg(g, d, B, D);  L0 = stairLeg(mod(g+0.5,1), d, B, D);
        A0 = {ankleOf(R0, hip0, B), ankleOf(L0, hip0, B)};             % kalibrasyonsuz bilek yolu (basamakta sabit)
        up = d.rise > 0;  nR = 6;
        pl = zeros(size(g));  px = zeros(size(g));
        for ia = 1:nR
            if up
                [R, Lg, hip, dx] = shankUpright(R, Lg, hip, g, d, B, dfMax, A0);  px = px + dx;
            end
            [R, Lg, d.lift, hip] = liftContact(R, Lg, hip, g, d, B);  pl = pl + d.lift.pelvisLift;
            [R, Lg] = calibrateStairAngles(R, Lg, bP, d.cal);
            R = flattenStance(R, g, d.stance, dfMax);  Lg = flattenStance(Lg, mod(g+0.5,1), d.stance, dfMax);
        end
        d.lift.pelvisLift = pl;  d.lift.pelvisShiftX = px;  d.lift.rounds = nR;
        [~, ~, calF] = calibrateStairAngles(R, Lg, bP, d.cal);  d.lift.anglesFinal = calF.raw;   % son tepe açılar (deg)
        hipx = hip(1,:);  hipz = hip(2,:);                     % sağ bacak çerçevesinde (doğrusal + periyodik)
        vx = 2*d.tread/T;  vz = 2*d.rise/T;
        wR = double(g < d.stance);  wL = double(mod(g+0.5,1) < d.stance);
        sm = @(x) x.^2.*(3-2*x);  cl = @(x) min(max(x,0),1);
        ds1 = g < 0.1;            wR(ds1) = sm(cl(g(ds1)/0.1));          wL(ds1) = 1 - wR(ds1);
        ds2 = g >= 0.5 & g < 0.6; wL(ds2) = sm(cl((g(ds2)-0.5)/0.1));    wR(ds2) = 1 - wL(ds2);
    case 'Comelme'
        s = 0.5*(1 - cos(2*pi*g));
        k = d.kneeDeg*pi/180*s;  h = d.hipDeg*pi/180*s;  bT = -d.trunkDeg*pi/180*s;
        % Kalça, diz ve gövde eğimi Endo 2020'den; BALDIR açısı (dolayısıyla bilek dorsifleksiyonu) STATİK
        % DENGEDEN çözülür: kütle merkezi ayakta duruştaki x'inde kalır, ayak düz. Endo bilek değeri (25.9)
        % yalnız karşılaştırma içindir. (İlk deneme: bilek Endo'dan, gövde dengeden -> denge çözülemedi.)
        x0 = comX(B, 0, 0, 0, 0, 0);
        bs = zeros(1,Ng);
        for i = 1:Ng
            f = @(b) comX(B, b + k(i), b, 0, b + k(i) - h(i), bT(i)) - x0;
            lo = -80*pi/180;  hi = 10*pi/180;
            if sign(f(lo)) ~= sign(f(hi)), bs(i) = fzero(f, [lo hi]);
            else, [~,ix] = min(abs([f(lo) f(hi)])); bs(i) = ternary(ix == 1, lo, hi); unbal(i) = true; end
        end
        R.bf = z;  R.bs = bs;  R.bt = bs + k;
        Lg = R;
        bP = R.bt - h;
        hip = hipFromFoot(R, B);  hipx = hip(1,:);  hipz = hip(2,:);  vx = 0;  vz = 0;
        wR = 0.5 + z;  wL = wR;
    case 'One_Egilme'
        s = 0.5*(1 - cos(2*pi*g));
        p = d.pelvisDeg*pi/180*s;  Lu = d.lumbarDeg*pi/180*s;
        x0 = comX(B, 0, 0, 0, 0, 0);                           % ayakta duruş kütle merkezi (bileğe göre)
        bt = zeros(1,Ng);
        for i = 1:Ng
            f = @(b) comX(B, b, b, 0, -p(i), -p(i) - Lu(i)) - x0;
            bt(i) = fzero(f, [-70 40]*pi/180);
        end
        R.bt = bt;  R.bs = bt;  R.bf = z;                      % diz 0, ayak düz
        Lg = R;
        bP = -p;  bT = -p - Lu;
        hip = hipFromFoot(R, B);  hipx = hip(1,:);  hipz = hip(2,:);  vx = 0;  vz = 0;
        wR = 0.5 + z;  wL = wR;
end
% Doğrusal ilerlemeyi ayır, periyodik kısmı Fourier'e oturt
A = fbasis(tg', T, H);
fit = @(y) A \ y(:);
M = struct('Name',name,'Kind','synthetic','T',T,'H',H,'Source',d.Source,'Def',d,'vx',vx,'vz',vz);
M.c.bP = fit(bP);  M.c.bT = fit(bT);
M.c.hx = fit(hipx - vx*tg);  M.c.hz = fit(hipz - vz*tg);
for f = {'bt','bs','bf'}
    M.c.R.(f{1}) = fit(R.(f{1}));  M.c.L.(f{1}) = fit(Lg.(f{1}));
end
M.wGrid = [wR; wL];  M.tGrid = tg;  M.UnbalancedFrac = mean(unbal);
% Ters dinamik (ızgarada, Fourier türevleriyle)
Kz = kinFromCoef(M, tg);
Kz.w = M.wGrid;  Kz.soleDepth = zsoleDepth;
ID = Sagittal_Inverse_Dynamics(B, Kz);
M.CoPrelGrid = ID.CoPrel;  M.GRFGrid = ID.GRF;
M.TauSource = 'Sagittal_Inverse_Dynamics (OpenSim gait2354 subject01 gövde parametreleri, profile ölçekli)';
tauG = ID.tau;
if isfield(d,'cal')
    % Bilek DF (pozitif) moment hedefi (Karar 10.12.2026, kullanıcı): ölçülmüş yürüme verisinden, OpenSim
    % gait2354 subject01 Inverse Dynamics'te sağ ve sol bilek DF tepe momentlerinin ortalaması (N·m/kg).
    refW = OpenSim_Reference_Loader('load');  tw = linspace(0, refW.Period, 2000);
    [~,~,tauW] = OpenSim_Reference_Loader('sample', tw, 0, D.Mass);
    d.cal.mAnkleDF = mean([max(tauW(3,:)) max(tauW(6,:))])/D.Mass;
    d.cal.mAnkleDFSource = 'OpenSim gait2354 subject01 ID (ölçülmüş yürüme verisi), sağ/sol DF tepe ortalaması';
    [tauG, calM] = calibrateStairMoments(tauG, d.cal, D.Mass);
    % Fourier uyumu dar tepeleri yumuşatır: ölçeklemeyi uyumlanmış sinyalde yakınsayana kadar tekrarla
    for it = 1:8
        tauF = (A*(A \ tauG'))';
        tauG = calibrateStairMoments(tauF, d.cal, D.Mass);
    end
    M.Calibration = struct('Angles',calA,'Moments',calM,'Targets',d.cal, ...
        'Note','Kalibre edilmiş profil: dalga biçimi legacy IK + 2B ters dinamikten, tepe değerler literatürden.');
    M.CoPrelGrid(:) = NaN;                                   % ölçeklenmiş tau dinamik olarak tutarlı değil
    M.TauSource = ['KALİBRE: 2B ters dinamik dalga biçimi, tepe momentler Riener 2002 + Protopapadaki 2007 ' ...
        'ortalamasına ölçekli (N·m/kg x kütle)'];
end
M.c.tau = A \ tauG';                                         % (2H+1) x 6
M.Body = B;
M.Def = d;                                                   % hareket tanımı (M4 sahnesi: rise/tread)
end

function [Lq, hip] = stairLeg(gl, d, B, D)
% legacy/Human_exoskeleton_hil.m stairParams + stairAngles + ik2 (salt okunur kaynaktan taşındı).
% Çıkış: segment açıları β (uyluk dikeyden ileri, baldır, ayak eğimi) ve kalça yolu (sağ bacak çerçevesi).
H = D.Height;  L1 = B.Lt;  L2 = B.Ls;  d2r = pi/180;
Tt = d.tread;  Rs = d.rise;  st = d.stance;
Lleg = L1 + L2;  xs = d.xsFrac*Tt;
P0 = sqrt(max((0.985*Lleg)^2 - xs^2, 0.01)) - max(0,1.2*Rs);
cl = @(x) min(max(x,0),1);  sm = @(x) x.^2.*(3-2*x);
u   = cl((gl-st)/(1-st));
xf  = xs + 2*Tt*sm(cl((u-0.2)/0.8));
zr  = 2*Rs*sm(min(u/0.7,1)) + 0.05*(H/1.75)*sin(pi*u);
if Rs < 0                                % iniş (Karar 10.12.2026): ayak önce kenarı aşar, sonra iner
    zr = 2*Rs*sm(cl((u-0.45)/0.5)) + 0.05*(H/1.75)*sin(pi*u);
end
bob = 0.012*(H/1.75)*cos(4*pi*gl);
Pa  = P0 + 2*Rs*gl + bob;
dx  = xf - 2*Tt*gl;  dz = zr - Pa;
e   = -18*d2r*sin(pi*cl((gl-0.5)/0.2)) + 8*d2r*sin(pi*cl((u-0.2)/0.6));
dd  = min(sqrt(dx.^2 + dz.^2), 0.999*Lleg);
kk  = pi - acos(cl2((L1^2 + L2^2 - dd.^2)/(2*L1*L2)));
al  = acos(cl2((L1^2 + dd.^2 - L2^2)./(2*L1*dd)));
hh  = atan2(dx,-dz) + al;
Lq.bt = hh;  Lq.bs = hh - kk;  Lq.bf = e;
hip = [2*Tt*gl; Pa];
end
function y = cl2(x), y = min(max(x,-1),1); end

function [R, L, C] = calibrateStairAngles(R, L, bP, cal)
% Eklem açılarını dalga biçimini koruyarak literatür tepe değerlerine eşler (sağ bacaktan türetilen
% eşleme her iki bacağa uygulanır), sonra segment açılarını yeniden kurar.
%   kalça, diz: minimum korunur, maksimum hedefe (yalnız fleksiyon tepesi biliniyor)
%   bilek: minimum -> -PF, maksimum -> +DF (iki uç da biliniyor)
d2r = pi/180;
h = R.bt - bP;  k = R.bt - R.bs;  a = R.bf - R.bs;
C.raw = [max(h) max(k) -min(a) max(a)]/d2r;                % [kalçaF dizF bilekPF bilekDF] ham
fh = @(x) min(h) + (x - min(h))*(cal.hipF*d2r - min(h))/(max(h) - min(h));
fk = @(x) min(k) + (x - min(k))*(cal.kneeF*d2r - min(k))/(max(k) - min(k));
fa = @(x) -cal.anklePF*d2r + (x - min(a))*((cal.ankleDF + cal.anklePF)*d2r)/(max(a) - min(a));
R = rebuild(R, bP, fh, fk, fa);  L = rebuild(L, bP, fh, fk, fa);
C.target = [cal.hipF cal.kneeF cal.anklePF cal.ankleDF];
end
function Q = flattenStance(Q, gl, st, dfMax)
% Merdiven inişi (Karar 10.12.2026): duruş ortasında ayak segment açısı bf -> 0 ("ayak basamağa düz");
% ancak bilek dorsifleksiyonu kalibrasyon hedefini (dfMax) aşmaz: baldır çok öne eğikken topuk hafif kalkar.
% (Tam düz ayak bu kalça/diz kinematiğinde bilek DF 47.6 deg verirdi; hedef 19.5 deg.)
% burun önde basış yalnız ilk temasta (gl < 0.04) kalır, itme fazında (gl > 0.54) kalibre profile döner.
% Bilek açısı a = bf - bs bu koşuldan hesaplanır; kalça yolu ve bilek konumu değişmez (ayak bilek etrafında döner).
sm = @(x) x.^2.*(3-2*x);  cl = @(x) min(max(x,0),1);
w = sm(cl((gl - 0.04)/0.10)) .* (1 - sm(cl((gl - 0.42*st/0.6)/(0.12*st/0.6))));
bfFlat = Q.bs + min(-Q.bs, dfMax);                 % düz ayak, DF sınırlı
Q.bf = (1 - w).*Q.bf + w.*bfFlat;
end
function [R, L, info, hip] = liftContact(R, L, hip, g, d, B)
% Merdiven inişi (Karar 10.12.2026, kullanıcı: duruşta batma <= 1 cm, salınımda ayak-kenar çakışması yok).
% DF sınırlı düz ayak (flattenStance) duruşun ikinci yarısında bilek etrafında döner ve parmak basamağa
% batar; gerçekte topuk kalkar, ayak parmak ucu etrafında döner. Burada taban noktaları basamak yüzeyinin
% altına indiği her örnekte bilek gerektiği kadar YUKARI alınır. İki bacağın aynı anda ihtiyaç duyduğu kısım
% (çift destek: arkadaki ayak duruş sonu + öndeki ayak parmakla temas) pelvisin yükselmesiyle karşılanır;
% bilek açısı (a = bf - bs) sabit, uyluk/baldır açıları 2 segmentli ters kinematikle yeniden çözülür. Basamak yüzeyi sağ ayağın en düz
% duruş anından: üst = taban, ön kenar = parmak ucu + 1 cm, basamak (tread, rise) tanımdan.
Tt = d.tread;  Rs = d.rise;  n = 25;  u = linspace(0,1,n)';
loc = [B.heelX + u*(B.mtpX + 0.04 - B.heelX), B.soleZ*ones(n,1)]';           % 2 x n, ayak çerçevesi
[~, ~, PX, PZ] = solePts(R, hip, loc, B);
st = g > 0.1 & g < d.stance;  [~, i0] = min(abs(R.bf) + 10*~st);
z0 = min(PZ(:,i0));  edge = max(PX(:,i0)) + 0.01;
top = @(x) z0 + floor((x - edge)/Tt + 1)*Rs;                                  % [edge-Tt, edge) -> z0
info = struct('z0',z0,'edge',edge,'maxLift',[0 0],'note', ...
    'iniş: taban basamağa batmasın diye bilek yükseltildi (topuk kalkışı), çift destekte pelvis yükseldi; bilek açısı sabit');
LW = 40;  PW = 150;      % yumuşatma (örnek, 1000/çevrim): bilek ±40 maks+ort, pelvis ±150 ort (ID'de ivme sıçraması yok)
Q = {R, L};
info.pelvisLift = zeros(1,numel(g));
for it = 1:8
    A = cell(1,2);  dz = cell(1,2);  mx = 0;
    for s = 1:2
        [ax, az, PX, PZ] = solePts(Q{s}, hip, loc, B);
        need = max(max(top(PX) - PZ, [], 1), 0);  mx = max(mx, max(need));
        dz{s} = circSmooth(need, LW);  A{s} = [ax; az + dz{s}];
    end
    if mx < 2e-4, break; end
    p = circMean(min(dz{1}, dz{2}), PW);                    % çift destekte ortak kısım: pelvis yükselir (düzgün)
    hip(2,:) = hip(2,:) + p;  info.pelvisLift = info.pelvisLift + p;
    for s = 1:2
        a = Q{s}.bf - Q{s}.bs;
        Q{s} = ikLeg(Q{s}, hip, A{s}, B);  Q{s}.bf = Q{s}.bs + a;
        info.maxLift(s) = info.maxLift(s) + max(dz{s});
    end
end
R = Q{1};  L = Q{2};
end
function A = ankleOf(Q, hip, B)
kx = hip(1,:) + B.Lt*sin(Q.bt);  kz = hip(2,:) - B.Lt*cos(Q.bt);
A = [kx + B.Ls*sin(Q.bs); kz - B.Ls*cos(Q.bs)];
end
function [R, L, hip, dxp] = shankUpright(R, L, hip, g, d, B, dfMax, A0)
% Merdiven çıkışı: düz ayak penceresinde (flattenStance ile aynı w) baldır öne eğimi en çok dfMax
% (düz ayakta bilek DF = baldır eğimi). Ayak bileği basamakta sabit, kalça yüksekliği sabit; gereken kalça x'i
% iki segmentli geometriden, pelvis x kayması w ile ağırlıklı ve periyodik yumuşatılmış; iki bacak ters
% kinematikle yeniden çözülür (bilek açısı korunur).
% A0 (kalibrasyonsuz legacy bilek yolu, duruşta basamakta sabit): duruşta (salınım sonundan itme başına)
% bilek A0'a sabitlenir; kalibrasyonun her turda yarattığı bilek kayması birikmez. Salınımda bilek serbest.
sm = @(x) x.^2.*(3-2*x);  cl = @(x) min(max(x,0),1);  st = d.stance;
Q = {R, L};  gs = {g, mod(g+0.5,1)};  dxp = zeros(size(g));  A = cell(1,2);
for s = 1:2
    q = Q{s};  gl = gs{s};
    ac = ankleOf(q, hip, B);
    wp = max(sm(cl((gl - 0.90)/0.10)), (gl < st).*(1 - sm(cl((gl - 0.80*st)/(0.16*st)))));
    A{s} = (1 - wp).*ac + wp.*A0{s};
    ax = A{s}(1,:);  az = A{s}(2,:);
    w = sm(cl((gl - 0.04)/0.10)) .* (1 - sm(cl((gl - 0.42*st/0.6)/(0.12*st/0.6))));
    bsT = max(q.bs, -dfMax + 0.5*pi/180);                           % öne eğim <= dfMax (0.5° pay)
    kxT = ax - B.Ls*sin(bsT);  kzT = az + B.Ls*cos(bsT);
    btT = acos(cl2((hip(2,:) - kzT)/B.Lt));
    hxT = kxT - B.Lt*sin(btT);
    dxp = dxp + w.*(hxT - hip(1,:));
end
dxp = circMean(dxp, 25);
hip(1,:) = hip(1,:) + dxp;
for s = 1:2
    a = Q{s}.bf - Q{s}.bs;
    Q{s} = ikLeg(Q{s}, hip, A{s}, B);  Q{s}.bf = Q{s}.bs + a;
end
R = Q{1};  L = Q{2};
end
function [ax, az, PX, PZ] = solePts(Q, hip, loc, B)
kx = hip(1,:) + B.Lt*sin(Q.bt);  kz = hip(2,:) - B.Lt*cos(Q.bt);
ax = kx + B.Ls*sin(Q.bs);        az = kz - B.Ls*cos(Q.bs);
PX = ax + cos(Q.bf).*loc(1,:)' - sin(Q.bf).*loc(2,:)';
PZ = az + sin(Q.bf).*loc(1,:)' + cos(Q.bf).*loc(2,:)';
end
function Q = ikLeg(Q, hip, A, B)
% 2 segmentli ters kinematik (stairLeg ile aynı kol): kalça -> bilek, diz önde
L1 = B.Lt;  L2 = B.Ls;
dx = A(1,:) - hip(1,:);  dz = A(2,:) - hip(2,:);
dd = min(hypot(dx,dz), 0.999*(L1 + L2));
kk = pi - acos(cl2((L1^2 + L2^2 - dd.^2)/(2*L1*L2)));
al = acos(cl2((L1^2 + dd.^2 - L2^2)./(2*L1*dd)));
Q.bt = atan2(dx,-dz) + al;  Q.bs = Q.bt - kk;
end
function y = circMean(x, w)
N = numel(x);  idx = mod((-w:w)' + (0:N-1), N) + 1;  y = mean(x(idx), 1);
end
function y = circSmooth(x, w)
% Periyodik: önce ±w hareketli maksimum, sonra ±w hareketli ortalama (sonuç >= x)
N = numel(x);  idx = mod((-w:w)' + (0:N-1), N) + 1;
m = max(x(idx), [], 1);  y = mean(m(idx), 1);
end
function Q = rebuild(Q, bP, fh, fk, fa)
h = fh(Q.bt - bP);  k = fk(Q.bt - Q.bs);  a = fa(Q.bf - Q.bs);
Q.bt = bP + h;  Q.bs = Q.bt - k;  Q.bf = Q.bs + a;
end

function [tau, C] = calibrateStairMoments(tau, cal, mass)
% tau_bio'yu literatür tepe momentlerine (N·m/kg x kütle) ölçekler; katsayılar sağ bacaktan.
%   kalça: pozitif kısım -> fleksiyon tepesi, negatif kısım -> ekstansiyon tepesi (ayrı katsayılar)
%   diz: ekstansiyon (negatif) tepesine göre tek katsayı; bilek: plantar fleksiyon (negatif) ve dorsifleksiyon
%   (pozitif) kısımlar ayrı katsayılarla (DF hedefi ölçülmüş yürüme verisinden, cal.mAnkleDF)
sf = @(target, raw) target*mass/max(raw, 1e-9);
kHf = sf(cal.mHipF, max(tau(1,:)));   kHe = sf(cal.mHipE, -min(tau(1,:)));
kK  = sf(cal.mKneeE, -min(tau(2,:)));  kA = sf(cal.mAnklePF, -min(tau(3,:)));
kD  = sf(cal.mAnkleDF, max(tau(3,:)));
C.raw = [max(tau(1,:)) -min(tau(1,:)) -min(tau(2,:)) -min(tau(3,:)) max(tau(3,:))]/mass;   % N·m/kg
for j = [1 4], tau(j,:) = kHf*max(tau(j,:),0) + kHe*min(tau(j,:),0); end
tau([2 5],:) = kK*tau([2 5],:);
for j = [3 6], tau(j,:) = kA*min(tau(j,:),0) + kD*max(tau(j,:),0); end
C.factors = [kHf kHe kK kA kD];
C.target = [cal.mHipF cal.mHipE cal.mKneeE cal.mAnklePF cal.mAnkleDF];
end
function y = ternary(c,a,b), if c, y = a; else, y = b; end, end

function hip = hipFromFoot(Q, B)
% Ayak (bilek) sabit (0,0) iken kalça konumu: diz = A - R(bs)[0;-Ls], kalça = diz - R(bt)[0;-Lt]
knee = [-B.Ls*sin(Q.bs); B.Ls*cos(Q.bs)];
hip  = knee + [-B.Lt*sin(Q.bt); B.Lt*cos(Q.bt)];
end

function x = comX(B, bt, bs, bf, bP, bT)
% Simetrik duruşta tüm vücut kütle merkezi x'i, bileğe göre (ayak bileği orijinde).
R = @(b,v) [cos(b)*v(1) - sin(b)*v(2); sin(b)*v(1) + cos(b)*v(2)];
knee = -R(bs,[0;-B.Ls]);  hip = knee - R(bt,[0;-B.Lt]);
xs = [ R(bf,B.foot.c); knee + R(bs,B.shank.c); hip + R(bt,B.thigh.c) ];
xf = xs(1);  xsh = xs(3);  xth = xs(5);
pc = hip + R(bP,B.pelvis.c);
tc = hip + R(bP,B.backRel(:)) + R(bT,B.torso.c);
m  = [2*B.foot.m 2*B.shank.m 2*B.thigh.m B.pelvis.m B.torso.m];
x  = (m * [xf; xsh; xth; pc(1); tc(1)]) / sum(m);
end

function K = kinFromCoef(M, t)
[K.bP,K.dbP,K.ddbP] = fev(M.c.bP, t, M.T, M.H);
[K.bT,K.dbT,K.ddbT] = fev(M.c.bT, t, M.T, M.H);
[hx,dhx,ddhx] = fev(M.c.hx, t, M.T, M.H);  [hz,dhz,ddhz] = fev(M.c.hz, t, M.T, M.H);
K.hip = [hx + M.vx*t; hz + M.vz*t];  K.dhip = [dhx + M.vx; dhz + M.vz];  K.ddhip = [ddhx; ddhz];
for sd = {'R','L'}
    Q = struct();
    for f = {'bt','bs','bf'}
        [Q.(f{1}), Q.(['d' f{1}]), Q.(['dd' f{1}])] = fev(M.c.(sd{1}).(f{1}), t, M.T, M.H);
    end
    K.(sd{1}) = Q;
end
end

% =============================================================================================
function varargout = sampleModel(M, t, D)
N = numel(t);
info = struct('Name',M.Name,'Period',M.T,'Source',M.Source,'TauSource',M.TauSource);
if strcmp(M.Kind,'opensim')
    [q,dq,tau] = OpenSim_Reference_Loader('sample', t, 0, D.Mass);
    [tl,~,~] = fev(M.cTilt, t, M.T, M.H);  [lu,~,~] = fev(M.cLum, t, M.T, M.H);
    [tx,~,~] = fev(M.cTx, t, M.T, M.H);    [ty,~,~] = fev(M.cTy, t, M.T, M.H);
    info.Pelvis = struct('x',tx + M.vx*t,'z',ty,'TiltForwardDeg',-tl*180/pi, ...
        'Note','OpenSim pelvis başlangıcı (kalça merkezi değil), denek ölçeğinde');
    info.TrunkForwardDeg = -(tl + lu)*180/pi;
    tm = M.T0 + mod(t, M.T);                                  % veri penceresine katla
    fR = interp1(M.grf.t + M.T0, M.grf.R, tm, 'linear', 'extrap');  fL = interp1(M.grf.t + M.T0, M.grf.L, tm, 'linear', 'extrap');
    fR = max(fR,0).*(fR > 20);  fL = max(fL,0).*(fL > 20);  sm = max(fR + fL, eps);
    info.Support = [fR./sm; fL./sm];
    info.CoPrel = nan(2,N);
else
    K = kinFromCoef(M, t);
    q = zeros(6,N);  dq = q;
    sd = {'R','L'};
    for s = 1:2
        Q = K.(sd{s});  j = (s-1)*3;
        q(j+1,:) = Q.bt - K.bP;   dq(j+1,:) = Q.dbt - K.dbP;    % kalça = uyluk - pelvis
        q(j+2,:) = Q.bt - Q.bs;   dq(j+2,:) = Q.dbt - Q.dbs;    % diz
        q(j+3,:) = Q.bf - Q.bs;   dq(j+3,:) = Q.dbf - Q.dbs;    % bilek
    end
    tau = fev(M.c.tau, t, M.T, M.H);
    info.Pelvis = struct('x',K.hip(1,:),'z',K.hip(2,:),'TiltForwardDeg',-K.bP*180/pi, ...
        'Note','kalça merkezi yolu (merdivende sağ bacak çerçevesi, doğrusal ilerleme dahil)');
    info.TrunkForwardDeg = -K.bT*180/pi;
    ph = mod(t, M.T);
    info.Support = [interp1([M.tGrid M.T], [M.wGrid(1,:) M.wGrid(1,1)], ph); ...
                    interp1([M.tGrid M.T], [M.wGrid(2,:) M.wGrid(2,1)], ph)];
    info.CoPrel = [interp1([M.tGrid M.T], [M.CoPrelGrid(1,:) M.CoPrelGrid(1,1)], ph); ...
                   interp1([M.tGrid M.T], [M.CoPrelGrid(2,:) M.CoPrelGrid(2,1)], ph)];
end
varargout{1} = q;
if nargout >= 2, varargout{2} = dq; end
if nargout >= 3, varargout{3} = tau; end
if nargout >= 4, varargout{4} = info; end
end

% =============================================================================================
function A = fbasis(t, T, H)
t = t(:);  w = 2*pi/T;  A = ones(numel(t), 2*H+1);
for k = 1:H, A(:,2*k) = cos(k*w*t);  A(:,2*k+1) = sin(k*w*t); end
end

function [y, dy, ddy] = fev(c, t, T, H)
% c: (2H+1) x m katsayı; t: 1xN -> y: m x N
t = t(:);  w = 2*pi/T;
A = ones(numel(t), 2*H+1);  dA = zeros(size(A));  ddA = zeros(size(A));
for k = 1:H
    C = cos(k*w*t);  S = sin(k*w*t);
    A(:,2*k) = C;  A(:,2*k+1) = S;
    dA(:,2*k) = -k*w*S;  dA(:,2*k+1) = k*w*C;
    ddA(:,2*k) = -(k*w)^2*C;  ddA(:,2*k+1) = -(k*w)^2*S;
end
y = (A*c)';  dy = (dA*c)';  ddy = (ddA*c)';
end

function [names, X] = readSto(file)
L = splitlines(string(fileread(file)));
i = find(strcmpi(strtrim(L),'endheader'),1);
names = cellstr(split(strtrim(L(i+1))))';
num = sscanf(char(strjoin(L(i+2:end),' ')),'%f');
X = reshape(num, numel(names), [])';
end
