function R = Simscape_Simulation_Manager(D, motion, controller, duration, assist, cfg, opts, sopts)
%SIMSCAPE_SIMULATION_MANAGER  Kapalı çevrim simülasyonunu Simscape Multibody modelinde koşar (M3 adım 2, 10.12.2026).
%   R = Simscape_Simulation_Manager(D, motion, controller, duration, assist, cfg, opts, sopts)
%   Çıktı R, Human_Torque_Model('simulate') (sayısal çekirdek closed_loop) ile AYNI alanları taşır; böylece
%   iki plant doğrudan karşılaştırılabilir.
%
%   Plant: Exo_Bilateral_M3_CL (build_exo_bilateral('closed', D)): pelvis + iki bacak, yerçekimi, tam
%   çok gövdeli bacak dinamiği; pelvis Motion_Library('pelvis') ile kinematik sürülür.
%     eklem torku = tau_exo + tau_h - d - c*dq,   d = tau_bio - tau_serbest(ref) - c*dq_ref
%     tau_serbest(ref): aynı gövdenin hareket girişli Simscape ters dinamiği (Exo_Bilateral_M3_ID).
%     Referans tam izlenirse (tau_exo + tau_h = tau_bio) bacaklar referansı izler; sayısal çekirdekteki
%     d = tau_bio - J*ddq_ref - c*dq_ref ile aynı yapı, yalnız plant farklı (diyagonal J yerine Simscape).
%   tau_exo: Simscape_Controller_Step (Controller_Manager / Hybrid_Controller_Manager), ZOH o.ControlPeriod.
%   tau_h  : Human_Torque_Model ile aynı formül ve aynı (varsayımsal, V3) parametreler.
%   Açı limitleri: yumuşak mekanik durdurucu (sayısal çekirdekte sert kırpma + hız sıfırlama).
%   Hareket: Motion_Library adları (ML_ önekli) veya 'OpenSim_Gait2354' (= ML_Yurume).
%   opts : Human_Torque_Model('options') alanları (HumanModel her zaman closed_loop).
%   sopts: .Dt (ince ızgara, varsayılan 1e-4 s)
%          .ExoMass (varsayılan true): dış iskelet segment kütleleri (Exo_Parameters, varsayımsal) plantta.
%             Yalnız kapalı çevrim modeline eklenir; tau_serbest kütlesiz insan bacağından hesaplanır, bu yüzden
%             dış iskeletin ağırlığı ve ataleti kontrolcü + insan tarafından taşınması gereken ek yüktür.
%             Sayısal çekirdekte karşılığı yoktur (çapraz doğrulama için false).
%          .GainScale (varsayılan 1): geri besleme ölçeği tc -> g*tc (M5 optimizasyonu)
%          .Visualize (varsayılan false): true ise koşu Mechanics Explorer'da açılır (M4 arayüz düğmesi).
%          .Rebuild (varsayılan false): modeli zorla yeniden kur. D veya ExoMass değişince kendiliğinden kurulur.
%   Simülasyon sonucu; insan, motor ve kazanç değerleri varsayımsaldır.

if nargin < 7 || isempty(opts), opts = struct(); end
if nargin < 8 || isempty(sopts), sopts = struct(); end
if ~isfield(sopts,'Dt'), sopts.Dt = 1e-4; end
if ~isfield(sopts,'Rebuild'), sopts.Rebuild = false; end
if ~isfield(sopts,'ExoMass'), sopts.ExoMass = true; end
if ~isfield(sopts,'Visualize'), sopts.Visualize = false; end
if ~isfield(sopts,'GainScale'), sopts.GainScale = 1; end
persistent builtKey
if isempty(builtKey), builtKey = struct('ID','','CL',''); end
key = sprintf('%.6g_', D.Mass, D.ThighR, D.ShankR, D.ThighL, D.ShankL);
opts.HumanModel = 'closed_loop';
o = Human_Torque_Model('options', opts);
here = fileparts(mfilename('fullpath'));  addpath(fullfile(fileparts(here),'02_Exoskeleton_Model'));
tic0 = tic;

mlName = ['ML_' char(Motion_Library_Name(motion))];
Motion_Library('profile', D);

% Kontrolcünün iç modeli: sayısal çekirdekle aynı yaklaşık eklem ataleti (Simulation_Manager ile aynı formül)
L = [D.ThighR D.ShankR .12 D.ThighL D.ShankL .12];
m = [D.SegmentMass.Thigh D.SegmentMass.Shank D.SegmentMass.Foot ...
     D.SegmentMass.Thigh D.SegmentMass.Shank D.SegmentMass.Foot];
J = max(m.*(L.^2)/3,0.025)';
c = 0.7;  limits = cfg.TorqueLimits(:);
lo = deg2rad(cfg.AngleLimitsDeg(:,1));  hi = deg2rad(cfg.AngleLimitsDeg(:,2));

% İnce ızgarada referans, talep, pelvis
dts = sopts.Dt;  ts = (0:dts:duration);  Nf = numel(ts);
[qf, dqf] = Motion_Library('sample', mlName, ts, D);
ddqf = gradient(dqf, dts);
[tbf, src] = Human_Torque_Model('demand', ts, mlName, D, J, dqf);
P = Motion_Library('pelvis', mlName, ts, D);
pelvisIn = [ts' P'];

% Serbest bacak ters dinamiği (Simscape, aynı gövde)
if sopts.Rebuild || ~bdIsLoaded('Exo_Bilateral_M3_ID') || ~isequal(builtKey.ID, key)
    build_exo_bilateral('inverse', D, struct('Save', false));  builtKey.ID = key;
end
assignin('base','pelvisIn',pelvisIn);  assignin('base','qIn',[ts' qf' dqf' ddqf']);
set_param('Exo_Bilateral_M3_ID','SimMechanicsOpenEditorOnUpdate','off');
so = sim('Exo_Bilateral_M3_ID','StopTime',num2str(duration),'SrcWorkspace','base','ReturnWorkspaceOutputs','on');
tt = so.get('tauOut');  tauFree = interp1(tt.Time, squeeze(tt.Data), ts)';
if size(tauFree,1) ~= 6, tauFree = tauFree'; end
dload = tbf - tauFree - c*dqf;

% İnsan parametreleri (Human_Torque_Model simulateClosedLoop ile aynı)
Ph = Human_Torque_Model('defaults', D);
f = fieldnames(o.HumanParams);
for i = 1:numel(f), Ph.(f{i}) = o.HumanParams.(f{i}); end
wh = 2*pi*Ph.f_h;
Kh0 = Ph.stiffMult*max(J*wh^2, Ph.Kmin(:));
Kh = o.KhScale*Kh0;  Dh = o.DhScale*2*Ph.zeta*sqrt(Kh0.*J);
if o.ExoOn, ffH = (1-assist)*Ph.ffAcc; else, ffH = Ph.ffAcc; end

% Başlangıç (sayısal çekirdekle aynı kural)
q0 = qf(:,1);  dq0 = dqf(:,1);  out0 = (q0 > hi) | (q0 < lo);
q0 = min(max(q0,lo),hi);  dq0(out0) = 0;

% Kapalı çevrim modeli
keyCL = sprintf('%s%d', key, sopts.ExoMass);
if sopts.Rebuild || ~bdIsLoaded('Exo_Bilateral_M3_CL') || ~isequal(builtKey.CL, keyCL)
    build_exo_bilateral('closed', D, struct('Save', false, 'ExoMass', sopts.ExoMass));  builtKey.CL = keyCL;
end
Tc = o.ControlPeriod;
assignin('base','clSteps',floorRows(D, motion, qf(:,1:100:end), ts(1:100:end)));   % görsel zemin/basamaklar
% Mechanics Explorer yalnız Visualize = true iken (arayüz düğmesi) ve yalnız bu koşu için açılır; sonra kapatılır.
vis = {'off','on'};  set_param('Exo_Bilateral_M3_CL','SimMechanicsOpenEditorOnUpdate',vis{1 + logical(sopts.Visualize)});
meOff = onCleanup(@() set_param('Exo_Bilateral_M3_CL','SimMechanicsOpenEditorOnUpdate','off'));
assignin('base','refIn',[ts' qf' dqf' tbf' dload']);
vars = struct('clKh',Kh,'clDh',Dh,'clFF',ffH,'clC',c,'clTc',Tc,'clq0',q0,'cldq0',dq0,'clLim',cfg.AngleLimitsDeg);
fn = fieldnames(vars);
for i = 1:numel(fn), assignin('base',fn{i},vars.(fn{i})); end
Simscape_Controller_Step('init', controller, assist, limits, J, Tc, o.ExoOn, sopts.GainScale);
stable = true;  msg = '';
try
    so = sim('Exo_Bilateral_M3_CL','StopTime',num2str(duration),'SrcWorkspace','base','ReturnWorkspaceOutputs','on');
catch ME
    stable = false;  msg = ME.message;  so = [];
end
if sopts.Visualize, meSideView('Exo_Bilateral_M3_CL'); end
st = Simscape_Controller_Step('stats');

if stable
    qs = so.get('qOut');  ws = so.get('wOut');  te = so.get('teOut');
    qF  = ip(qs.Time, qs.Data, ts, 'linear');
    dqF = ip(ws.Time, ws.Data, ts, 'linear');
    teF = ip(te.Time, te.Data, ts, 'previous');            % ZOH çıkışı
    nSolver = numel(qs.Time);
else
    qF = nan(6,Nf);  dqF = qF;  teF = qF;  nSolver = 0;
end
thF = ffH*tbf - Kh.*(qF - qf) - Dh.*(dqF - dqf);           % tau_h (modeldeki blok zinciriyle aynı ifade)

% Kayıt ızgarası (cfg.SampleTime) ve metrikler (simulateClosedLoop ile aynı)
t = (0:cfg.SampleTime:duration)';  idx = round(t/dts) + 1;
Q = qF(:,idx);  DQ = dqF(:,idx);  TE = teF(:,idx);
mm = Motor_Model(teF, dqF, cfg.Motor);
Pw = sum(mm.ElectricalPower,1);
E = struct('Time',ts,'TimePower',Pw,'EnergyJ',trapz(ts,Pw),'EnergyWh',trapz(ts,Pw)/3600, ...
    'PeakPowerW',max(Pw),'MeanPowerW',mean(Pw),'Motor',mm, ...
    'Method',sprintf('trapz, dt = %.4g s (Motor_Model; verim + bakır kaybı modeli, V·I değil)',dts));
err = qf(:,idx) - Q;
R = struct('Time',t,'Q',Q,'DQ',DQ,'QRef',qf(:,idx),'DQRef',dqf(:,idx),'Torque',TE, ...
    'RMSE',sqrt(mean(err.^2,2)),'MAE',mean(abs(err),2),'MaxError',max(abs(err),[],2), ...
    'Energy',E,'Motion',motion,'Controller',upper(char(controller)),'Assist',assist,'Profile',D, ...
    'ModelType','Simscape Multibody Exo_Bilateral_M3_CL + closed-loop human (V3 tipi, varsayımsal) + tau_bio yükü');
R.PeakTorque = max(abs(TE),[],2);  R.RMSTorque = sqrt(mean(TE.^2,2));
R.Stable = stable && all(isfinite(Q(:))) && all(isfinite(DQ(:))) && all(isfinite(TE(:)));
R.HumanModel = 'closed_loop';  R.ExoOn = o.ExoOn;
R.TorqueHuman = thF(:,idx);  R.TorqueBio = tbf(:,idx);  R.TorqueBioSource = src;
R.HumanEffort = Human_Effort(thF, dqF, ts');
R.HumanParams = Ph;  R.HumanParams.Kh = Kh;  R.HumanParams.Dh = Dh;
R.HumanParams.KhScale = o.KhScale;  R.HumanParams.DhScale = o.DhScale;
R.SatFrac = st.nSat/max(st.nCall,1);
tolL = deg2rad(0.1);                                       % Karar: 0.1° altı giriş = temas, ihlal sayılmaz
R.LimitHitFrac = mean((qF > hi + tolL) | (qF < lo - tolL), 2);     % yumuşak durdurucuya > 0.1° giriş oranı
R.ControlPeriod = Tc;
R.Fine = struct('Time',ts','Q',qF,'DQ',dqF,'QRef',qf,'TorqueExo',teF,'TorqueHuman',thF,'TorqueBio',tbf);
R.Simscape = struct('Model','Exo_Bilateral_M3_CL','ExoMass',sopts.ExoMass,'TauFree',tauFree(:,idx),'Load',dload(:,idx), ...
    'SolverSteps',nSolver,'ControllerCalls',st.nCall,'WallTime_s',toc(tic0),'Error',msg);
R.HumanModelNote = ['Simscape closed_loop: insan plant içinde; tau_bio sanal çevre yükü (tau_serbest Simscape ' ...
    'ters dinamiğinden). Simülasyon sonucu; insan parametreleri (V3) varsayımsaldır.'];
end

function meSideView(mdl)
% Mechanics Explorer açılışta yan görünüm + Fit (Karar 10.12.2026). Model x-y sagital düzlemde, yerçekimi -y:
% 'Front' (XY düzlemine bakış) yan görünümdür. Mechanics Explorer araç çubuğunun çağırdığı iç fonksiyonlar
% (simmechanics.sli.internal.explorer.setView / fitView, R2026b) kullanılır; belgelenmemiştir ve batch modunda
% Explorer açılmadığından yalnız arayüzde elle doğrulanabilir. Başarısız olursa yalnız uyarı yazar.
cb = struct('Context',struct('Object',struct('ModelName',mdl,'Name',mdl,'ExplorerId',mdl)));
for k = 1:10                                               % Explorer simülasyondan sonra açılabilir
    try
        simmechanics.sli.internal.explorer.setView('Front', cb);
        simmechanics.sli.internal.explorer.fitView(cb);
        return;
    catch err
        pause(0.5);
    end
end
warning('Simscape_Simulation_Manager:meView', 'Mechanics Explorer görünümü ayarlanamadı: %s', err.message);
end

function S = floorRows(D, motion, q, t)
% Mechanics Explorer zemini (yalnız görsel): Exo_Scene ile aynı geometri, referans kinematikten.
% 10 satır [cx cy dx dy opaklık]. Kullanılmayan satırlar (yürüme/düz zemin: 2-10) opaklık 0 ve zemin
% tuğlasının içinde. (11.12.2026 hata düzeltmesi: önceden 1x1 cm, 50 m aşağıda gri tuğla olarak duruyordu;
% Mechanics Explorer'da havada asılı gri nokta gibi görünüyor ve Fit görünümünü uzaklaştırıyordu.)
addpath(fullfile(fileparts(fileparts(mfilename('fullpath'))),'07_GUI'));
F = Exo_Scene('prepare', struct('Time',t(:),'Q',q,'Motion',motion), D);
op = 1;                                                    % zemin/basamak opaklığı
switch F.Floor
    case 'stairs'
        k = -2:7;  top = F.floorZ + F.floorVisDz + k*F.rise;  zb = min(top) - 0.3;   % görsel taban kayması (Exo_Scene)
        S = [F.stairX0 + k'*F.tread + F.tread/2, (top' + zb)/2, F.tread*ones(10,1), top' - zb, op*ones(10,1)];
    otherwise                                              % yürüme (koşu bandı) ve düz zemin
        row = [mean(F.pel(1,:)), F.floorZ + F.floorVisDz - 0.03, 2.4, 0.06];
        S = repmat([row(1:2) 0.01 0.01 0], 10, 1);
        S(1,:) = [row op];
end
end

function n = Motion_Library_Name(motion)
s = char(string(motion));
if any(strcmpi(s,{'OpenSim_Gait2354','OpenSim Yürüme'})), n = 'Yurume'; return; end
n = regexprep(s,'^(?i)ml_','');
end

function y = ip(tin, Y, tq, method)
Y = squeeze(Y);  if size(Y,1) ~= numel(tin), Y = Y'; end
[tin, k] = unique(tin, 'last');  Y = Y(k,:);
y = interp1(tin, Y, tq, method, 'extrap')';
end
