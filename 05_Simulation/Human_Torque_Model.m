function varargout = Human_Torque_Model(op, varargin)
%HUMAN_TORQUE_MODEL  İnsan eklem torku modeli ve biyolojik tork talebi (10.12.2026).
%
%   P    = Human_Torque_Model('defaults', D)
%   o    = Human_Torque_Model('options', opts)
%   [tb,src] = Human_Torque_Model('demand', t, motion, D, J, dqref)
%   R    = Human_Torque_Model('offline', R, J)
%   R    = Human_Torque_Model('simulate', ctrlFun, ctrlName, D, motion, duration, assist, cfg, J, o)
%
%   'demand' : tau_bio (6xN, N·m) = referans hareket için gereken toplam eklem momenti.
%      OpenSim hareketi -> OpenSim Inverse Dynamics (OpenSim_Reference_Loader, D.Mass ile ölçekli).
%      Analitik hareket -> indirgenmiş plant ters dinamiği J.*ddq_ref + 0.7*dq_ref
%                          (yerçekimi/yer tepkisi yok; değerler küçüktür, gerçek biyolojik moment DEĞİL).
%   'offline': plant değişmez; tau_h = tau_bio - tau_exo koşudan sonra hesaplanır.
%   'simulate' (closed_loop): insan plant içindedir.
%      J·q̈ = tau_h + tau_exo − d(t) − c·q̇,   d = tau_bio − J·q̈_ref − c·q̇_ref   (sanal çevre yükü, c = 0.7)
%      tau_exo = sat(tc + assist·tau_bio, cfg.TorqueLimits)   (o.ControlPeriod'da ZOH, varsayılan 1 ms;
%                                                             tc geri besleme, assist ile ölçeklenmez)
%      tau_h   = (1−assist)·ffAcc·tau_bio − Kh·e − Dh·ė        (ExoOn=false: tau_exo = 0, ileri besleme ffAcc·tau_bio)
%      Kh = KhScale·stiffMult·max(J·(2π f_h)², Kmin),  Dh = DhScale·2ζ·sqrt(Kh0·J)   (Kh0 = ölçeksiz Kh)
%      Plant o.Substeps alt adımda (varsayılan 10 → 1 ms) yarı örtük Euler ile çözülür; açı limitinde
%      o eklemin hızı sıfırlanır. Başlangıç q(0) = q_ref(0), dq(0) = dq_ref(0) (aynı limit kuralıyla kırpılır).
%      Enerji: Motor_Model alt adım çözünürlüğünde, trapz ile.
%
%   İnsan parametreleri V3 (EXOSKELETON_PROJECT_V3/01_Human_Model/Human_Parameters.m:132-137)
%   değerleridir ve VARSAYIMSALDIR (ölçülmüş değildir).

switch lower(op)
    case 'defaults'
        D = varargin{1};  M = D.Mass;
        P = struct();
        P.Kmin      = [400 300 300 400 300 300]'*M/75;  % N·m/rad, minimum eklem rijitliği (varsayımsal)
        P.stiffMult = 2.0;                               % insan rijitlik çarpanı (varsayımsal)
        P.f_h       = 2.0;                               % Hz, insan geri besleme bant genişliği (varsayımsal)
        P.zeta      = 0.7;                               % sönüm oranı (varsayımsal)
        P.ffAcc     = 0.92;                              % ileri besleme doğruluğu (varsayımsal)
        P.Source    = 'V3 Human_Parameters.m P.neuro (varsayımsal)';
        varargout{1} = P;

    case 'options'
        if nargin < 2 || isempty(varargin{1}), opts = struct(); else, opts = varargin{1}; end
        o = struct('HumanModel','none','ExoOn',true,'KhScale',1,'DhScale',1,'Substeps',10, ...
            'ControlPeriod',1e-3,'HumanParams',struct());
        f = fieldnames(opts);
        for i = 1:numel(f)
            if ~isfield(o,f{i}), error('Human_Torque_Model:opt','Bilinmeyen seçenek: %s',f{i}); end
            o.(f{i}) = opts.(f{i});
        end
        o.HumanModel = lower(char(o.HumanModel));
        if ~any(strcmp(o.HumanModel,{'none','offline','closed_loop'}))
            error('Human_Torque_Model:mode','HumanModel: none | offline | closed_loop (verilen: %s)',o.HumanModel);
        end
        if ~strcmp(o.HumanModel,'closed_loop') && ~o.ExoOn
            error('Human_Torque_Model:exoOn','ExoOn=false yalnız closed_loop modunda anlamlıdır.');
        end
        varargout{1} = o;

    case 'demand'
        [t, motion, D, J, dqref] = varargin{1:5};
        t = t(:)';
        if isML(motion)
            [~,~,tb,mi] = Motion_Library('sample', motion, t, D);
            src = ['Motion_Library: ' mi.TauSource];
        elseif isOpenSim(motion)
            [~,~,tb] = OpenSim_Reference_Loader('sample', t, 0, D.Mass);
            src = sprintf('OpenSim Inverse Dynamics (gait2354 subject01), kütle %.1f kg''a ölçekli', D.Mass);
        else
            dt = t(2) - t(1);
            ddqref = gradient(dqref, dt);
            tb = J(:).*ddqref + 0.7*dqref;
            src = 'İndirgenmiş plant ters dinamiği J*ddq_ref + 0.7*dq_ref (yerçekimi/yer tepkisi yok)';
        end
        varargout{1} = tb;  varargout{2} = src;

    case 'offline'
        [R, J] = varargin{1:2};
        [tb, src] = Human_Torque_Model('demand', R.Time, R.Motion, R.Profile, J, R.DQRef);
        R.TorqueBio = tb;
        R.TorqueBioSource = src;
        R.TorqueHuman = tb - R.Torque;
        R.HumanEffort = Human_Effort(R.TorqueHuman, R.DQ, R.Time);
        R.HumanModel = 'offline';
        R.HumanModelNote = ['offline: plant değişmedi, tau_h = tau_bio - tau_exo koşudan sonra hesaplandı. ' ...
            'Dış iskelet yükü görmediği için tau_exo küçüktür; tau_h ~ tau_bio beklenir.'];
        varargout{1} = R;

    case 'simulate'
        varargout{1} = simulateClosedLoop(varargin{:});

    case 'scenario'
        % Kullanıcı senaryosu -> closed_loop seçenekleri (10.12.2026, varsayımsal).
        %   'saglikli': Kh x1, Dh x1.   'zayif': Kh x0.2, Dh x sqrt(0.2) (sönüm oranı korunur).
        switch lower(varargin{1})
            case 'saglikli', s = struct('HumanModel','closed_loop','KhScale',1,'DhScale',1);
            case 'zayif',    s = struct('HumanModel','closed_loop','KhScale',0.2,'DhScale',sqrt(0.2));
            otherwise, error('Human_Torque_Model:scenario','Senaryo: saglikli | zayif');
        end
        varargout{1} = s;

    otherwise
        error('Human_Torque_Model:op','Bilinmeyen işlem: %s',op);
end
end

function tf = isOpenSim(motion)
tf = any(strcmpi(string(motion),["OpenSim_Gait2354","OpenSim Yürüme"]));
end

function tf = isML(motion)
tf = strncmpi(char(string(motion)),'ML_',3);
end

% ---------------------------------------------------------------------------------------------
function R = simulateClosedLoop(ctrlFun, ctrlName, D, motion, duration, assist, cfg, J, o)
dt = cfg.SampleTime;  t = (0:dt:duration)';  N = numel(t);
ns = max(1,round(o.Substeps));  dts = dt/ns;  Nf = (N-1)*ns + 1;  ts = (0:Nf-1)'*dts;
idx = 1:ns:Nf;                                    % kontrol anları ince ızgarada
J = J(:);  c = 0.7;  limits = cfg.TorqueLimits(:);
lo = deg2rad(cfg.AngleLimitsDeg(:,1));  hi = deg2rad(cfg.AngleLimitsDeg(:,2));

% Referans, talep ve yük (ince ızgara)
if isML(motion)
    [qf,dqf] = Motion_Library('sample', motion, ts', D);
elseif isOpenSim(motion)
    [qf,dqf] = OpenSim_Reference_Loader('sample', ts', 0);
else
    qf = zeros(6,Nf);  dqf = zeros(6,Nf);
    for i = 1:Nf, [qf(:,i),dqf(:,i)] = Motion_Generator(ts(i),motion,0); end
end
ddqf = gradient(dqf, dts);
[tbf, src] = Human_Torque_Model('demand', ts, motion, D, J, dqf);
dload = tbf - J.*ddqf - c*dqf;

% İnsan parametreleri (varsayımsal) ve kazançlar
P = Human_Torque_Model('defaults', D);
f = fieldnames(o.HumanParams);
for i = 1:numel(f), P.(f{i}) = o.HumanParams.(f{i}); end
wh = 2*pi*P.f_h;
Kh0 = P.stiffMult*max(J*wh^2, P.Kmin(:));
Kh  = o.KhScale*Kh0;
Dh  = o.DhScale*2*P.zeta*sqrt(Kh0.*J);
if o.ExoOn, ffH = (1-assist)*P.ffAcc; else, ffH = P.ffAcc; end

% Durum ve kayıtlar
q = qf(:,1);  dq = dqf(:,1);  state = [];
out0 = (q > hi) | (q < lo);                       % başlangıç da açı limitine uyar (OpenSim diz q(0) = -0.004 deg)
q = min(max(q,lo),hi);  dq(out0) = 0;
Q = nan(6,N);  DQ = nan(6,N);  TE = nan(6,N);
qF = nan(6,Nf);  dqF = nan(6,Nf);  teF = nan(6,Nf);  thF = nan(6,Nf);
qF(:,1) = q;  dqF(:,1) = dq;
% Kontrol periyodu (alt adımın tam katı olmalı)
Tc = o.ControlPeriod;  if isempty(Tc), Tc = dt; end
nHold = round(Tc/dts);
if nHold < 1 || abs(nHold*dts - Tc) > 1e-12
    error('Human_Torque_Model:ControlPeriod','ControlPeriod (%.4g s) alt adımın (%.4g s) tam katı olmalı.',Tc,dts);
end
Tc = nHold*dts;

sat = zeros(6,1);  nCtrl = 0;  limHits = zeros(6,1);  te = zeros(6,1);
stable = true;  kEnd = N;
for i = 1:Nf-1
    rec = mod(i-1,ns) == 0;                       % kayıt anı (cfg.SampleTime ızgarası)
    if rec, k = (i-1)/ns + 1;  Q(:,k) = q;  DQ(:,k) = dq; end
    if o.ExoOn && mod(i-1,nHold) == 0
        [tc,state] = ctrlFun(qf(:,i), q, dqf(:,i), dq, state, Tc, limits, J);
        raw = tc + assist*tbf(:,i);
        te = min(max(raw,-limits),limits);
        sat = sat + (abs(raw) > limits);  nCtrl = nCtrl + 1;
    end
    if rec, TE(:,k) = te; end
    th = ffH*tbf(:,i) - Kh.*(q - qf(:,i)) - Dh.*(dq - dqf(:,i));
    thF(:,i) = th;  teF(:,i) = te;
    ddq = (te + th - dload(:,i) - c*dq)./J;
    dq = dq + dts*ddq;
    q  = q + dts*dq;
    out = (q > hi) | (q < lo);
    q = min(max(q,lo),hi);  dq(out) = 0;  limHits = limHits + out;
    qF(:,i+1) = q;  dqF(:,i+1) = dq;
    if ~all(isfinite([q;dq])), stable = false; kEnd = ceil(i/ns); break; end
end
if stable
    Q(:,N) = q;  DQ(:,N) = dq;  TE(:,N) = TE(:,N-1);
    thF(:,Nf) = ffH*tbf(:,Nf) - Kh.*(q - qf(:,Nf)) - Dh.*(dq - dqf(:,Nf));
    teF(:,Nf) = te;
end

% Enerji: alt adım çözünürlüğünde, trapz
m = Motor_Model(teF, dqF, cfg.Motor);
Pw = sum(m.ElectricalPower,1);
E = struct('Time',ts','TimePower',Pw,'EnergyJ',trapz(ts',Pw),'EnergyWh',trapz(ts',Pw)/3600, ...
    'PeakPowerW',max(Pw),'MeanPowerW',mean(Pw),'Motor',m, ...
    'Method',sprintf('trapz, alt adım dt = %.4g s (Motor_Model; verim + bakır kaybı modeli, V·I değil)',dts));

err = qf(:,idx) - Q;
R = struct('Time',t,'Q',Q,'DQ',DQ,'QRef',qf(:,idx),'DQRef',dqf(:,idx),'Torque',TE, ...
    'RMSE',sqrt(mean(err.^2,2)),'MAE',mean(abs(err),2),'MaxError',max(abs(err),[],2), ...
    'Energy',E,'Motion',motion,'Controller',ctrlName,'Assist',assist,'Profile',D, ...
    'ModelType','Reduced-order plant + closed-loop human (V3 tipi, varsayımsal) + tau_bio yükü; not Simscape Multibody');
R.PeakTorque = max(abs(TE),[],2);  R.RMSTorque = sqrt(mean(TE.^2,2));
R.Stable = stable && all(isfinite(Q(:))) && all(isfinite(DQ(:))) && all(isfinite(TE(:)));
R.HumanModel = 'closed_loop';
R.ExoOn = o.ExoOn;
R.TorqueHuman = thF(:,idx);
R.TorqueBio = tbf(:,idx);
R.TorqueBioSource = src;
R.HumanEffort = Human_Effort(thF, dqF, ts);
R.HumanParams = P;  R.HumanParams.Kh = Kh;  R.HumanParams.Dh = Dh;
R.HumanParams.KhScale = o.KhScale;  R.HumanParams.DhScale = o.DhScale;
R.SatFrac = sat/max(nCtrl,1);
R.LimitHitFrac = limHits/((N-1)*ns);
R.Substeps = ns;  R.ControlPeriod = Tc;  R.AbortStep = kEnd;
R.Fine = struct('Time',ts,'Q',qF,'DQ',dqF,'QRef',qf,'TorqueExo',teF,'TorqueHuman',thF,'TorqueBio',tbf);
R.HumanModelNote = ['closed_loop: insan plant içinde; tau_bio sanal çevre yükü olarak eklendi. ' ...
    'Simülasyon sonucu; insan parametreleri (V3) varsayımsaldır.'];
end
