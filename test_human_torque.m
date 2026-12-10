function report = test_human_torque(part)
%TEST_HUMAN_TORQUE  İnsan torku modelini (Human_Torque_Model, Human_Effort) doğrular.
%   test_human_torque('offline')       offline mod kontrolleri
%   test_human_torque('closed_loop')   closed_loop mod kontrolleri + Kh/Dh hassasiyet taraması
%   test_human_torque('all')           ikisi birden (varsayılan)
%   Çıktılar: 06_Results\20261210_opensim\HumanTorque_<bölüm>_<zaman>.csv
%   Tüm sayılar simülasyon sonucudur; insan parametreleri varsayımsaldır.

if nargin < 1, part = 'all'; end
cfg = setup_project();
stamp = char(datetime('now','Format','yyyyMMdd_HHmmss'));
outDir = fullfile(cfg.Root,'06_Results','20261210_opensim');
if ~isfolder(outDir), mkdir(outDir); end
D = Human_Parameters(1.75,75);
ctrls = {'PID','IMPEDANCE','MPC','HYBRID'};
mot = 'OpenSim_Gait2354';

checks = {}; status = {}; detail = {};
    function add(name, ok, msg)
        checks{end+1} = name; status{end+1} = ternary(ok,'PASS','FAIL'); detail{end+1} = msg;
    end
    function addInfo(name, msg)
        checks{end+1} = name; status{end+1} = 'INFO'; detail{end+1} = msg;
    end
    function R = run1(ctrl, motion, opts)
        if strcmp(ctrl,'HYBRID')
            R = Hybrid_Simulation_Manager(D,motion,cfg.Duration,cfg.Assist,cfg,opts);
        else
            R = Simulation_Manager(D,motion,ctrl,cfg.Duration,cfg.Assist,cfg,opts);
        end
    end

%% OFFLINE
if any(strcmpi(part,{'offline','all'}))
    rows = cell(numel(ctrls),8);
    for i = 1:numel(ctrls)
        Rn = run1(ctrls{i}, mot, struct());
        Ro = run1(ctrls{i}, mot, struct('HumanModel','offline'));
        closure = max(abs(Ro.TorqueHuman(:) + Ro.Torque(:) - Ro.TorqueBio(:)));
        add(['offline ' ctrls{i} ': tau_h + tau_exo = tau_bio'], closure < 1e-12, sprintf('maks fark %.2e N·m',closure));
        same = isequal(Rn.Q,Ro.Q) && isequal(Rn.Torque,Ro.Torque) && isequal(Rn.RMSE,Ro.RMSE) && isequal(Rn.Energy,Ro.Energy);
        add(['offline ' ctrls{i} ': plant none ile aynı'], same, '');
        H = Ro.HumanEffort;
        okH = all(isfinite([H.RMS_Nm;H.Peak_Nm;H.PosWork_J;H.AbsWork_J])) && all(H.PosWork_J >= 0) && all(H.AbsWork_J >= H.PosWork_J - 1e-12);
        add(['offline ' ctrls{i} ': efor metrikleri tutarlı'], okH, sprintf('RMS %.2f N·m, PozİŞ %.1f J',H.TotalRMS_Nm,H.TotalPosWork_J));
        rows(i,:) = {ctrls{i}, mean(Ro.RMSE), Ro.Energy.EnergyJ, H.TotalRMS_Nm, H.RMS_Nm(3), H.Peak_Nm(3), H.TotalPosWork_J, H.TotalAbsWork_J};
    end
    % tau_bio kütle ölçeklemesi: t = 0.5 s'de beklenen (72.6 kg) değer x 75/72.6
    k = find(abs(Ro.Time-0.5) < 1e-9, 1);
    expTau = [-2.528 45.681 -99.298 -7.563 10.53 1.249]*D.Mass/72.6;
    add('tau_bio(0.5) kütleye ölçekli', max(abs(Ro.TorqueBio(:,k)'-expTau)) < 0.05, mat2str(round(Ro.TorqueBio(:,k)',3)));
    % analitik hareket
    Ra = run1('PID','Yürüme',struct('HumanModel','offline'));
    add('offline analitik hareket (Yürüme)', all(isfinite(Ra.TorqueHuman(:))) && contains(Ra.TorqueBioSource,'plant'), Ra.TorqueBioSource);
    % hatalı seçenek reddedilir
    try
        run1('PID',mot,struct('HumanModel','offline','ExoOn',false));  ok = false;
    catch
        ok = true;
    end
    add('ExoOn=false offline''da reddedilir', ok, '');
    T = cell2table(rows,'VariableNames',{'Controller','MeanRMSE_rad','ExoEnergy_J','HumanRMS_Nm', ...
        'HumanRMS_AnkleR_Nm','HumanPeak_AnkleR_Nm','HumanPosWork_J','HumanAbsWork_J'});
    writetable(T, fullfile(outDir,['HumanTorque_offline_' stamp '.csv']));
    disp(T);
end

%% CLOSED_LOOP
if any(strcmpi(part,{'closed_loop','all'}))
    lim = cfg.TorqueLimits(:);
    lo = deg2rad(cfg.AngleLimitsDeg(:,1)) - 1e-12;  hi = deg2rad(cfg.AngleLimitsDeg(:,2)) + 1e-12;
    CL = struct('HumanModel','closed_loop');

    % 1) Nominal karşılaştırma (Kh, Dh x1)
    rows = cell(numel(ctrls),10);
    for i = 1:numel(ctrls)
        R = run1(ctrls{i}, mot, CL);
        okLim = all(abs(R.Fine.TorqueExo(:)) <= repmat(lim,size(R.Fine.TorqueExo,2),1) + 1e-12);
        okQ = all(all(R.Fine.Q >= lo & R.Fine.Q <= hi));
        add(['closed_loop ' ctrls{i} ': kararlı, tork ve açı sınırları içinde'], R.Stable && okLim && okQ, ...
            sprintf('RMSE %.4f rad, E %.1f J, insan RMS %.2f N·m',mean(R.RMSE),R.Energy.EnergyJ,R.HumanEffort.TotalRMS_Nm));
        H = R.HumanEffort;
        rows(i,:) = {ctrls{i}, mean(R.RMSE), R.Energy.EnergyJ, max(R.PeakTorque), H.TotalRMS_Nm, H.RMS_Nm(3), ...
            H.TotalPosWork_J, H.TotalAbsWork_J, R.SatFrac(3), max(R.LimitHitFrac)};
    end
    T = cell2table(rows,'VariableNames',{'Controller','MeanRMSE_rad','ExoEnergy_J','ExoPeak_Nm','HumanRMS_Nm', ...
        'HumanRMS_AnkleR_Nm','HumanPosWork_J','HumanAbsWork_J','ExoSatFrac_AnkleR','MaxLimitHitFrac'});
    writetable(T, fullfile(outDir,['HumanTorque_closed_loop_nominal_' stamp '.csv']));
    disp(T);
    add('closed_loop enerji alt adım çözünürlüğünde (trapz)', contains(R.Energy.Method,'trapz') && ...
        numel(R.Energy.TimePower) == numel(R.Fine.Time), R.Energy.Method);

    % 2) Dış iskelet kapalı (ExoOn=false)
    R0 = run1('PID', mot, struct('HumanModel','closed_loop','ExoOn',false));
    add('ExoOn=false: tau_exo = 0', R0.Stable && all(R0.Fine.TorqueExo(:) == 0), '');
    addInfo('ExoOn=false: yalnız insan', sprintf('RMSE %.4f rad (%.2f deg), insan RMS %.2f N·m, pozitif iş %.1f J', ...
        mean(R0.RMSE), mean(R0.RMSE)*180/pi, R0.HumanEffort.TotalRMS_Nm, R0.HumanEffort.TotalPosWork_J));

    % 3) Alt adım yakınsaması (10 -> 20)
    R10 = run1('PID', mot, CL);
    R20 = run1('PID', mot, struct('HumanModel','closed_loop','Substeps',20));
    rel = abs(mean(R20.RMSE)-mean(R10.RMSE))/mean(R10.RMSE);
    relE = abs(R20.Energy.EnergyJ-R10.Energy.EnergyJ)/R10.Energy.EnergyJ;
    add('Alt adım yakınsaması (10 vs 20): RMSE ve enerji farkı < %5', rel < 0.05 && relE < 0.05, ...
        sprintf('RMSE fark %.2f%%, enerji fark %.2f%%',100*rel,100*relE));

    % 4) Analitik hareket
    Ra = run1('PID','Yürüme',CL);
    add('closed_loop analitik hareket (Yürüme) kararlı', Ra.Stable, sprintf('RMSE %.4f rad',mean(Ra.RMSE)));

    % 5) Destek taraması (PID)
    as = 0:0.2:1;  hr = zeros(size(as));  ee = zeros(size(as));  rr = zeros(size(as));
    for i = 1:numel(as)
        Ri = Simulation_Manager(D,mot,'PID',cfg.Duration,as(i),cfg,CL);
        hr(i) = Ri.HumanEffort.TotalRMS_Nm;  ee(i) = Ri.Energy.EnergyJ;  rr(i) = mean(Ri.RMSE);
    end
    writetable(table(as',rr',ee',hr','VariableNames',{'Assist','MeanRMSE_rad','ExoEnergy_J','HumanRMS_Nm'}), ...
        fullfile(outDir,['HumanTorque_closed_loop_assist_' stamp '.csv']));
    add('Destek arttıkça insan RMS eforu azalır (PID)', all(diff(hr) <= 1e-9), mat2str(round(hr,2)));
    addInfo('Destek taraması dış iskelet enerjisi (J)', mat2str(round(ee,1)));
    addInfo('Destek taraması RMSE (rad)', mat2str(round(rr,4)));

    % 6) Kh/Dh hassasiyet taraması
    sc = [0.5 1 2];
    srows = {};  summ = {};
    nomRank = '';
    for a = sc
        for b = sc
            o = struct('HumanModel','closed_loop','KhScale',a,'DhScale',b);
            r = zeros(numel(ctrls),1);  e = r;  h = r;  st = true;
            for i = 1:numel(ctrls)
                R = run1(ctrls{i}, mot, o);
                r(i) = mean(R.RMSE);  e(i) = R.Energy.EnergyJ;  h(i) = R.HumanEffort.TotalRMS_Nm;  st = st && R.Stable;
                srows(end+1,:) = {a, b, ctrls{i}, r(i), e(i), h(i), R.Stable}; %#ok<AGROW>
            end
            [~,oR] = sort(r);  [~,oE] = sort(e);  [~,oH] = sort(h);
            rk = strjoin(ctrls(oR),' < ');
            if a == 1 && b == 1, nomRank = rk; end
            spread = (max(r)-min(r))/mean(r);
            summ(end+1,:) = {a, b, rk, strjoin(ctrls(oE),' < '), strjoin(ctrls(oH),' < '), 100*spread, st}; %#ok<AGROW>
        end
    end
    S = cell2table(srows,'VariableNames',{'KhScale','DhScale','Controller','MeanRMSE_rad','ExoEnergy_J','HumanRMS_Nm','Stable'});
    writetable(S, fullfile(outDir,['HumanTorque_closed_loop_sensitivity_' stamp '.csv']));
    U = cell2table(summ,'VariableNames',{'KhScale','DhScale','Rank_RMSE','Rank_Energy','Rank_HumanRMS','RMSE_Spread_pct','AllStable'});
    U.SameRMSERankAsNominal = strcmp(U.Rank_RMSE, nomRank);
    writetable(U, fullfile(outDir,['HumanTorque_closed_loop_ranking_' stamp '.csv']));
    disp(U);
    add('Hassasiyet taraması: 36 koşunun hepsi kararlı', all(U.AllStable), '');
    addInfo('Nominal RMSE sıralaması (Kh x1, Dh x1)', nomRank);
    addInfo('RMSE sıralaması nominal ile aynı kalan kombinasyon', sprintf('%d/9',sum(U.SameRMSERankAsNominal)));
    addInfo('Kontrolcüler arası RMSE yayılımı (%)', sprintf('min %.1f, nominal %.1f, maks %.1f', ...
        min(U.RMSE_Spread_pct), U.RMSE_Spread_pct(U.KhScale==1 & U.DhScale==1), max(U.RMSE_Spread_pct)));
end

report = table(checks',status',detail','VariableNames',{'Check','Status','Detail'});
writetable(report, fullfile(outDir,['HumanTorque_checks_' part '_' stamp '.csv']));
disp(report);
fprintf('%d/%d kontrol PASS (%d bilgi satırı)\n', sum(strcmp(status,'PASS')), ...
    sum(~strcmp(status,'INFO')), sum(strcmp(status,'INFO')));
end

function y = ternary(c,a,b), if c, y = a; else, y = b; end, end
