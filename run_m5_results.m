function out = run_m5_results(parts)
%RUN_M5_RESULTS  M5 tez sonuçları (10.12.2026). SİMÜLASYON SONUCU (SIL).
%   run_m5_results            tüm bölümler;  run_m5_results({'A'}) yalnız A, vb.
%   A: Kontrolcü karşılaştırması (Simscape, dış iskelet kütleli): 5 hareket x 4 kontrolcü x 2 senaryo,
%      destek %60, 4 s; her hareket/senaryo için dış iskelet kapalı taban çizgisi (efor azalması).
%      Zayıf senaryoda ek varyant 'PID-PSO': destek %60, kazanç ölçeği g PSO ile (sayısal çekirdek, 1B, 8x6),
%      amaç: RMSE <= 2 deg ve efor azalması >= %30 kısıtları altında en düşük enerji; Simscape'te doğrulanır.
%   B: Destek taraması (Simscape, PID): %0..100 (%10 adım), 5 hareket x 2 senaryo.
%   S: Kısıtlı seçim (Karar, kullanıcı): efor azalması >= %30 ve RMSE <= 2 deg olanlar içinde enerjisi en düşük
%      ayar (aday: B taraması + A'daki %60 kontrolcüleri + PID-PSO). Enerji–efor Pareto grafiği (300 dpi);
%      eşit ağırlıklı J = (E/E0 + RMSE/RMSE0 + Efor/Efor0)/3 noktası (taramada en küçük J) işaretlenir.
%   C: Enerji optimizasyonu (PSO ve GA, toolbox'sız): yürüme, PID; değişkenler destek oranı a ve geri besleme
%      kazanç ölçeği g (tc -> g*tc; PID'de Kp, Ki, Kd birlikte ölçeklenir). Değerlendirme sayısal çekirdekte
%      (closed_loop; Simscape ile farkı <= %2.1, test_m3_closed_loop); en iyi noktalar Simscape'te doğrulanır.
%      J = (E/E0 + RMSE/RMSE0 + Efor/Efor0)/3 + 10*[RMSE > 2 deg]   (0: PID, %60, g = 1)
%      Karar: ağırlıklar eşit (1/3); kullanıcı ağırlık vermedi, önerilen seçenek uygulandı.
%   W: J ağırlık duyarlılığı (sayısal çekirdek, PSO): w = [wE wRMSE wEfor] dört set; optimumun kayması.
%   P: A/B/C grafiklerini CSV'lerden yeniden çizer (simülasyon koşmaz).
%   Çıktı: 06_Results\20261210_m5\*.csv, *.png. İnsan (V3), motor, dişli, dış iskelet kütlesi varsayımsaldır.

if nargin < 1 || isempty(parts), parts = {'A','B','C'}; end
cfg = setup_project();  root = cfg.Root;
addpath(fullfile(root,'02_Exoskeleton_Model'));
outDir = fullfile(root,'06_Results','20261210_m5');  if ~isfolder(outDir), mkdir(outDir); end
D = Human_Parameters(1.75,75);  dur = 4;
mot = {'ML_Yurume','ML_Merdiven_Cikma','ML_Merdiven_Inme','ML_Comelme','ML_One_Egilme'};
motTR = {'Yürüme','Merdiven çıkma','Merdiven inme','Çömelme','Öne eğilme'};
ctl = {'PID','IMPEDANCE','MPC','HYBRID'};  ctlTR = {'PID','Empedans','MPC','Hibrit'};
scn = {'saglikli','zayif'};
C4 = double([0x25 0x7d 0xe0; 0xf4 0x72 0x30; 0x00 0xb8 0x94; 0xf2 0xa6 0x00])/255;   % kategorik 1-4, sabit sıra
out = struct();

% ============================================================== A
if any(strcmp(parts,'A'))
    rows = {};
    for s = 1:2
        for m = 1:numel(mot)
            o = Human_Torque_Model('scenario',scn{s});  o0 = o;  o0.ExoOn = false;
            R0 = Simscape_Simulation_Manager(D,mot{m},'PID',dur,0.6,cfg,o0,struct('ExoMass',true));
            h0 = R0.HumanEffort.TotalRMS_Nm;
            rows(end+1,:) = rowA(scn{s},motTR{m},'EXO KAPALI',R0,h0); %#ok<AGROW>
            for c = 1:numel(ctl)
                R = Simscape_Simulation_Manager(D,mot{m},ctl{c},dur,0.6,cfg,o,struct('ExoMass',true));
                rows(end+1,:) = rowA(scn{s},motTR{m},ctlTR{c},R,h0); %#ok<AGROW>
                fprintf('A %s %-15s %-9s RMSE %.2f E %.0f J P %.0f W efor azalma %.1f%%\n', scn{s}, motTR{m}, ctlTR{c}, ...
                    rows{end,4}, rows{end,5}, rows{end,6}, rows{end,9});
            end
        end
    end
    % --- Zayıf senaryo: PID-PSO varyantı (g optimize; elle ayar YOK) ---
    oW = Human_Torque_Model('options', Human_Torque_Model('scenario','zayif'));  oW0 = oW;  oW0.ExoOn = false;
    for m = 1:numel(mot)
        h0n = simN(mot{m}, 0.6, 1, oW0).HumanEffort.TotalRMS_Nm;
        costG = @(g) gCost(simN(mot{m}, 0.6, g, oW), h0n);
        rng(20+m);  Pg = PSO_Optimization(costG, 0.25, 4, 8, 6);  g = Pg.BestParameters;
        R0 = Simscape_Simulation_Manager(D,mot{m},'PID',dur,0.6,cfg,oW0,struct('ExoMass',true));
        R = Simscape_Simulation_Manager(D,mot{m},'PID',dur,0.6,cfg,oW,struct('ExoMass',true,'GainScale',g));
        rows(end+1,:) = rowA('zayif',motTR{m},'PID-PSO',R,R0.HumanEffort.TotalRMS_Nm,g); %#ok<AGROW>
        fprintf('A zayif %-15s PID-PSO g=%.2f RMSE %.2f P %.0f W efor azalma %.1f%%\n', motTR{m}, g, rows{end,4}, rows{end,6}, rows{end,9});
    end
    TA = cell2table(rows,'VariableNames',{'Senaryo','Hareket','Kontrolcu','RMSE_deg','Enerji_J','OrtGuc_W', ...
        'Batarya200Wh_saat','InsanRMS_Nm','EforAzalma_pct','InsanPozIs_J','TepeTork_Nm','TorkDoyma_pct', ...
        'GerilimDoyma_pct','Kararli','KazancOlcegi'});
    writetable(TA, fullfile(outDir,'M5_A_controller_comparison.csv'));
    out.A = TA;
    for s = 1:2, plotA(TA, scn{s}, motTR, ctlTR, C4, outDir); end
end

% ============================================================== B
if any(strcmp(parts,'B'))
    av = 0:0.1:1;  rows = {};
    for s = 1:2
        o = Human_Torque_Model('scenario',scn{s});  o0 = o;  o0.ExoOn = false;
        for m = 1:numel(mot)
            R0 = Simscape_Simulation_Manager(D,mot{m},'PID',dur,0.6,cfg,o0,struct('ExoMass',true));
            h0 = R0.HumanEffort.TotalRMS_Nm;
            for a = av
                R = Simscape_Simulation_Manager(D,mot{m},'PID',dur,a,cfg,o,struct('ExoMass',true));
                rows(end+1,:) = {scn{s}, motTR{m}, 100*a, mean(R.RMSE)*180/pi, R.Energy.EnergyJ, R.Energy.EnergyJ/dur, ...
                    R.HumanEffort.TotalRMS_Nm, 100*(1 - R.HumanEffort.TotalRMS_Nm/h0), 100*max(R.SatFrac), R.Stable}; %#ok<AGROW>
                fprintf('B %s %-15s a=%3.0f%% RMSE %.2f P %.0f W efor azalma %.1f%%\n', scn{s}, motTR{m}, 100*a, rows{end,4}, rows{end,6}, rows{end,8});
            end
        end
    end
    TB = cell2table(rows,'VariableNames',{'Senaryo','Hareket','Destek_pct','RMSE_deg','Enerji_J','OrtGuc_W','InsanRMS_Nm', ...
        'EforAzalma_pct','TorkDoyma_pct','Kararli'});
    writetable(TB, fullfile(outDir,'M5_B_assist_sweep.csv'));
    out.B = TB;
    for s = 1:2, plotB(TB(strcmp(TB.Senaryo,scn{s}),:), motTR, scn{s}, outDir); end
end

% ============================================================== S
if any(strcmp(parts,'S'))
    TA = readtable(fullfile(outDir,'M5_A_controller_comparison.csv'),'TextType','char');
    TB = readtable(fullfile(outDir,'M5_B_assist_sweep.csv'),'TextType','char');
    out.S = selectAndPareto(TA, TB, scn, motTR, outDir);
end

% ============================================================== P
if any(strcmp(parts,'P'))
    TA = readtable(fullfile(outDir,'M5_A_controller_comparison.csv'),'TextType','char');
    for s = 1:2, plotA(TA, scn{s}, motTR, ctlTR, C4, outDir); end
    TB = readtable(fullfile(outDir,'M5_B_assist_sweep.csv'),'TextType','char');
    for s = 1:2, plotB(TB(strcmp(TB.Senaryo,scn{s}),:), motTR, scn{s}, outDir); end
    TH = readtable(fullfile(outDir,'M5_C_optimization_history.csv'),'TextType','char');
    TC = readtable(fullfile(outDir,'M5_C_optimization_best.csv'),'TextType','char');
    plotC(TH, TC, C4, outDir);
end

% ============================================================== C / W
if any(strcmp(parts,'C')) || any(strcmp(parts,'W'))
    o = Human_Torque_Model('scenario','saglikli');  o = Human_Torque_Model('options',o);
    mo = 'ML_Yurume';  durC = 2*1.235;                          % iki yürüyüş çevrimi (Karar: hız için)
    L = [D.ThighR D.ShankR .12 D.ThighL D.ShankL .12];
    mm = [D.SegmentMass.Thigh D.SegmentMass.Shank D.SegmentMass.Foot D.SegmentMass.Thigh D.SegmentMass.Shank D.SegmentMass.Foot];
    Jn = max(mm.*(L.^2)/3,0.025)';
    sim1 = @(x) Human_Torque_Model('simulate', @(qr,q,dqr,dq,st,h,lim,In) scaleCtl(x(2),qr,q,dqr,dq,st,h,lim,In), ...
        'PID', D, mo, durC, x(1), cfg, Jn, o);
    R0 = sim1([0.6 1]);
    ref = [R0.Energy.EnergyJ, mean(R0.RMSE), R0.HumanEffort.TotalRMS_Nm];
    hist = zeros(0,6);  w = [1 1 1]/3;
    cost = @(x) Jcost(x);
    lb = [0 0.25];  ub = [1 4];
    if any(strcmp(parts,'W'))
        Wset = [1 1 1; 1 1 2; 1 1 4; 2 1 1];  Wn = {'eşit (1,1,1)','efor x2 (1,1,2)','efor x4 (1,1,4)','enerji x2 (2,1,1)'};
        rows = {};
        for i = 1:size(Wset,1)
            w = Wset(i,:)/sum(Wset(i,:));  rng(10+i);
            Pw = PSO_Optimization(cost, lb, ub, 10, 8);  x = Pw.BestParameters(:)';  Rn = sim1(x);
            rows(end+1,:) = {Wn{i}, w(1), w(2), w(3), 100*x(1), x(2), Rn.Energy.EnergyJ, mean(Rn.RMSE)*180/pi, ...
                Rn.HumanEffort.TotalRMS_Nm, 100*(Rn.Energy.EnergyJ/ref(1) - 1), 100*(Rn.HumanEffort.TotalRMS_Nm/ref(3) - 1)}; %#ok<AGROW>
            fprintf('W %-18s a %.0f%% g %.2f E %.0f J efor %.1f N·m\n', Wn{i}, 100*x(1), x(2), rows{end,7}, rows{end,9});
        end
        TW = cell2table(rows,'VariableNames',{'Agirlik','wE','wRMSE','wEfor','Destek_pct','KazancOlcegi','E_J', ...
            'RMSE_deg','InsanRMS_Nm','DeltaE_pct','DeltaEfor_pct'});
        writetable(TW, fullfile(outDir,'M5_W_weight_sensitivity.csv'));  disp(TW);
        plotW(TW, C4, outDir);  out.W = TW;
    end
end
if any(strcmp(parts,'C'))
    w = [1 1 1]/3;  hist = zeros(0,6);                         % W bölümünden bağımsız
    rng(1);  tic;  P = PSO_Optimization(cost, lb, ub, 10, 8);  tP = toc;
    nP = size(hist,1);
    rng(2);  tic;  G = Genetic_Optimization(cost, lb, ub, 10, 8);  tG = toc;
    TH = array2table(hist,'VariableNames',{'Destek','KazancOlcegi','J','Enerji_J','RMSE_deg','InsanRMS_Nm'});
    TH.Yontem = [repmat({'PSO'},nP,1); repmat({'GA'},size(hist,1)-nP,1)];
    writetable(TH, fullfile(outDir,'M5_C_optimization_history.csv'));
    % En iyi noktalar: sayısal çekirdek ve Simscape (kütlesiz: doğrulama; kütleli: gerçekçi)
    pts = {'Taban (PID %60, g=1)',[0.6 1]; 'PSO',P.BestParameters(:)'; 'GA',G.BestParameters(:)'};
    rows = {};
    for i = 1:size(pts,1)
        x = pts{i,2};  Rn = sim1(x);
        Rs0 = Simscape_Simulation_Manager(D,mo,'PID',durC,x(1),cfg,o,struct('ExoMass',false,'GainScale',x(2)));
        Rs1 = Simscape_Simulation_Manager(D,mo,'PID',durC,x(1),cfg,o,struct('ExoMass',true,'GainScale',x(2)));
        rows(end+1,:) = {pts{i,1}, 100*x(1), x(2), Jof(Rn), Jof(Rs0), Jof(Rs1), Rn.Energy.EnergyJ, Rs1.Energy.EnergyJ, ...
            mean(Rn.RMSE)*180/pi, mean(Rs1.RMSE)*180/pi, Rn.HumanEffort.TotalRMS_Nm, Rs1.HumanEffort.TotalRMS_Nm}; %#ok<AGROW>
    end
    TC = cell2table(rows,'VariableNames',{'Nokta','Destek_pct','KazancOlcegi','J_sayisal','J_Simscape_kutlesiz', ...
        'J_Simscape_kutleli','E_sayisal_J','E_Simscape_kutleli_J','RMSE_sayisal_deg','RMSE_Simscape_kutleli_deg', ...
        'InsanRMS_sayisal_Nm','InsanRMS_Simscape_kutleli_Nm'});
    writetable(TC, fullfile(outDir,'M5_C_optimization_best.csv'));
    disp(TC);  fprintf('PSO %.0f s (%d değ.), GA %.0f s (%d değ.)\n', tP, nP, tG, size(hist,1)-nP);
    out.C = TC;  out.Chist = TH;
    plotC(TH, TC, C4, outDir);
end

    function R = simN(mo_, a_, g_, o_)
        % sayısal çekirdek closed_loop, PID, kazanç ölçeği g_ (tc -> g_*tc)
        L_ = [D.ThighR D.ShankR .12 D.ThighL D.ShankL .12];
        m_ = [D.SegmentMass.Thigh D.SegmentMass.Shank D.SegmentMass.Foot D.SegmentMass.Thigh D.SegmentMass.Shank D.SegmentMass.Foot];
        R = Human_Torque_Model('simulate', @(qr,q,dqr,dq,st,h,lim,In) scaleCtl(g_,qr,q,dqr,dq,st,h,lim,In), ...
            'PID', D, mo_, dur, a_, cfg, max(m_.*(L_.^2)/3,0.025)', o_);
    end
    function f = gCost(R, h0n)
        % kısıtlı seçim kuralı: uygun (RMSE <= 2, efor azalması >= %30) ise enerji; değilse büyük ceza + ihlal
        r_ = mean(R.RMSE)*180/pi;  red = 100*(1 - R.HumanEffort.TotalRMS_Nm/h0n);
        if R.Stable && r_ <= 2 && red >= 30, f = R.Energy.EnergyJ;
        else, f = 1e6 + 1e3*max(r_ - 2, 0) + 1e3*max(30 - red, 0); end
    end
    function f = Jcost(x)
        R = sim1(x(:)');  f = Jof(R);
        hist(end+1,:) = [x(:)' f R.Energy.EnergyJ mean(R.RMSE)*180/pi R.HumanEffort.TotalRMS_Nm];
    end
    function f = Jof(R)
        if ~R.Stable, f = 100; return; end
        r = mean(R.RMSE);
        f = w(1)*R.Energy.EnergyJ/ref(1) + w(2)*r/ref(2) + w(3)*R.HumanEffort.TotalRMS_Nm/ref(3) + 10*(r*180/pi > 2);
    end
end

% =============================================================================================
function [tau, st] = scaleCtl(g, qr, q, dqr, dq, st, h, lim, In)
[tau, st] = Controller_Manager('PID', qr, q, dqr, dq, st, h, lim, In);
tau = g*tau;
end

function r = rowA(sc, mt, ct, R, h0, g)
if nargin < 6, g = 1; end
E = R.Energy;  dur = R.Time(end);  P = E.EnergyJ/dur;
vs = NaN;  if isfield(E.Motor,'VoltageSatFrac'), vs = 100*max(E.Motor.VoltageSatFrac); end
r = {sc, mt, ct, mean(R.RMSE)*180/pi, E.EnergyJ, P, 200/max(P,eps), R.HumanEffort.TotalRMS_Nm, ...
    100*(1 - R.HumanEffort.TotalRMS_Nm/h0), R.HumanEffort.TotalPosWork_J, max(R.PeakTorque), ...
    100*max(R.SatFrac), vs, R.Stable, g};
end

% ---------------------------------------------------------------------------------------------
function plotA(T, sc, motTR, ctlTR, C4, outDir)
T = T(strcmp(T.Senaryo,sc) & ~strcmp(T.Kontrolcu,'EXO KAPALI'),:);
if any(strcmp(T.Kontrolcu,'PID-PSO'))
    ctlTR = [ctlTR {'PID-PSO'}];  C4 = [C4; double([0xee 0x7f 0xac])/255];   % kategorik 5 (magenta)
end
metr = {'OrtGuc_W','Ortalama elektrik gücü (W)'; 'EforAzalma_pct','İnsan eforu azalması (%), dış iskelet kapalıya göre'; ...
        'RMSE_deg','Ortalama izleme hatası RMSE (°)'};
fig = figure('Visible','off','Position',[0 0 1500 430],'Color','w');
tl = tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
for k = 1:3
    ax = nexttile(tl);  Y = zeros(numel(motTR),numel(ctlTR));
    for m = 1:numel(motTR)
        for c = 1:numel(ctlTR)
            Y(m,c) = T.(metr{k,1})(strcmp(T.Hareket,motTR{m}) & strcmp(T.Kontrolcu,ctlTR{c}));
        end
    end
    b = bar(ax, categorical(motTR,motTR), Y, 'grouped', 'BarWidth', 0.8, 'EdgeColor', 'w', 'LineWidth', 1);
    for c = 1:numel(b), b(c).FaceColor = C4(c,:); end
    styleAx(ax);  title(ax, metr{k,2}, 'FontWeight','normal');
    if k == 1, legend(ax, ctlTR, 'Location','northoutside','Orientation','horizontal','Box','off'); end
    if k == 3, yline(ax, 2, '--', 'RMSE ≤ 2°', 'Color', [0.4 0.4 0.4], 'LabelHorizontalAlignment','left', 'HandleVisibility','off'); end
end
title(tl, sprintf('M5-A Kontrolcü karşılaştırması — senaryo: %s, destek %%60, Simscape, dış iskelet kütleli (simülasyon sonucu; varsayımsal parametreler)', sc), 'FontSize', 11);
exportgraphics(fig, fullfile(outDir, sprintf('M5_A_controllers_%s.png', sc)), 'Resolution', 300);  close(fig);
end

function plotB(T, motTR, sc, outDir)
C5 = double([0x25 0x7d 0xe0; 0xf4 0x72 0x30; 0x00 0xb8 0x94; 0xf2 0xa6 0x00; 0xee 0x7f 0xac])/255;
fig = figure('Visible','off','Position',[0 0 1500 430],'Color','w');
tl = tiledlayout(fig,1,3,'TileSpacing','compact','Padding','compact');
spec = {'OrtGuc_W','Ortalama elektrik gücü (W)'; 'EforAzalma_pct','İnsan eforu azalması (%)'; 'RMSE_deg','RMSE (°)'};
for k = 1:3
    ax = nexttile(tl);  hold(ax,'on');
    for m = 1:numel(motTR)
        r = strcmp(T.Hareket, motTR{m});  x = T.Destek_pct(r);  y = T.(spec{k,1})(r);
        plot(ax, x, y, '-o', 'Color', C5(m,:), 'LineWidth', 2, 'MarkerSize', 5, 'MarkerFaceColor', C5(m,:), 'MarkerEdgeColor', 'w');
    end
    styleAx(ax);  xlabel(ax,'Destek oranı (%)');  title(ax, spec{k,2}, 'FontWeight','normal');  xlim(ax,[0 100]);
    if k == 2, yline(ax, 30, '--', '≥ %30', 'Color', [0.4 0.4 0.4], 'HandleVisibility','off'); end
    if k == 3, yline(ax, 2, '--', '≤ 2°', 'Color', [0.4 0.4 0.4], 'HandleVisibility','off'); end
    if k == 1, legend(ax, motTR, 'Location','northwest','Box','off'); end
end
title(tl,sprintf('M5-B Destek taraması — PID, senaryo: %s, Simscape, dış iskelet kütleli, bilek sınırı 70 N·m (simülasyon sonucu)',sc),'FontSize',11);
exportgraphics(fig, fullfile(outDir,sprintf('M5_B_assist_sweep_%s.png',sc)), 'Resolution', 300);  close(fig);
end

function S = selectAndPareto(TA, TB, scn, motTR, outDir)
% Kısıtlı seçim + Pareto grafiği. Taban (J için): PID %60 (A tablosu).
rows = {};
fig = figure('Visible','off','Position',[0 0 1900 760],'Color','w');
tl = tiledlayout(fig,2,numel(motTR),'TileSpacing','compact','Padding','compact');
blue = double([0x25 0x7d 0xe0])/255;  orange = double([0xf4 0x72 0x30])/255;  grey = [0.55 0.55 0.55];
for s = 1:2
    for m = 1:numel(motTR)
        b = TB(strcmp(TB.Senaryo,scn{s}) & strcmp(TB.Hareket,motTR{m}),:);
        a = TA(strcmp(TA.Senaryo,scn{s}) & strcmp(TA.Hareket,motTR{m}) & ~strcmp(TA.Kontrolcu,'EXO KAPALI'),:);
        % aday kümesi
        lab = [compose('PID %%%d', round(b.Destek_pct)); strcat(a.Kontrolcu, ' %60')];
        P = [b.OrtGuc_W; a.OrtGuc_W];  Ered = [b.EforAzalma_pct; a.EforAzalma_pct];  Rm = [b.RMSE_deg; a.RMSE_deg];
        E = [b.Enerji_J; a.Enerji_J];  H = [b.InsanRMS_Nm; a.InsanRMS_Nm];
        ok = Ered >= 30 & Rm <= 2;
        base = a(strcmp(a.Kontrolcu,'PID'),:);
        J = (E/base.Enerji_J + Rm/base.RMSE_deg + H/base.InsanRMS_Nm)/3;
        Jb = J(1:height(b));  [~, ij] = min(Jb);                       % eşit ağırlıklı J: tarama üzerinde
        if any(ok)
            idx = find(ok);  [~, k] = min(P(idx));  isel = idx(k);
            rows(end+1,:) = {scn{s}, motTR{m}, lab{isel}, P(isel), E(isel), Ered(isel), Rm(isel), ...
                lab{ij}, b.OrtGuc_W(ij), b.EforAzalma_pct(ij), b.RMSE_deg(ij), sum(ok)}; %#ok<AGROW>
        else
            isel = [];
            rows(end+1,:) = {scn{s}, motTR{m}, 'UYGUN AYAR YOK', NaN, NaN, NaN, NaN, ...
                lab{ij}, b.OrtGuc_W(ij), b.EforAzalma_pct(ij), b.RMSE_deg(ij), 0}; %#ok<AGROW>
        end
        % Pareto grafiği
        ax = nexttile(tl);  hold(ax,'on');
        xl = [min(0, min(Ered)-5) max(100, max(Ered)+5)];
        patch(ax, [30 xl(2) xl(2) 30], [0 0 1 1]*max(P)*1.15, [0.93 0.96 1.0], 'EdgeColor','none', 'HandleVisibility','off');
        nb = height(b);
        plot(ax, b.EforAzalma_pct, b.OrtGuc_W, '-', 'Color', blue, 'LineWidth', 2, 'HandleVisibility','off');
        okb = ok(1:nb);
        scatter(ax, b.EforAzalma_pct(okb), b.OrtGuc_W(okb), 40, blue, 'filled', 'MarkerEdgeColor','w');
        scatter(ax, b.EforAzalma_pct(~okb), b.OrtGuc_W(~okb), 40, 'w', 'MarkerEdgeColor', blue, 'LineWidth', 1.5);
        scatter(ax, a.EforAzalma_pct, a.OrtGuc_W, 50, grey, 'd', 'filled', 'MarkerEdgeColor','w');
        plot(ax, b.EforAzalma_pct(ij), b.OrtGuc_W(ij), 's', 'MarkerSize', 11, 'MarkerEdgeColor', orange, 'LineWidth', 2);
        if ~isempty(isel)
            plot(ax, Ered(isel), P(isel), 'p', 'MarkerSize', 17, 'MarkerFaceColor', orange, 'MarkerEdgeColor', 'k');
            text(ax, Ered(isel), P(isel), ['  ' lab{isel}], 'FontSize', 8, 'Color', [0.1 0.1 0.1], 'VerticalAlignment','top');
        end
        text(ax, b.EforAzalma_pct([1 end]), b.OrtGuc_W([1 end]), {' %0',' %100'}, 'FontSize', 7, 'Color', [0.4 0.4 0.4]);
        styleAx(ax);  xlim(ax, xl);  ylim(ax, [0 max(P)*1.15]);
        title(ax, sprintf('%s — %s', motTR{m}, scn{s}), 'FontWeight','normal', 'FontSize', 9);
        if m == 1, ylabel(ax,'Ortalama elektrik gücü (W)'); end
        if s == 2, xlabel(ax,'İnsan eforu azalması (%)'); end
        if s == 1 && m == 1
            legend(ax, {'PID tarama, uygun','PID tarama, RMSE > 2° veya efor < %30','4 kontrolcü %60', ...
                'Eşit ağırlıklı J','Seçilen (kısıtlı)'}, 'Location','northwest','Box','off','FontSize',7);
        end
    end
end
title(tl, ['M5 Enerji–efor Pareto: seçim = efor azalması ≥ %30 ve RMSE ≤ 2° olanlar içinde en düşük enerji ' ...
    '(mavi bölge: efor ≥ %30). Simscape, dış iskelet kütleli, bilek 70 N·m; simülasyon sonucu'], 'FontSize', 11);
exportgraphics(fig, fullfile(outDir,'M5_Pareto_energy_effort.png'), 'Resolution', 300);  close(fig);
S = cell2table(rows,'VariableNames',{'Senaryo','Hareket','Secilen','OrtGuc_W','Enerji_J','EforAzalma_pct','RMSE_deg', ...
    'EsitJ_Ayar','EsitJ_OrtGuc_W','EsitJ_EforAzalma_pct','EsitJ_RMSE_deg','UygunAdaySayisi'});
writetable(S, fullfile(outDir,'M5_S_selection.csv'));  disp(S);
end

function plotC(TH, TC, C4, outDir)
fig = figure('Visible','off','Position',[0 0 1200 450],'Color','w');
tl = tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
ax = nexttile(tl);  hold(ax,'on');
meth = {'PSO','GA'};
for i = 1:2
    r = strcmp(TH.Yontem, meth{i});  ok = TH.J(r) < 10;
    x = TH.Destek(r);  y = TH.KazancOlcegi(r);
    scatter(ax, 100*x(ok), y(ok), 36, C4(i,:), 'filled', 'MarkerEdgeColor', 'w');
end
for i = 2:3
    plot(ax, TC.Destek_pct(i), TC.KazancOlcegi(i), 'p', 'MarkerSize', 16, 'MarkerFaceColor', C4(i-1,:), 'MarkerEdgeColor', 'k');
end
plot(ax, 60, 1, 's', 'MarkerSize', 10, 'MarkerFaceColor', [0.6 0.6 0.6], 'MarkerEdgeColor', 'k');
styleAx(ax);  xlabel(ax,'Destek oranı (%)');  ylabel(ax,'Geri besleme kazanç ölçeği g');
title(ax,'Değerlendirilen noktalar (RMSE ≤ 2°); yıldız = en iyi, kare = taban','FontWeight','normal');
legend(ax, {'PSO','GA','PSO en iyi','GA en iyi','Taban'}, 'Location','northoutside','Orientation','horizontal','Box','off');
ax = nexttile(tl);
Y = [TC.J_sayisal TC.J_Simscape_kutlesiz TC.J_Simscape_kutleli];
b = bar(ax, categorical(TC.Nokta, TC.Nokta), Y, 'grouped', 'EdgeColor', 'w', 'LineWidth', 1);
for c = 1:3, b(c).FaceColor = C4(c,:); end
styleAx(ax);  ylabel(ax,'J (taban = 1)');  title(ax,'Amaç fonksiyonu J','FontWeight','normal');
legend(ax, {'Sayısal çekirdek','Simscape kütlesiz','Simscape kütleli'}, 'Location','northoutside','Orientation','horizontal','Box','off');
title(tl,'M5-C Enerji optimizasyonu — yürüme, PID; J = (E/E_0 + RMSE/RMSE_0 + Efor/Efor_0)/3 (eşit ağırlık, simülasyon sonucu)','FontSize',11);
exportgraphics(fig, fullfile(outDir,'M5_C_optimization.png'), 'Resolution', 300);  close(fig);
end

function plotW(T, C4, outDir)
fig = figure('Visible','off','Position',[0 0 1200 420],'Color','w');
tl = tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
cats = categorical(T.Agirlik, T.Agirlik);
ax = nexttile(tl);  b = bar(ax, cats, T.Destek_pct, 'BarWidth', 0.55, 'EdgeColor', 'w');  b.FaceColor = C4(1,:);
text(ax, 1:height(T), T.Destek_pct, compose('%%%.0f', T.Destek_pct), 'HorizontalAlignment','center', ...
    'VerticalAlignment','bottom', 'FontSize', 9, 'Color', [0.1 0.1 0.1]);
styleAx(ax);  title(ax,'Optimum destek oranı (%)','FontWeight','normal');
ax = nexttile(tl);  b = bar(ax, cats, [T.DeltaE_pct T.DeltaEfor_pct], 'grouped', 'EdgeColor', 'w', 'LineWidth', 1);
b(1).FaceColor = C4(1,:);  b(2).FaceColor = C4(2,:);
styleAx(ax);  yline(ax, 0, 'Color', [0.4 0.4 0.4]);
title(ax,'Tabana göre değişim (%): enerji ve insan eforu','FontWeight','normal');
legend(ax, {'Enerji','İnsan eforu (RMS)'}, 'Location','northoutside','Orientation','horizontal','Box','off');
title(tl,'M5-W J ağırlık duyarlılığı — yürüme, PID, sayısal çekirdek, PSO (simülasyon sonucu)','FontSize',11);
exportgraphics(fig, fullfile(outDir,'M5_W_weight_sensitivity.png'), 'Resolution', 300);  close(fig);
end

function styleAx(ax)
ax.Box = 'off';  ax.YGrid = 'on';  ax.XGrid = 'off';  ax.GridColor = [0.85 0.85 0.85];  ax.GridAlpha = 1;
ax.XColor = [0.4 0.4 0.4];  ax.YColor = [0.4 0.4 0.4];  ax.FontSize = 9;
end
