function report = test_m3_closed_loop(dur)
%TEST_M3_CLOSED_LOOP  M3 adım 2: Simscape kapalı çevrim (Exo_Bilateral_M3_CL) ile sayısal çekirdek closed_loop
%   karşılaştırması (10.12.2026). Senaryo 'saglikli', destek %60.
%   Koşular: 5 hareket x PID + yürüme x (IMPEDANCE, MPC, HYBRID).
%   Kabul (Karar, sonuçlardan önce sabitlendi): Simscape kararlı; |ΔE|/E_sayısal <= %10;
%   |Δ insan RMS|/sayısal <= %10; Simscape ortalama RMSE <= 2 deg.
%   Ek (10.12.2026, dış iskelet kütleleri, VARSAYIMSAL): yürüme / merdiven çıkma / çömelme x PID, ExoMass=true.
%   Sayısal çekirdekte karşılığı yok; ölçüt yalnız kararlılık ve RMSE <= 2 deg; etki (ΔE, Δinsan) raporlanır.
%   Çıktı: 06_Results\20261210_m3\M3_closed_loop_<zaman>.csv ve Exo_Bilateral_M3_CL.slx (yeni adla).
%   Simülasyon sonucu; insan (V3), motor ve kazanç değerleri varsayımsaldır.

if nargin < 1 || isempty(dur), dur = 4; end
cfg = setup_project();
stamp = char(datetime('now','Format','yyyyMMdd_HHmmss'));
outDir = fullfile(cfg.Root,'06_Results','20261210_m3');  if ~isfolder(outDir), mkdir(outDir); end
D = Human_Parameters(1.75,75);  o = Human_Torque_Model('scenario','saglikli');  assist = 0.6;
cases = {'ML_Yurume','PID'; 'ML_Merdiven_Cikma','PID'; 'ML_Merdiven_Inme','PID'; 'ML_Comelme','PID'; ...
         'ML_One_Egilme','PID'; 'ML_Yurume','IMPEDANCE'; 'ML_Yurume','MPC'; 'ML_Yurume','HYBRID'};
rows = {};  checks = {};  status = {};  detail = {};
for i = 1:size(cases,1)
    [mot, ct] = cases{i,:};
    if strcmp(ct,'HYBRID'), Rn = Hybrid_Simulation_Manager(D,mot,dur,assist,cfg,o);
    else,                   Rn = Simulation_Manager(D,mot,ct,dur,assist,cfg,o); end
    Rs = Simscape_Simulation_Manager(D,mot,ct,dur,assist,cfg,o,struct('ExoMass',false));
    dE = 100*(Rs.Energy.EnergyJ - Rn.Energy.EnergyJ)/Rn.Energy.EnergyJ;
    dH = 100*(Rs.HumanEffort.TotalRMS_Nm - Rn.HumanEffort.TotalRMS_Nm)/Rn.HumanEffort.TotalRMS_Nm;
    rN = mean(Rn.RMSE)*180/pi;  rS = mean(Rs.RMSE)*180/pi;
    dQ = max(sqrt(mean((Rs.Q - Rn.Q).^2,2)))*180/pi;        % iki plantın açı farkı (en kötü eklem)
    rows(end+1,:) = {mot, ct, Rn.Stable, Rs.Stable, rN, rS, dQ, Rn.Energy.EnergyJ, Rs.Energy.EnergyJ, dE, ...
        Rn.HumanEffort.TotalRMS_Nm, Rs.HumanEffort.TotalRMS_Nm, dH, max(Rn.PeakTorque), max(Rs.PeakTorque), ...
        max(Rs.LimitHitFrac), Rs.Simscape.WallTime_s}; %#ok<AGROW>
    ok = Rs.Stable && abs(dE) <= 10 && abs(dH) <= 10 && rS <= 2;
    checks{end+1} = sprintf('%s %s: Simscape ~ sayısal çekirdek', mot, ct); %#ok<AGROW>
    status{end+1} = ternary(ok,'PASS','FAIL'); %#ok<AGROW>
    detail{end+1} = sprintf('ΔE %+.1f%%, Δinsan %+.1f%%, RMSE %.2f/%.2f deg, Δq %.2f deg', dE, dH, rN, rS, dQ); %#ok<AGROW>
    fprintf('%-18s %-9s %s  %s  (%.0f s)\n', mot, ct, status{end}, detail{end}, Rs.Simscape.WallTime_s);
end
% ---- Dış iskelet kütlesinin etkisi (Simscape, kütleli vs kütlesiz) ----
rowsX = {};
for mot = {'ML_Yurume','ML_Merdiven_Cikma','ML_Comelme'}
    R0 = Simscape_Simulation_Manager(D,mot{1},'PID',dur,assist,cfg,o,struct('ExoMass',false));
    R1 = Simscape_Simulation_Manager(D,mot{1},'PID',dur,assist,cfg,o,struct('ExoMass',true));
    r1 = mean(R1.RMSE)*180/pi;
    dE = 100*(R1.Energy.EnergyJ/R0.Energy.EnergyJ - 1);  dH = 100*(R1.HumanEffort.TotalRMS_Nm/R0.HumanEffort.TotalRMS_Nm - 1);
    rowsX(end+1,:) = {mot{1}, mean(R0.RMSE)*180/pi, r1, R0.Energy.EnergyJ, R1.Energy.EnergyJ, dE, ...
        R0.HumanEffort.TotalRMS_Nm, R1.HumanEffort.TotalRMS_Nm, dH, max(R1.PeakTorque), R1.Stable}; %#ok<AGROW>
    checks{end+1} = sprintf('%s PID: dış iskelet kütleli Simscape kararlı, RMSE <= 2 deg', mot{1}); %#ok<AGROW>
    status{end+1} = ternary(R1.Stable && r1 <= 2,'PASS','FAIL'); %#ok<AGROW>
    detail{end+1} = sprintf('RMSE %.2f deg, E %+.1f%%, insan RMS %+.1f%% (kütlesize göre)', r1, dE, dH); %#ok<AGROW>
    fprintf('EXO KÜTLE %-18s %s  %s\n', mot{1}, status{end}, detail{end});
end
VX = cell2table(rowsX,'VariableNames',{'Hareket','RMSE_kutlesiz_deg','RMSE_kutleli_deg','E_kutlesiz_J','E_kutleli_J', ...
    'DeltaE_pct','InsanRMS_kutlesiz_Nm','InsanRMS_kutleli_Nm','DeltaInsan_pct','Tepe_kutleli_Nm','Kararli'});
writetable(VX, fullfile(outDir, ['M3_exo_mass_' stamp '.csv']));
disp(VX);
V = cell2table(rows,'VariableNames',{'Hareket','Kontrolcu','Kararli_Sayisal','Kararli_Simscape', ...
    'RMSE_Sayisal_deg','RMSE_Simscape_deg','DeltaQ_deg','E_Sayisal_J','E_Simscape_J','DeltaE_pct', ...
    'InsanRMS_Sayisal_Nm','InsanRMS_Simscape_Nm','DeltaInsan_pct','Tepe_Sayisal_Nm','Tepe_Simscape_Nm', ...
    'LimitOrani_Simscape','Sure_Simscape_s'});
writetable(V, fullfile(outDir, ['M3_closed_loop_' stamp '.csv']));
disp(V);
build_exo_bilateral('closed', D, struct('ExoMass', true));                       % modeli yeni adla kaydet (Exo_Bilateral_M3_CL.slx)
report = table(checks', status', detail', 'VariableNames', {'Check','Status','Detail'});
writetable(report, fullfile(outDir, ['M3_closed_loop_checks_' stamp '.csv']));
disp(report);
fprintf('%d/%d kontrol PASS\n', sum(strcmp(status,'PASS')), numel(status));
end
function y = ternary(c,a,b), if c, y = a; else, y = b; end, end
