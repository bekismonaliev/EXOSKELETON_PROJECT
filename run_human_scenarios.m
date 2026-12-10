function T = run_human_scenarios(motion, assist)
%RUN_HUMAN_SCENARIOS  İki kullanıcı senaryosunda (saglikli, zayif) dört kontrolcüyü closed_loop koşar.
%   T = run_human_scenarios()                      OpenSim yürüme, cfg.Assist
%   T = run_human_scenarios(motion, assist)
%   Birincil ölçütler: dış iskelet enerjisi (J) ve insan RMS eforu (N·m). Koşul: RMSE <= 2 deg.
%   Pareto = koşulu sağlayanlar içinde (enerji, insan RMS) bakımından başka bir kontrolcü tarafından
%   iki ölçütte birden geçilmeyen kontrolcü. EforAzalma_pct = dış iskelet kapalı (ExoOn=false) koşuya göre.
%   Çıktı: 06_Results\20261210_opensim\HumanScenarios_<zaman>.csv
%   Simülasyon sonucu; insan (V3), motor, dişli ve kazanç değerleri varsayımsaldır.

cfg = setup_project();
if nargin < 1 || isempty(motion), motion = 'OpenSim_Gait2354'; end
if nargin < 2 || isempty(assist), assist = cfg.Assist; end
D = Human_Parameters(1.75,75);
ctrls = {'PID','IMPEDANCE','MPC','HYBRID'};
scen = {'saglikli','zayif'};
rmseMaxDeg = 2;

rows = {};
for s = 1:numel(scen)
    o = Human_Torque_Model('scenario', scen{s});
    o0 = o;  o0.ExoOn = false;
    R0 = Simulation_Manager(D,motion,'PID',cfg.Duration,assist,cfg,o0);
    h0 = R0.HumanEffort.TotalRMS_Nm;
    rows(end+1,:) = {scen{s}, 'EXO KAPALI', mean(R0.RMSE)*180/pi, mean(R0.RMSE)*180/pi <= rmseMaxDeg, ...
        0, 0, h0, R0.HumanEffort.TotalPosWork_J, 0, 0, 0, 0, R0.Stable}; %#ok<AGROW>
    for i = 1:numel(ctrls)
        if strcmp(ctrls{i},'HYBRID')
            R = Hybrid_Simulation_Manager(D,motion,cfg.Duration,assist,cfg,o);
        else
            R = Simulation_Manager(D,motion,ctrls{i},cfg.Duration,assist,cfg,o);
        end
        H = R.HumanEffort;  rd = mean(R.RMSE)*180/pi;
        rows(end+1,:) = {scen{s}, ctrls{i}, rd, rd <= rmseMaxDeg, R.Energy.EnergyJ, R.Energy.EnergyWh, ...
            H.TotalRMS_Nm, H.TotalPosWork_J, 100*(1 - H.TotalRMS_Nm/h0), max(R.PeakTorque), ...
            R.SatFrac(3), R.Energy.Motor.VoltageSatFrac, R.Stable}; %#ok<AGROW>
    end
end
T = cell2table(rows,'VariableNames',{'Senaryo','Kontrolcu','RMSE_deg','RMSE_OK','ExoEnerji_J','ExoEnerji_Wh', ...
    'InsanRMS_Nm','InsanPozIs_J','EforAzalma_pct','ExoTepe_Nm','BilekDoyma_R','GerilimDoyma','Kararli'});

% Sıralama ve Pareto (senaryo içinde, RMSE koşulunu sağlayan kontrolcüler)
T.Sira_Enerji = nan(height(T),1);  T.Sira_Efor = nan(height(T),1);  T.Pareto = false(height(T),1);
for s = 1:numel(scen)
    ix = find(strcmp(T.Senaryo,scen{s}) & ~strcmp(T.Kontrolcu,'EXO KAPALI') & T.RMSE_OK & T.Kararli);
    if isempty(ix), continue; end
    [~,a] = sort(T.ExoEnerji_J(ix));  T.Sira_Enerji(ix(a)) = 1:numel(ix);
    [~,b] = sort(T.InsanRMS_Nm(ix));  T.Sira_Efor(ix(b)) = 1:numel(ix);
    for p = ix'
        dom = T.ExoEnerji_J(ix) <= T.ExoEnerji_J(p) & T.InsanRMS_Nm(ix) <= T.InsanRMS_Nm(p) & ...
              (T.ExoEnerji_J(ix) < T.ExoEnerji_J(p) | T.InsanRMS_Nm(ix) < T.InsanRMS_Nm(p));
        T.Pareto(p) = ~any(dom);
    end
end

outDir = fullfile(cfg.Root,'06_Results','20261210_opensim');
if ~isfolder(outDir), mkdir(outDir); end
stamp = char(datetime('now','Format','yyyyMMdd_HHmmss'));
writetable(T, fullfile(outDir,['HumanScenarios_' stamp '.csv']));
fprintf('Hareket %s, destek %.2f, dişli N=%g eta_g=%g, ControlPeriod 1 ms (simülasyon sonucu, varsayımsal parametreler)\n', ...
    motion, assist, cfg.Motor.GearRatio, cfg.Motor.GearEff);
disp(T);
end
