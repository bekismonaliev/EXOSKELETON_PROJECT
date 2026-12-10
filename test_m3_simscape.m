function report = test_m3_simscape()
%TEST_M3_SIMSCAPE  M3 Simscape bilateral modelini sayısal çekirdekle çapraz doğrular (10.12.2026).
%   1) inverse: Simscape (hareket girişli) eklem torku ~ Sagittal_Inverse_Dynamics (serbest bacak, w = 0)
%   2) forward: (1)'deki torklar açık çevrimde uygulanır; bacaklar referansı izlemeli (ilk 0.5 s)
%   Modeller betikle kurulur ve YENİ adla kaydedilir: 02_Exoskeleton_Model\Exo_Bilateral_M3(_ID).slx
%   Kabul (Karar): inverse r >= 0.99 ve RMSE <= %5 tepe-tepe (her eklem); forward ilk 0.5 s RMSE <= 2 deg.
%   Simülasyon sonucu; dış iskelet kütleleri henüz modelde yok.

cfg = setup_project();  addpath(fullfile(cfg.Root,'02_Exoskeleton_Model'));
stamp = char(datetime('now','Format','yyyyMMdd_HHmmss'));
outDir = fullfile(cfg.Root,'06_Results','20261210_m3');  if ~isfolder(outDir), mkdir(outDir); end
D = Human_Parameters(1.75,75);
checks = {}; status = {}; detail = {};
    function add(name, ok, msg), checks{end+1} = name; status{end+1} = ternary(ok,'PASS','FAIL'); detail{end+1} = msg; end
J = {'Hip_R','Knee_R','Ankle_R','Hip_L','Knee_L','Ankle_L'};
mdlI = build_exo_bilateral('inverse', D);
rows = {};
for nm = {'Comelme','Merdiven_Cikma'}
    M = Motion_Library('build', nm{1}, D);  T = M.T;  t = 0:1e-3:T;
    K = Motion_Library('kin', nm{1}, t, D);  [q,dq] = Motion_Library('sample', nm{1}, t, D);
    pelvisIn = [t', K.hip', K.bP', K.dhip', K.dbP', K.ddhip', K.ddbP'];
    ddq = [K.R.ddbt - K.ddbP; K.R.ddbt - K.R.ddbs; K.R.ddbf - K.R.ddbs; ...
           K.L.ddbt - K.ddbP; K.L.ddbt - K.L.ddbs; K.L.ddbf - K.L.ddbs];
    qIn = [t', q', dq', ddq'];
    assignin('base','pelvisIn',pelvisIn);  assignin('base','qIn',qIn);
    so = sim(mdlI, 'StopTime', num2str(T), 'SrcWorkspace', 'base', 'ReturnWorkspaceOutputs', 'on');
    ts = so.get('tauOut');  tauS = interp1(ts.Time, squeeze(ts.Data), t)';
    Kz = K;  Kz.w = zeros(2, numel(t));
    ID = Sagittal_Inverse_Dynamics(K.Body, Kz);
    k = t > 0.1 & t < T - 0.05;                       % giriş filtresi geçici rejimini dışla
    r = zeros(6,1);  e = r;
    for j = 1:6
        a = tauS(j,k);  b = ID.tau(j,k);  r(j) = corr(a', b');  e(j) = 100*sqrt(mean((a-b).^2))/max(max(b)-min(b), 1e-6);
        rows(end+1,:) = {nm{1}, J{j}, r(j), e(j), max(abs(b))}; %#ok<AGROW>
    end
    add(['inverse ' nm{1} ': Simscape torku ~ 2B ters dinamik (serbest bacak)'], all(r >= 0.99) && all(e <= 5), ...
        sprintf('r min %.4f, RMSE maks %.2f%%', min(r), max(e)));
    % ---- forward: aynı torklar, açık çevrim ----
    opt = struct('Save', false, 'q0', q(:,1), 'dq0', dq(:,1));
    mdlF = build_exo_bilateral('forward', D, opt);
    assignin('base','tauIn',[t' ID.tau']);
    so = sim(mdlF, 'StopTime', '0.5', 'SrcWorkspace', 'base', 'ReturnWorkspaceOutputs', 'on');
    qs = so.get('qOut');  tf = t(t <= 0.5);  qF = interp1(qs.Time, squeeze(qs.Data), tf)';
    rm = sqrt(mean((qF - q(:,t <= 0.5)).^2, 2))*180/pi;
    add(['forward ' nm{1} ': açık çevrim ilk 0.5 s referansı izler'], all(rm <= 2), sprintf('RMSE deg %s', mat2str(round(rm',2))));
    close_system(mdlF, 0);
end
V = cell2table(rows, 'VariableNames', {'Hareket','Eklem','r','RMSE_pct','TepeAbs_Nm'});
writetable(V, fullfile(outDir, ['M3_inverse_validation_' stamp '.csv']));
disp(V);
% forward modeli de kaydet (başlangıç hedefi olmadan)
build_exo_bilateral('forward', D);
report = table(checks', status', detail', 'VariableNames', {'Check','Status','Detail'});
writetable(report, fullfile(outDir, ['M3_checks_' stamp '.csv']));
disp(report);
fprintf('%d/%d kontrol PASS\n', sum(strcmp(status,'PASS')), numel(status));
end
function y = ternary(c,a,b), if c, y = a; else, y = b; end, end
