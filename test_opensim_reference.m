function report = test_opensim_reference()
%TEST_OPENSIM_REFERENCE  OpenSim gait2354 referansını doğrular ve tüm kontrolcülerle bir kez koşar.
%   Çalıştırma (Windows komut satırı):
%     matlab -sd "C:\Users\W11\Documents\EXOSKELETON_PROJECT" -batch "test_opensim_reference"
%   Beklenen değerler 10.12.2026'da aynı algoritmanın Python kopyasıyla hesaplandı.
%   Çıktılar: 06_Results\OpenSim_Reference_Check_<zaman>.csv ve .png (mevcut dosyalara dokunmaz).

cfg = setup_project();
stamp = char(datetime('now','Format','yyyyMMdd_HHmmss'));
checks = {}; status = {}; detail = {};
    function add(name, ok, msg)
        checks{end+1} = name; status{end+1} = ternary(ok,'PASS','FAIL'); detail{end+1} = msg;
    end

%% 1. Yükleme
OpenSim_Reference_Loader('clear');
ref = OpenSim_Reference_Loader('load');
add('Adım periyodu (beklenen 1.235 s)', abs(ref.Period-1.235) < 1e-3, sprintf('%.4f s',ref.Period));
add('Sağ topuk teması (beklenen 0.6183 s)', abs(ref.T0-0.6183) < 2e-3, sprintf('%.4f s',ref.T0));
add('Açı uyum hatası < 0.5 deg', all(ref.FitRMS_deg < 0.5), mat2str(round(ref.FitRMS_deg,3)));
add('Moment uyum hatası < 5 N·m', all(ref.FitRMS_Nm < 5), mat2str(round(ref.FitRMS_Nm,3)));

%% 2. Örnekleme
t = (0:cfg.SampleTime:cfg.Duration)';
[q,dq,tau] = OpenSim_Reference_Loader('sample', t);
add('Boyut 6xN', isequal(size(q),[6 numel(t)]) && isequal(size(dq),size(q)) && isequal(size(tau),size(q)), mat2str(size(q)));
add('Sonlu değerler', all(isfinite([q(:);dq(:);tau(:)])), '');
q0 = q(:,1)'*180/pi;
add('q(0) beklenen [18.70 0.00 1.04 -23.10 -0.35 9.01] deg', max(abs(q0-[18.701 -0.004 1.040 -23.096 -0.352 9.014])) < 0.05, mat2str(round(q0,3)));
k = find(abs(t-0.5) < 1e-9, 1);
add('dq(0.5) beklenen [-1.469 -0.663 0.530 -0.407 -6.251 -0.797] rad/s', max(abs(dq(:,k)'-[-1.4689 -0.6631 0.5302 -0.407 -6.2509 -0.7971])) < 5e-3, mat2str(round(dq(:,k)',4)));
add('tau(0.5) beklenen [-2.53 45.68 -99.30 -7.56 10.53 1.25] N·m', max(abs(tau(:,k)'-[-2.528 45.681 -99.298 -7.563 10.53 1.249])) < 0.05, mat2str(round(tau(:,k)',3)));
fd = gradient(q, cfg.SampleTime);
add('Analitik dq ~ sayısal türev', max(max(abs(fd(:,2:end-1)-dq(:,2:end-1)))) < 0.1, sprintf('maks fark %.4f rad/s',max(max(abs(fd(:,2:end-1)-dq(:,2:end-1))))));
qa = OpenSim_Reference_Loader('sample',0.3);  qb = OpenSim_Reference_Loader('sample',0.3+ref.Period);
add('Periyodiklik', max(abs(qa-qb)) < 1e-9, '');
[qm,dqm] = Motion_Generator(0.5,'OpenSim_Gait2354',0);
add('Motion_Generator kancası', max(abs(qm-q(:,k))) < 1e-12 && max(abs(dqm-dq(:,k))) < 1e-12, '');
[qw,~] = Motion_Generator(0.5,'Yürüme',0);
add('Eski analitik hareket bozulmadı', isequal(size(qw),[6 1]) && all(isfinite(qw)), '');

%% 3. Kontrolcüler (indirgenmiş plant, cfg.Duration, cfg.Assist)
D = Human_Parameters(1.75,75);
names = {'PID','IMPEDANCE','MPC','HYBRID'};
rows = cell(numel(names),7);
for i = 1:numel(names)
    try
        if strcmp(names{i},'HYBRID')
            R = Hybrid_Simulation_Manager(D,'OpenSim_Gait2354',cfg.Duration,cfg.Assist,cfg);
        else
            R = Simulation_Manager(D,'OpenSim_Gait2354',names{i},cfg.Duration,cfg.Assist,cfg);
        end
        rows(i,:) = {names{i}, mean(R.RMSE), max(R.PeakTorque), R.Energy.EnergyJ, R.Energy.EnergyWh, R.Stable, 'OK'};
        add(['Simülasyon ' names{i}], R.Stable && all(isfinite(R.RMSE)), sprintf('RMSE %.4f rad, E %.1f J',mean(R.RMSE),R.Energy.EnergyJ));
    catch ME
        rows(i,:) = {names{i}, NaN, NaN, NaN, NaN, false, ME.message};
        add(['Simülasyon ' names{i}], false, ME.message);
    end
end
res = cell2table(rows,'VariableNames',{'Controller','MeanRMSE_rad','MaxTorque_Nm','Energy_J','Energy_Wh','Stable','Detail'});
outDir = fullfile(cfg.Root,'06_Results');
writetable(res, fullfile(outDir,['OpenSim_Controller_Comparison_' stamp '.csv']));

%% 4. Grafik: referans vs ham OpenSim verisi
f = figure('Visible','off','Color','w','Position',[100 100 1100 700]);
tl = tiledlayout(f,3,2);
axs = gobjects(1,6);
for j = 1:6
    ax = nexttile(tl);  axs(j) = ax;
    plot(ax, t, q(j,:)*180/pi, 'LineWidth',1.2); hold(ax,'on');
    plot(ax, ref.Raw.tQ, ref.Raw.Q(:,j)*180/pi, 'k.');
    grid(ax,'on'); title(ax, ref.JointNames{j}, 'Interpreter','none');
    xlabel(ax,'Zaman (s)'); ylabel(ax,'deg');
end
legend(axs(1),{'Fourier referansı','OpenSim IK'},'Location','best');
exportgraphics(f, fullfile(outDir,['OpenSim_Reference_Check_' stamp '.png']));
close(f);

%% 5. Rapor
report = table(checks',status',detail','VariableNames',{'Check','Status','Detail'});
writetable(report, fullfile(outDir,['OpenSim_Reference_Check_' stamp '.csv']));
disp(report); disp(res);
fprintf('%d/%d kontrol PASS\n', sum(strcmp(status,'PASS')), numel(status));
end

function y = ternary(c,a,b), if c, y = a; else, y = b; end, end
