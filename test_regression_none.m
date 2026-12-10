function report = test_regression_none(mode)
%TEST_REGRESSION_NONE  HumanModel='none' sonuçlarının değişmediğini doğrular.
%   test_regression_none('baseline')  mevcut kodla tüm hareket x kontrolcü sonuçlarını kaydeder
%   test_regression_none('check')     güncel kodla yeniden koşar, kayıtla isequaln karşılaştırır
%   Karşılaştırma yalnız temel çizgide var olan alanlar üzerindedir, iç içe yapılarda da
%   (yeni alanlar yok sayılır). Koşular dişli oranı N = 1, eta_g = 1 ile yapılır: bu, dişli
%   eklenmeden önceki motor modeline bit bit eşdeğer olmalıdır (10.12.2026).
%   Kayıt: 06_Results\20261210_opensim\regression_baseline_none.mat

if nargin < 1, mode = 'check'; end
cfg = setup_project();
% Temel çizgideki motor (10.12.2026 öncesi): dişlisiz, Kt = Ke = 0.25, R = 0.35. Regresyon plant/kontrolcü
% davranışını sınar; motor parametre kararları (dişli, yeni motor) enerjiyi bilinçli olarak değiştirir.
cfg.Motor.GearRatio = 1;  cfg.Motor.GearEff = 1;
cfg.Motor.Kt = 0.25;  cfg.Motor.Ke = 0.25;  cfg.Motor.R = 0.35;
outDir = fullfile(cfg.Root,'06_Results','20261210_opensim');
if ~isfolder(outDir), mkdir(outDir); end
file = fullfile(outDir,'regression_baseline_none.mat');

motions = {'OpenSim_Gait2354','Yürüme','Merdiven çıkma','Merdiven inme','Çömelme', ...
           'Öne eğilme','Ayakta duruş','Oturup kalkma'};
ctrls = {'PID','IMPEDANCE','MPC','HYBRID'};
D = Human_Parameters(1.75,75);
res = struct('Motion',{},'Controller',{},'R',{});
for i = 1:numel(motions)
    for j = 1:numel(ctrls)
        if strcmp(ctrls{j},'HYBRID')
            R = Hybrid_Simulation_Manager(D,motions{i},cfg.Duration,cfg.Assist,cfg);
        else
            R = Simulation_Manager(D,motions{i},ctrls{j},cfg.Duration,cfg.Assist,cfg);
        end
        res(end+1) = struct('Motion',motions{i},'Controller',ctrls{j},'R',R); %#ok<AGROW>
    end
end

switch lower(mode)
    case 'baseline'
        save(file,'res');
        fprintf('Temel çizgi kaydedildi: %d koşu -> %s\n', numel(res), file);
        report = [];
    case 'check'
        B = load(file,'res');  B = B.res;
        n = numel(B);  Motion = cell(n,1);  Controller = cell(n,1);  Status = cell(n,1);  Detail = cell(n,1);
        for k = 1:n
            Motion{k} = B(k).Motion;  Controller{k} = B(k).Controller;
            bad = diffFields(B(k).R, res(k).R, '');
            if isempty(bad), Status{k} = 'PASS'; Detail{k} = 'birebir aynı';
            else, Status{k} = 'FAIL'; Detail{k} = strjoin(bad,','); end
        end
        report = table(Motion,Controller,Status,Detail);
        disp(report);
        fprintf('%d/%d koşu birebir aynı\n', sum(strcmp(Status,'PASS')), n);
        if any(~strcmp(Status,'PASS')), error('test_regression_none:fail','Regresyon FAIL'); end
    otherwise
        error('test_regression_none:mode','mode: baseline | check');
end
end

function bad = diffFields(old, new, prefix)
% Temel çizgideki her alanı (iç içe yapılar dahil) isequaln ile karşılaştırır.
bad = {};
f = fieldnames(old);
for m = 1:numel(f)
    name = [prefix f{m}];
    if ~isfield(new, f{m})
        bad{end+1} = name; %#ok<AGROW>
    elseif isstruct(old.(f{m})) && isscalar(old.(f{m})) && isstruct(new.(f{m}))
        bad = [bad diffFields(old.(f{m}), new.(f{m}), [name '.'])]; %#ok<AGROW>
    elseif ~isequaln(old.(f{m}), new.(f{m}))
        bad{end+1} = name; %#ok<AGROW>
    end
end
end
