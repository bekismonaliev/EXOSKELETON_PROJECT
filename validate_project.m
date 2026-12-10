
function report = validate_project()
% EXOSKELETON PROJECT - Validation
% MATLAB R2026b

clc;

root = fileparts(mfilename('fullpath'));

% Proje ayarlari
cfg = setup_project();

checks = {};
status = {};
detail = {};

%% 1. MATLAB
checks{end+1} = 'MATLAB';
status{end+1} = 'PASS';
detail{end+1} = version;

%% 2. Simulink lisans kontrolu
checks{end+1} = 'Simulink';

try
    if license('test','Simulink')
        status{end+1} = 'PASS';
        detail{end+1} = 'Simulink lisansi mevcut';
    else
        status{end+1} = 'WARNING';
        detail{end+1} = 'Simulink lisansi dogrulanamadi';
    end
catch ME
    status{end+1} = 'WARNING';
    detail{end+1} = ME.message;
end

%% 3. Simscape Multibody kontrolu
checks{end+1} = 'Simscape Multibody';

try
    installed = ver('simulink');
    smInstalled = ver('simscape');
    
    if ~isempty(installed) && ~isempty(smInstalled)
        status{end+1} = 'PASS';
        detail{end+1} = 'Simulink ve Simscape paketleri bulundu';
    else
        status{end+1} = 'WARNING';
        detail{end+1} = 'Paketlerden biri bulunamadi';
    end
catch ME
    status{end+1} = 'WARNING';
    detail{end+1} = ME.message;
end

%% 4. Proje klasorleri
folders = {
    '01_Human_Model'
    '02_Exoskeleton_Model'
    '03_Control_Algorithms'
    '04_Energy_Optimization'
    '05_Simulation'
    '06_Results'
    '07_GUI'
};

for k = 1:numel(folders)
    checks{end+1} = ['Folder: ' folders{k}];

    if isfolder(fullfile(root,folders{k}))
        status{end+1} = 'PASS';
        detail{end+1} = 'Klasor mevcut';
    else
        status{end+1} = 'FAIL';
        detail{end+1} = 'Klasor bulunamadi';
    end
end

%% 5. Temel dosyalar
files = {
    'setup_project.m'
    'run_project.m'
    'run_exoskeleton.m'
    'Human_exoskeleton_hil.m'
};

for k = 1:numel(files)
    checks{end+1} = ['File: ' files{k}];

    if isfile(fullfile(root,files{k}))
        status{end+1} = 'PASS';
        detail{end+1} = 'Dosya mevcut';
    else
        status{end+1} = 'FAIL';
        detail{end+1} = 'Dosya bulunamadi';
    end
end

%% 6. Sonuc tablosu
report = table( ...
    checks', status', detail', ...
    'VariableNames', {'Check','Status','Detail'});

disp('======================================');
disp(' EXOSKELETON PROJECT VALIDATION');
disp('======================================');

disp(report);

%% 7. Raporu kaydet
resultFolder = fullfile(root,'06_Results');

if ~isfolder(resultFolder)
    mkdir(resultFolder);
end

writetable(report, ...
    fullfile(resultFolder,'validation_report.csv'));

disp('Validation raporu kaydedildi.');

end
