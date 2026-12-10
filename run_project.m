function results = run_project(varargin)
% Argümansız ve çıktısız: M4 arayüzünü (Exo_Platform_App) açar. Ad-değer seçenekleriyle: toplu (batch)
% sayısal simülasyon (değişmedi). Eski arayüz Main_App: legacy/Main_App.m (yolda değil, 11.12.2026).
cfg = setup_project();
if nargin==0 && nargout==0
    Exo_Platform_App(); return
end
p=inputParser;
addParameter(p,'Motion',cfg.Motion); addParameter(p,'Controller','PID');
addParameter(p,'Height',1.75); addParameter(p,'Mass',75);
addParameter(p,'Duration',cfg.Duration); addParameter(p,'Assist',cfg.Assist);
parse(p,varargin{:}); o=p.Results;
profile=Human_Parameters(o.Height,o.Mass,'Sex','Male');
results=Simulation_Manager(profile,o.Motion,o.Controller,o.Duration,o.Assist,cfg);
Results_Manager(results,cfg.Root);
end
