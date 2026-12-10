function T=Test_Manager(cfg)
% Executes a compact repeatable matrix; PASS means numerical checks passed only.
profiles=[1.55 45;1.65 60;1.75 75;1.85 90;1.95 120];
motions={'Yürüme','Merdiven çıkma','Merdiven inme','Çömelme','Öne eğilme','Ayakta duruş','Oturup kalkma'};
controllers={'PID','IMPEDANCE','MPC'}; rows={};
for a=1:size(profiles,1)
 D=Human_Parameters(profiles(a,1),profiles(a,2));
 for b=1:numel(motions)
  for c=1:numel(controllers)
   try
    R=Simulation_Manager(D,motions{b},controllers{c},2,.6,cfg);
    ok=R.Stable && all(isfinite(R.RMSE)) && all(R.PeakTorque<=cfg.TorqueLimits(:)+1e-9);
    st='PASS';if ~ok,st='FAIL';end;msg='Numeric checks completed';
   catch ME,st='FAIL';msg=ME.message;R=[];end
   rows(end+1,:)={profiles(a,1),profiles(a,2),motions{b},controllers{c},st,msg}; %#ok<AGROW>
  end
 end
end
T=cell2table(rows,'VariableNames',{'Height_m','Mass_kg','Motion','Controller','Status','Detail'});
writetable(T,fullfile(cfg.Root,'06_Results','automated_tests.csv'));
disp(T);
end
