function report = run_smoke_tests()
cfg=setup_project(); motions={'Yürüme','Merdiven çıkma','Merdiven inme','Çömelme','Öne eğilme','Ayakta duruş','Oturup kalkma'};
controllers={'PID','IMPEDANCE','MPC'}; rows=cell(numel(motions)*numel(controllers),4);k=0;
D=Human_Parameters(1.75,75);
for i=1:numel(motions)
 for j=1:numel(controllers)
  k=k+1;
  try
   R=Simulation_Manager(D,motions{i},controllers{j},1,.6,cfg);
   ok=R.Stable&&all(isfinite(R.RMSE))&&all(isfinite(R.Energy.TimePower));
   rows(k,:)={motions{i},controllers{j},ternary(ok,'PASS','FAIL'),'Numerical simulation executed'};
  catch ME
   rows(k,:)={motions{i},controllers{j},'FAIL',ME.message};
  end
 end
end
report=cell2table(rows,'VariableNames',{'Motion','Controller','Status','Detail'});
writetable(report,fullfile(cfg.Root,'06_Results','smoke_tests.csv'));disp(report);
end
function x=ternary(c,a,b),if c,x=a;else,x=b;end,end
