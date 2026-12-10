function Results_Manager(R,root)
if nargin<2,root=pwd;end
out=fullfile(root,'06_Results');if ~isfolder(out),mkdir(out);end
stamp=datestr(now,'yyyymmdd_HHMMSS');save(fullfile(out,['run_' stamp '.mat']),'R');
T=table((1:6)',R.RMSE,R.MAE,R.MaxError,R.PeakTorque,R.RMSTorque, ...
 'VariableNames',{'Joint','RMSE_rad','MAE_rad','MaxError_rad','PeakTorque_Nm','RMS_Torque_Nm'});
writetable(T,fullfile(out,['metrics_' stamp '.csv']));
f=figure('Name','Exoskeleton virtual test results','Color','w');
tiledlayout(f,3,1);
nexttile;plot(R.Time,R.QRef'*180/pi,'--');hold on;plot(R.Time,R.Q'*180/pi);grid on;title('Joint angle tracking');xlabel('Time (s)');ylabel('deg');
nexttile;plot(R.Time,R.Torque');grid on;title('Actuator torque');xlabel('Time (s)');ylabel('Nm');
nexttile;plot(R.Time,R.Energy.TimePower);grid on;title('Electrical power estimate');xlabel('Time (s)');ylabel('W');
exportgraphics(f,fullfile(out,['plots_' stamp '.png']));
fprintf('%s | %s | RMSE mean %.4f rad | energy %.3f Wh | finite=%d\n',R.Motion,R.Controller,mean(R.RMSE),R.Energy.EnergyWh,R.Stable);
end
