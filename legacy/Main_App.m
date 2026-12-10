function Main_App()
% Compact Turkish GUI for profile setup and repeatable reduced-order tests.
cfg=setup_project(); f=uifigure('Name','Dış İskelet Sanal Test Platformu','Position',[100 80 1180 720]);
g=uigridlayout(f,[1 2]);g.ColumnWidth={300,'1x'};
p=uipanel(g,'Title','Test parametreleri');p.Layout.Column=1;
pg=uigridlayout(p,[12 2]);pg.RowHeight=repmat({32},1,12);
uilabel(pg,'Text','Boy (cm)'); h=uieditfield(pg,'numeric','Value',175,'Limits',[100 220]);
uilabel(pg,'Text','Kilo (kg)'); m=uieditfield(pg,'numeric','Value',75,'Limits',[25 250]);
uilabel(pg,'Text','Hareket'); motion=uidropdown(pg,'Items',{'Yürüme','Merdiven çıkma','Merdiven inme','Çömelme','Öne eğilme','Ayakta duruş','Oturup kalkma'});
uilabel(pg,'Text','Kontrolcü'); ctrl=uidropdown(pg,'Items',{'PID','IMPEDANCE','MPC'});
uilabel(pg,'Text','Süre (s)'); dur=uieditfield(pg,'numeric','Value',4,'Limits',[.2 30]);
uilabel(pg,'Text','Yardım (%)'); assist=uieditfield(pg,'numeric','Value',60,'Limits',[0 100]);
run=uibutton(pg,'Text','Simülasyonu çalıştır','ButtonPushedFcn',@doRun);run.Layout.Column=[1 2];
test=uibutton(pg,'Text','Test paketini çalıştır','ButtonPushedFcn',@doTests);test.Layout.Column=[1 2];
status=uilabel(pg,'Text','Hazır','WordWrap','on');status.Layout.Column=[1 2];
ax=uiaxes(g);ax.Layout.Column=2;grid(ax,'on');title(ax,'Eklem açı takibi');xlabel(ax,'Zaman (s)');ylabel(ax,'Açı (derece)');
function doRun(~,~)
 try
  run.Enable='off';status.Text='Simülasyon çalışıyor...';drawnow;
  D=Human_Parameters(h.Value/100,m.Value);
  R=Simulation_Manager(D,motion.Value,ctrl.Value,dur.Value,assist.Value/100,cfg);
  cla(ax);plot(ax,R.Time,R.QRef(2,:)*180/pi,'--','LineWidth',1.2);hold(ax,'on');plot(ax,R.Time,R.Q(2,:)*180/pi);legend(ax,{'Referans diz','Model diz'});grid(ax,'on');
  Results_Manager(R,cfg.Root);status.Text=sprintf('Tamamlandı. Enerji tahmini %.3f Wh; RMSE %.3f rad.',R.Energy.EnergyWh,mean(R.RMSE));
 catch ME
  status.Text=['Hata: ' ME.message];uialert(f,ME.message,'Simülasyon hatası');
 end
 run.Enable='on';
end
function doTests(~,~)
 try,status.Text='Test paketi çalışıyor...';drawnow;T=Test_Manager(cfg);status.Text=sprintf('%d test satırı üretildi.',height(T));
 catch ME,status.Text=['Test hatası: ' ME.message];uialert(f,ME.message,'Test hatası');end
end
end
