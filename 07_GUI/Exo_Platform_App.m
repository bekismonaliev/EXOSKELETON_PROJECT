function app = Exo_Platform_App(varargin)
%EXO_PLATFORM_APP  M4 arayüzü: dış iskelet sanal test platformu (SIL; Simscape Multibody) (10.12.2026).
%   Exo_Platform_App                 arayüzü açar
%   app = Exo_Platform_App('Visible','off')   test için gizli açar; app.simulate(), app.fig, app.close()
%   Düzen legacy/Human_exoskeleton_hil.m'ye benzer: sol panel girişler; sağda 3B görünüm, tork/güç grafiği,
%   ölçü tablosu ve metrikler. Hesap Simscape_Simulation_Manager'dan (Exo_Bilateral_M3_CL) gelir; 3B görünüm
%   simüle edilen eklem açılarını oynatır. Dış iskelet yalnız pelvis + iki bacak; insan yarı saydam.
%   Tüm sonuçlar SİMÜLASYON SONUCUDUR; insan (V3), motor, dişli, dış iskelet kütlesi ve batarya varsayımsaldır.

p = inputParser;  p.addParameter('Visible','on');  p.parse(varargin{:});
cfg = setup_project();
here = fileparts(mfilename('fullpath'));  root0 = fileparts(here);
addpath(here);  addpath(fullfile(root0,'02_Exoskeleton_Model'));

motNames = {'Yürüme (OpenSim gait2354)','Merdiven çıkma','Merdiven inme','Çömelme','Öne eğilme'};
motKeys  = {'ML_Yurume','ML_Merdiven_Cikma','ML_Merdiven_Inme','ML_Comelme','ML_One_Egilme'};
ctlNames = {'PID','Empedans','MPC','Hibrit (kalça MPC + diz/bilek PID)'};
ctlKeys  = {'PID','IMPEDANCE','MPC','HYBRID'};
scnNames = {'Sağlıklı','Zayıf (Kh x0.2)'};  scnKeys = {'saglikli','zayif'};
jn = {'Kalça R','Diz R','Bilek R','Kalça L','Diz L','Bilek L'};

R = [];  F = [];  H = [];  last = struct();  playing = false;  tm = [];  t0 = tic;  cursor = gobjects(0);

% ---------------------------------------------------------------- düzen
fig = uifigure('Name','Dış İskelet Sanal Test Platformu (SIL, Simscape Multibody)', ...
    'Position',[20 20 1420 860],'Visible',p.Results.Visible);
fig.CloseRequestFcn = @(~,~) onClose();
g = uigridlayout(fig,[1 2]);  g.ColumnWidth = {330,'1x'};  g.Padding = [6 6 6 6];
L = uigridlayout(g,[18 2]);  L.RowHeight = [repmat({28},1,17) {'1x'}];  L.ColumnWidth = {'1.3x','1x'};
L.RowSpacing = 5;
hdr(1,'KULLANICI');
fBoy  = num(2,'Boy (cm)',175,[140 210]);
fKilo = num(3,'Kilo (kg)',75,[40 150]);
lab(4,'Kullanıcı senaryosu');  dScn = dd(4,scnNames);
hdr(5,'HAREKET VE KONTROL');
lab(6,'Hareket');      dMot = dd(6,motNames);
lab(7,'Kontrolcü');    dCtl = dd(7,ctlNames);
lab(8,'Yardım oranı (%)');
sA = uispinner(L,'Limits',[0 100],'Step',10,'Value',round(100*cfg.Assist));  place(sA,8,2);
lab(9,'Süre (s)');
sT = uispinner(L,'Limits',[1 8],'Step',0.5,'Value',4);  place(sT,9,2);
fBat = num(10,'Batarya (Wh, varsayımsal)',200,[20 2000]);
cM = uicheckbox(L,'Text','Dış iskelet kütlesi (varsayımsal, Exo_Parameters)','Value',true);  place(cM,11,[1 2]);
bSim = uibutton(L,'Text','Simüle et (Simscape)','FontWeight','bold','ButtonPushedFcn',@(~,~) safe(@onSimulate));
place(bSim,12,[1 2]);
bPlay = uibutton(L,'Text','Oynat','Enable','off','ButtonPushedFcn',@(~,~) safe(@onPlay));  place(bPlay,13,1);
bME = uibutton(L,'Text','Mechanics Explorer','Enable','off','ButtonPushedFcn',@(~,~) safe(@onME));
place(bME,13,2);
cH = uicheckbox(L,'Text','İnsan','Value',true,'ValueChangedFcn',@(~,~) safe(@onVis));  place(cH,14,1);
cE = uicheckbox(L,'Text','Dış iskelet','Value',true,'ValueChangedFcn',@(~,~) safe(@onVis));  place(cE,14,2);
lab(15,'Grafik');
dPlot = dd(15,{'Dış iskelet torku','Elektrik gücü','İnsan torku','Açı izleme (sağ)'});
dPlot.ValueChangedFcn = @(~,~) safe(@drawPlot);
sld = uislider(L,'Limits',[0 1],'Value',0,'MajorTicks',[],'MinorTicks',[], ...
    'ValueChangingFcn',@(~,e) safe(@() onScrub(e.Value)));  place(sld,16,[1 2]);
lab(17,'Kare kaydırıcı (durdurunca)');
st = uilabel(L,'Text',sprintf(['Hazır. "Simüle et" Simscape modelini koşar (ilk koşuda model kurulumu ' ...
    '1–2 dk sürebilir).\nSonuçlar simülasyon sonucudur (SIL).']),'WordWrap','on','VerticalAlignment','top');
place(st,18,[1 2]);

Rt = uigridlayout(g,[2 1]);  Rt.RowHeight = {'2.1x','1x'};  Rt.Padding = [0 0 0 0];
ax = uiaxes(Rt);  ax.Layout.Row = 1;  title(ax,'3B görünüm (simüle edilen eklem açıları)');
Bt = uigridlayout(Rt,[1 3]);  Bt.Layout.Row = 2;  Bt.ColumnWidth = {'1.4x','1x','1x'};  Bt.Padding = [0 0 0 0];
axP = uiaxes(Bt);  axP.Layout.Column = 1;
tbl = uitable(Bt,'ColumnName',{'Parametre','İnsan','Dış iskelet'},'RowName',{});  tbl.Layout.Column = 2;
txt = uitextarea(Bt,'Editable','off','FontName','Consolas');  txt.Layout.Column = 3;
fBoy.ValueChangedFcn = @(~,~) safe(@updateTable);  fKilo.ValueChangedFcn = @(~,~) safe(@updateTable);
updateTable();
tm = timer('ExecutionMode','fixedSpacing','Period',0.04,'BusyMode','drop','TimerFcn',@(~,~) tick());
start(tm);

app = struct('fig',fig,'simulate',@() onSimulate(),'close',@() onClose(), ...
    'setInputs',@setInputs,'result',@getR,'frame',@(k) showFrame(k));

% ---------------------------------------------------------------- olaylar
    function r = getR(), r = R; end
    function onSimulate()
        [D, o, key, ctl, dur, asst] = readInputs();
        stopPlay();
        dlg = [];
        if strcmp(fig.Visible,'on')
            dlg = uiprogressdlg(fig,'Title','Simscape','Message', ...
                sprintf('%s / %s koşuluyor (Exo_Bilateral_M3_CL)...',dMot.Value,dCtl.Value),'Indeterminate','on');
        end
        c = onCleanup(@() closeDlg(dlg));
        st.Text = 'Simscape koşuluyor...';  drawnow;
        R = Simscape_Simulation_Manager(D,key,ctl,dur,asst,cfg,o,struct('ExoMass',cM.Value));
        last = struct('D',D,'o',o,'key',key,'ctl',ctl,'dur',dur,'asst',asst,'exo',cM.Value);
        F = Exo_Scene('prepare',R,D);
        H = Exo_Scene('build',ax,F);
        Exo_Scene('visible',H,cH.Value,cE.Value);
        title(ax,sprintf('%s | %s | destek %%%d — simüle edilen eklem açıları',dMot.Value,dCtl.Value,round(100*asst)));
        drawPlot();  updateTable();  updateMetrics();
        showFrame(1);
        bPlay.Enable = 'on';  bME.Enable = 'on';
        if R.Stable
            st.Text = sprintf('Tamam: %.1f s simülasyon, %.0f s hesap. Simülasyon sonucu (SIL).',dur,R.Simscape.WallTime_s);
        else
            st.Text = ['UYARI: Simscape koşusu kararsız/başarısız: ' R.Simscape.Error];
        end
        startPlay();
    end

    function onME()
        if isempty(R), return; end
        st.Text = 'Mechanics Explorer için Simscape yeniden koşuluyor...';  drawnow;
        Simscape_Simulation_Manager(last.D,last.key,last.ctl,last.dur,last.asst,cfg,last.o, ...
            struct('ExoMass',last.exo,'Visualize',true));
        st.Text = 'Mechanics Explorer açıldı (Exo_Bilateral_M3_CL).';
    end

    function onPlay()
        if playing, stopPlay(); else, startPlay(); end
    end
    function startPlay()
        if isempty(F), return; end
        playing = true;  bPlay.Text = 'Durdur';  t0 = tic;
    end
    function stopPlay()
        playing = false;  bPlay.Text = 'Oynat';
    end
    function onScrub(v)
        if isempty(F), return; end
        stopPlay();  showFrame(1 + round(v*(F.N-1)));
    end
    function onVis()
        if ~isempty(H), Exo_Scene('visible',H,cH.Value,cE.Value); end
    end
    function tick()
        if ~playing || isempty(F) || ~isvalid(fig), return; end
        try
            tt = mod(toc(t0), F.t(end));
            showFrame(1 + floor(tt/(F.t(2)-F.t(1))));
            drawnow limitrate;
        catch ME
            disp(ME.message);
        end
    end
    function showFrame(k)
        if isempty(F), return; end
        k = max(1,min(F.N,k));
        Exo_Scene('frame',H,F,k);
        if ~isempty(cursor) && isvalid(cursor), cursor.Value = F.t(k); end
        sld.Value = (k-1)/max(F.N-1,1);
    end

% ---------------------------------------------------------------- grafik, tablo, metrikler
    function drawPlot()
        cla(axP);  hold(axP,'on');  grid(axP,'on');
        if isempty(R), return; end
        t = R.Time;
        switch dPlot.Value
            case 'Dış iskelet torku'
                plot(axP,t,R.Torque');  ylabel(axP,'tau_{exo} (N·m)');  legend(axP,jn,'Location','eastoutside','FontSize',7);
            case 'İnsan torku'
                plot(axP,t,R.TorqueHuman');  ylabel(axP,'tau_{insan} (N·m)');  legend(axP,jn,'Location','eastoutside','FontSize',7);
            case 'Elektrik gücü'
                plot(axP,R.Energy.Time,R.Energy.TimePower,'k');  ylabel(axP,'P_{elek} toplam (W)');
                yline(axP,R.Energy.MeanPowerW,'--r',sprintf('ort. %.0f W',R.Energy.MeanPowerW));
            case 'Açı izleme (sağ)'
                c = lines(3);
                for j = 1:3
                    plot(axP,t,R.QRef(j,:)*180/pi,'--','Color',c(j,:));
                    plot(axP,t,R.Q(j,:)*180/pi,'-','Color',c(j,:));
                end
                ylabel(axP,'açı (°)');  legend(axP,{'kalça ref','kalça','diz ref','diz','bilek ref','bilek'}, ...
                    'Location','eastoutside','FontSize',7);
        end
        xlabel(axP,'zaman (s)');  xlim(axP,[t(1) t(end)]);
        cursor = xline(axP,0,'-','Color',[0.4 0.4 0.4],'HandleVisibility','off');
        hold(axP,'off');
    end

    function updateTable()
        D = Human_Parameters(fBoy.Value/100,fKilo.Value);  B = OpenSim_Body_Model(D);  X = Exo_Parameters(B);
        hz = 0.0855522*B.LengthScale;
        f1 = @(v) sprintf('%.1f',v);  f2 = @(v) sprintf('%.2f',v);
        tbl.Data = { ...
            'Boy (cm)',                 f1(100*D.Height),          '—';
            'Toplam kütle (kg)',        f1(D.Mass),                f1(X.TotalMass);
            'Uyluk boyu (cm)',          f1(100*B.Lt),              f1(100*B.Lt);
            'Baldır boyu (cm)',         f1(100*B.Ls),              f1(100*B.Ls);
            'Ayak, topuk-MTP (cm)',     f1(100*(B.mtpX-B.heelX)),  f1(100*(B.mtpX-B.heelX));
            'Kalça aralığı (cm)',       f1(200*hz),                f1(200*(hz + X.LateralOffset));
            'Uyluk kütlesi (kg)',       f2(B.thigh.m),             f2(X.thigh.m);
            'Baldır kütlesi (kg)',      f2(B.shank.m),             f2(X.shank.m);
            'Ayak kütlesi (kg)',        f2(B.foot.m),              f2(X.foot.m);
            'Pelvis (+gövde) (kg)',     f1(B.pelvis.m + B.torso.m), f1(X.pelvis.m)};
    end

    function updateMetrics()
        if isempty(R), return; end
        E = R.Energy;  Hm = R.HumanEffort;  dur = R.Time(end);
        Pm = E.EnergyWh/(dur/3600);                          % ortalama elektrik gücü (W)
        batH = fBat.Value/max(Pm,eps);
        rm = R.RMSE*180/pi;  [rmax, jmax] = max(rm);
        vs = NaN;  if isfield(E.Motor,'VoltageSatFrac'), vs = 100*max(E.Motor.VoltageSatFrac); end
        s = {
            sprintf('Hareket   : %s',dMot.Value)
            sprintf('Kontrolcü : %s  | destek %%%d',dCtl.Value,round(100*R.Assist))
            sprintf('Senaryo   : %s  | süre %.1f s',dScn.Value,dur)
            ''
            sprintf('RMSE ort. : %.2f°  (en kötü %s %.2f°)',mean(rm),jn{jmax},rmax)
            sprintf('Enerji    : %.1f J = %.4f Wh',E.EnergyJ,E.EnergyWh)
            sprintf('Ort. güç  : %.0f W  (tepe %.0f W)',Pm,E.PeakPowerW)
            sprintf('Batarya   : %.1f saat (%.0f Wh, varsayımsal)',batH,fBat.Value)
            sprintf('İnsan efor: RMS %.1f N·m, poz. iş %.0f J',Hm.TotalRMS_Nm,Hm.TotalPosWork_J)
            sprintf('Tepe tork : %.0f N·m  | tork doyma %%%.1f',max(R.PeakTorque),100*max(R.SatFrac))
            sprintf('Gerilim doyma: %%%.1f  | limit > 0.1°: %%%.1f',vs,100*max(R.LimitHitFrac))
            sprintf('Dış iskelet kütlesi: %s',ternary(R.Simscape.ExoMass,sprintf('%.1f kg (varsayımsal)',Exo_Parameters(OpenSim_Body_Model(R.Profile)).TotalMass),'yok'))
            ''
            'SİMÜLASYON SONUCU (SIL, Simscape Multibody).'
            'İnsan (V3), motor, dişli, dış iskelet ve batarya'
            'değerleri varsayımsaldır.'};
        txt.Value = s;
    end

% ---------------------------------------------------------------- yardımcılar
    function [D, o, key, ctl, dur, asst] = readInputs()
        D = Human_Parameters(fBoy.Value/100,fKilo.Value);
        o = Human_Torque_Model('scenario',scnKeys{strcmp(scnNames,dScn.Value)});
        key = motKeys{strcmp(motNames,dMot.Value)};
        ctl = ctlKeys{strcmp(ctlNames,dCtl.Value)};
        dur = sT.Value;  asst = sA.Value/100;
    end
    function setInputs(s)
        % test için: s.Motion (1..5), s.Controller (1..4), s.Assist (%), s.Duration, s.Scenario (1..2)
        if isfield(s,'Motion'), dMot.Value = motNames{s.Motion}; end
        if isfield(s,'Controller'), dCtl.Value = ctlNames{s.Controller}; end
        if isfield(s,'Scenario'), dScn.Value = scnNames{s.Scenario}; end
        if isfield(s,'Assist'), sA.Value = s.Assist; end
        if isfield(s,'Duration'), sT.Value = s.Duration; end
        if isfield(s,'Plot'), dPlot.Value = s.Plot; drawPlot(); end
    end
    function safe(fcn)
        try
            fcn();
        catch ME
            st.Text = ['Hata: ' ME.message];
            if strcmp(fig.Visible,'on'), uialert(fig,ME.message,'Hata'); else, rethrow(ME); end
        end
    end
    function onClose()
        try stop(tm); delete(tm); catch, end
        delete(fig);
    end
    function hdr(r,s)
        h = uilabel(L,'Text',s,'FontWeight','bold');  place(h,r,[1 2]);
    end
    function lab(r,s)
        h = uilabel(L,'Text',s);  place(h,r,1);
    end
    function h = num(r,s,v,lim)
        lab(r,s);  h = uieditfield(L,'numeric','Value',v,'Limits',lim);  place(h,r,2);
    end
    function h = dd(r,items)
        h = uidropdown(L,'Items',items,'Value',items{1});  place(h,r,2);
    end
end

function place(h,r,c), h.Layout.Row = r;  h.Layout.Column = c; end
function closeDlg(d), if ~isempty(d) && isvalid(d), close(d); end, end
function y = ternary(c,a,b), if c, y = a; else, y = b; end, end
