function report = test_motion_library()
%TEST_MOTION_LIBRARY  Motion_Library (M2) ve Sagittal_Inverse_Dynamics doğrulaması (10.12.2026).
%   Çıktı: 06_Results\20261210_m2\MotionLibrary_checks_<zaman>.csv ve MotionLibrary_<hareket>_<zaman>.png
%   Literatür değerleri ve kaynakları: docs/M2_Motion_Library.md. Tüm sonuçlar simülasyon sonucudur.
%   Kabul ölçütleri (Karar, CHANGELOG): ID (ölçülen GRF) r >= 0.95 ve RMSE <= %10 tepe-tepe;
%   CoP ayak içinde (topuk..MTP, ±1 cm; çömelme ve eğilme). Merdiven (kalibre edilmiş profil, 10.12.2026):
%   tepe açılar hedef ±2 deg, tepe momentler hedef ±max(0.05 N·m/kg, %5); CoP kontrolü uygulanmaz.

cfg = setup_project();
stamp = char(datetime('now','Format','yyyyMMdd_HHmmss'));
outDir = fullfile(cfg.Root,'06_Results','20261210_m2');
if ~isfolder(outDir), mkdir(outDir); end
D = Human_Parameters(1.75,75);
checks = {}; status = {}; detail = {};
    function add(name, ok, msg), checks{end+1} = name; status{end+1} = ternary(ok,'PASS','FAIL'); detail{end+1} = msg; end
    function info(name, msg),    checks{end+1} = name; status{end+1} = 'INFO'; detail{end+1} = msg; end

%% 1. Ters dinamik doğrulaması (OpenSim gait2354 yürüme)
V = validateWalkingID();
okBU = all(V.r_bottomUp >= 0.95) && all(V.RMSEpct_bottomUp <= 10);
add('ID (ölçülen GRF, aşağıdan yukarı) ~ OpenSim ID', okBU, sprintf('r min %.3f, RMSE maks %.1f%%', min(V.r_bottomUp), max(V.RMSEpct_bottomUp)));
info('ID (yük paylaşımı, yukarıdan aşağı) ~ OpenSim ID (yürüme)', sprintf('r %s, RMSE%% %s', ...
    mat2str(round(V.r_topDown',2)), mat2str(round(V.RMSEpct_topDown',0))));
writetable(V, fullfile(outDir,['ID_validation_walking_' stamp '.csv']));

%% 2. Her hareket: temel kontroller
names = {'Yurume','Merdiven_Cikma','Merdiven_Inme','Comelme','One_Egilme'};
lim = cfg.AngleLimitsDeg;  S = struct();
for i = 1:numel(names)
    nm = names{i};
    M = Motion_Library('build', nm, D);  T = M.T;
    t = linspace(0, T, 801);  t = t(1:end-1);
    [q,dq,tau,mi] = Motion_Library('sample', nm, t, D);
    S.(nm) = struct('q',q,'dq',dq,'tau',tau,'info',mi,'M',M,'t',t);
    okShape = isequal(size(q),[6 numel(t)]) && isequal(size(dq),size(q)) && isequal(size(tau),size(q));
    okFin = all(isfinite([q(:);dq(:);tau(:)]));
    qa = Motion_Library('sample',nm,0.37,D);  qb = Motion_Library('sample',nm,0.37+T,D);
    fdq = gradient(q, t(2)-t(1));  ddiff = max(max(abs(fdq(:,2:end-1) - dq(:,2:end-1))));
    okSup = all(abs(sum(mi.Support,1) - 1) < 1e-9);
    add([nm ': boyut, sonluluk, periyodiklik, destek toplamı'], okShape && okFin && max(abs(qa-qb)) < 1e-9 && okSup, ...
        sprintf('T = %.3f s', T));
    add([nm ': analitik dq ~ sayısal türev'], ddiff < 0.05*max(1,max(abs(dq(:)))), sprintf('maks fark %.4f rad/s', ddiff));
    qd = q*180/pi;  out = zeros(6,1);
    for j = 1:6, jj = mod(j-1,3)+1; out(j) = mean(qd(j,:) < lim(jj,1) | qd(j,:) > lim(jj,2)); end
    info([nm ': dış iskelet açı limiti dışında kalan oran [kalça diz bilek] sağ'], mat2str(round(100*out(1:3)',1)));
    plotMotion(nm, t, q, tau, mi, fullfile(outDir,['MotionLibrary_' nm '_' stamp '.png']));
end

%% 3. Literatür karşılaştırmaları
% Çömelme (Endo 2020 Tablo 1 sağ): en alt noktada kalça 124.6, diz 125.2, gövde 33.2 deg (yapı gereği);
% bilek dengeden çözülür ve Endo 25.9 ± 5.1 deg ile karşılaştırılır.
X = S.Comelme;  [~,kb] = max(X.q(2,:));  qb = X.q(1:3,kb)'*180/pi;
add('Çömelme en alt nokta kalça/diz/gövde = Endo 2020 [124.6 125.2 33.2] deg', ...
    max(abs([qb(1:2) X.info.TrunkForwardDeg(kb)] - [124.6 125.2 33.2])) < 0.5, ...
    mat2str(round([qb(1:2) X.info.TrunkForwardDeg(kb)],1)));
info('Çömelme bilek dorsifleksiyonu (dengeden) / Endo 2020 25.9 ± 5.1 deg', sprintf('%.1f deg', qb(3)));
add('Çömelme statik denge çözülebildi (tüm örnekler)', X.M.UnbalancedFrac == 0, sprintf('dengesiz oran %.3f', X.M.UnbalancedFrac));
add('Çömelme CoP ayak içinde', copInFoot(X), copStr(X));
info('Çömelme diz ekstansör momenti tepe (N·m/kg)', sprintf('%.2f', -min(X.tau(2,:))/D.Mass));
% Öne eğilme (Tafazzol 2014 pelvis 53.0, Esola 1996 kalça 69.4 deg)
X = S.One_Egilme;  [~,kb] = max(X.info.Pelvis.TiltForwardDeg);
add('Öne eğilme pelvis tepe = Tafazzol 2014 53.0 deg', abs(X.info.Pelvis.TiltForwardDeg(kb) - 53.0) < 0.5, sprintf('%.1f deg', X.info.Pelvis.TiltForwardDeg(kb)));
info('Öne eğilme kalça tepe (dengeden) / Esola 1996 69.4 deg', sprintf('%.1f deg', max(X.q(1,:))*180/pi));
add('Öne eğilme CoP ayak içinde', copInFoot(X), copStr(X));
% Merdiven: KALİBRE EDİLMİŞ PROFİL. Hedefler Riener 2002 + Protopapadaki 2007 ortalaması
% (Böhme 2022, DOI 10.1017/wtc.2022.1, Tablo A1-A2). Açı ±2 deg; moment ±max(0.05 N·m/kg, %5).
for nm = {'Merdiven_Cikma','Merdiven_Inme'}
    X = S.(nm{1});  c = X.M.Calibration.Targets;  qd = X.q*180/pi;  tk = X.tau/D.Mass;
    ang = [max(qd(1,:)) max(qd(2,:)) -min(qd(3,:)) max(qd(3,:))];
    angT = [c.hipF c.kneeF c.anklePF c.ankleDF];
    add([nm{1} ': tepe açılar [kalçaF dizF bilekPF bilekDF] = hedef (±2 deg)'], all(abs(ang - angT) <= 2), ...
        sprintf('%s / hedef %s', mat2str(round(ang,1)), mat2str(round(angT,1))));
    mom = [max(tk(1,:)) -min(tk(1,:)) -min(tk(2,:)) -min(tk(3,:))];
    momT = [c.mHipF c.mHipE c.mKneeE c.mAnklePF];
    add([nm{1} ': tepe momentler [kalçaF kalçaE dizE bilekPF] = hedef (N·m/kg)'], ...
        all(abs(mom - momT) <= max(0.05, 0.05*momT)), sprintf('%s / hedef %s', mat2str(round(mom,3)), mat2str(round(momT,3))));
    dfT = c.mAnkleDF;  dfM = max(tk(3,:));                     % Karar 10.12: DF tepe = ölçülmüş yürüme verisi
    add([nm{1} ': bilek DF momenti tepe = yürüme ID (OpenSim, ölçülmüş) hedefi (N·m/kg)'], ...
        abs(dfM - dfT) <= max(0.05, 0.05*dfT), sprintf('%.3f / hedef %.3f', dfM, dfT));
    add([nm{1} ': sol bacak = sağ bacak (yarım periyot kaydırmalı) tepe değerleri'], ...
        max(abs([max(qd(4,:)) max(qd(5,:))] - ang(1:2))) < 0.5 && abs(-min(tk(5,:)) - mom(3)) < 0.02, '');
    info([nm{1} ': ham (kalibrasyon öncesi) açı / moment tepeleri'], sprintf('açı %s deg, moment %s N·m/kg', ...
        mat2str(round(X.M.Calibration.Angles.raw,1)), mat2str(round(X.M.Calibration.Moments.raw,2))));
    info([nm{1} ': CoP kontrolü'], 'uygulanmaz: kalibre edilmiş (ölçeklenmiş) tau dinamik olarak tutarlı değil');
end
% Bağımsız karşılaştırma (kalibrasyonda kullanılmadı): derleme Appl Bionics Biomech 2020 Tablo 8, Riener 17x29 cm
info('Merdiven çıkma diz E / Riener 17x29 (derleme) 1.093 N·m/kg', sprintf('%.2f', -min(S.Merdiven_Cikma.tau(2,:))/D.Mass));
info('Merdiven inme diz E / Riener 17x29 (derleme) 1.345 N·m/kg', sprintf('%.2f', -min(S.Merdiven_Inme.tau(2,:))/D.Mass));

%% 4. Rapor
report = table(checks',status',detail','VariableNames',{'Check','Status','Detail'});
writetable(report, fullfile(outDir,['MotionLibrary_checks_' stamp '.csv']));
disp(report);
fprintf('%d/%d kontrol PASS (%d bilgi satırı)\n', sum(strcmp(status,'PASS')), sum(~strcmp(status,'INFO')), sum(strcmp(status,'INFO')));
end

% ---------------------------------------------------------------------------------------------
function ok = copInFoot(X)
c = X.info.CoPrel(:);  c = c(isfinite(c));  B = X.M.Body;
ok = ~isempty(c) && min(c) >= B.heelX - 0.01 && max(c) <= B.mtpX + 0.01;
end
function s = copStr(X)
c = X.info.CoPrel(:);  c = c(isfinite(c));  B = X.M.Body;
s = sprintf('CoP [%.3f %.3f] m; ayak [%.3f %.3f] m (bileğe göre)', min(c), max(c), B.heelX, B.mtpX);
end

function plotMotion(nm, t, q, tau, mi, file)
f = figure('Visible','off','Color','w','Position',[100 100 1000 650]);
tl = tiledlayout(f,2,2);  title(tl, [strrep(nm,'_',' ') ' — simülasyon (Motion\_Library)'], 'Interpreter','tex');
ax = nexttile(tl); plot(ax,t,q(1:3,:)*180/pi,'LineWidth',1.2); hold(ax,'on'); plot(ax,t,q(4:6,:)*180/pi,'--');
grid(ax,'on'); ylabel(ax,'açı (deg)'); legend(ax,{'Kalça R','Diz R','Bilek R','Kalça L','Diz L','Bilek L'},'Location','best','FontSize',7);
ax = nexttile(tl); plot(ax,t,tau(1:3,:),'LineWidth',1.2); hold(ax,'on'); plot(ax,t,tau(4:6,:),'--');
grid(ax,'on'); ylabel(ax,'tau\_bio (N·m)');
ax = nexttile(tl); plot(ax,t,mi.Pelvis.TiltForwardDeg,t,mi.TrunkForwardDeg,'LineWidth',1.2); grid(ax,'on');
ylabel(ax,'öne eğim (deg)'); legend(ax,{'pelvis','gövde'},'Location','best');
ax = nexttile(tl); plot(ax,t,mi.Support','LineWidth',1.2); grid(ax,'on'); ylabel(ax,'destek payı'); xlabel(ax,'zaman (s)');
legend(ax,{'sağ','sol'},'Location','best');
exportgraphics(f, file);  close(f);
end

function S = validateWalkingID()
% Sagittal_Inverse_Dynamics: OpenSim gait2354 subject01 kinematiği ile, (a) ölçülen GRF/CoP (aşağıdan yukarı)
% ve (b) dikey kuvvet oranıyla yük paylaşımı (yukarıdan aşağı); referans OpenSim Inverse Dynamics.
root = 'C:\Users\W11\Documents\opensim-models-master\Pipelines\Gait2354_Simbody';
ref = OpenSim_Reference_Loader('load');  T = ref.Period;  t0 = ref.T0;  H = 8;
[hq,Dq] = rd(fullfile(root,'OutputReference','subject01_walk1_ik.mot'));
tq = Dq(:,strcmp(hq,'time')) - t0;  col = @(n) Dq(:,strcmp(hq,n));
A = fb(tq,T,H);
cTilt = A\(col('pelvis_tilt')*pi/180);  cLum = A\(col('lumbar_extension')*pi/180);  cTy = A\col('pelvis_ty');
cTx = [A tq]\col('pelvis_tx');
[hg,Dg] = rd(fullfile(root,'subject01_walk1_grf.mot'));  tg = Dg(:,strcmp(hg,'time')) - t0;
t = linspace(max(tq(1),tg(1))+0.02, min(tq(end),tg(end))-0.02, 600);
[q,dq,tauOS] = OpenSim_Reference_Loader('sample', t);  ddq = gradient(dq, t(2)-t(1));
[bP,dbP,ddbP] = ev(cTilt,t,T,H);  [lu,dlu,ddlu] = ev(cLum,t,T,H);  [ty,~,ddty] = ev(cTy,t,T,H);
[tx0,~,ddtx] = ev(cTx(1:end-1),t,T,H);  tx = tx0 + cTx(end)*t;
B = OpenSim_Body_Model([], fullfile(root,'OutputReference','subject01_simbody.osim'));
ho = B.hipOff;  r = [cos(bP)*ho(1) - sin(bP)*ho(2); sin(bP)*ho(1) + cos(bP)*ho(2)];
K = struct('bP',bP,'dbP',dbP,'ddbP',ddbP,'bT',bP+lu,'dbT',dbP+dlu,'ddbT',ddbP+ddlu);
K.hip = [tx; ty] + r;  K.ddhip = [ddtx; ddty] + ddbP.*[-r(2,:); r(1,:)] - dbP.^2.*r;
sd = {'R','L'};
for s = 1:2
    j = (s-1)*3;  Q = struct();
    Q.bt = bP + q(j+1,:);  Q.dbt = dbP + dq(j+1,:);  Q.ddbt = ddbP + ddq(j+1,:);
    Q.bs = Q.bt - q(j+2,:); Q.dbs = Q.dbt - dq(j+2,:); Q.ddbs = Q.ddbt - ddq(j+2,:);
    Q.bf = Q.bs + q(j+3,:); Q.dbf = Q.dbs + dq(j+3,:); Q.ddbf = Q.ddbs + ddq(j+3,:);
    K.(sd{s}) = Q;
end
gi = @(n) interp1(tg, Dg(:,strcmp(hg,n)), t);
fR = gi('ground_force_vy');  fL = gi('1_ground_force_vy');  cR = fR > 20;  cL = fL > 20;  sm = max(fR.*cR + fL.*cL, 1);
K.w = [fR.*cR./sm; fL.*cL./sm];
ID = Sagittal_Inverse_Dynamics(B, K);
K2 = K;  K2.GRFin = zeros(2,2,numel(t));  K2.CoPin = zeros(2,2,numel(t));
K2.GRFin(1,1,:) = gi('ground_force_vx');    K2.GRFin(2,1,:) = fR;
K2.GRFin(1,2,:) = gi('1_ground_force_vx');  K2.GRFin(2,2,:) = fL;
K2.CoPin(1,1,:) = gi('ground_force_px');    K2.CoPin(2,1,:) = gi('ground_force_py');
K2.CoPin(1,2,:) = gi('1_ground_force_px');  K2.CoPin(2,2,:) = gi('1_ground_force_py');
ID2 = Sagittal_Inverse_Dynamics(B, K2);
J = {'Hip_R';'Knee_R';'Ankle_R';'Hip_L';'Knee_L';'Ankle_L'};
rb = zeros(6,1); eb = rb; rt = rb; et = rb; pp = rb;
for j = 1:6
    b = tauOS(j,:);  pp(j) = max(b) - min(b);
    rb(j) = corr(ID2.tau(j,:)', b');  eb(j) = 100*sqrt(mean((ID2.tau(j,:)-b).^2))/pp(j);
    rt(j) = corr(ID.tau(j,:)', b');   et(j) = 100*sqrt(mean((ID.tau(j,:)-b).^2))/pp(j);
end
S = table(J, rb, eb, rt, et, pp, 'VariableNames', {'Joint','r_bottomUp','RMSEpct_bottomUp','r_topDown','RMSEpct_topDown','OS_PtP_Nm'});
end

function [names,D] = rd(file)
L = splitlines(string(fileread(file)));  i = find(strcmpi(strtrim(L),'endheader'),1);
names = cellstr(split(strtrim(L(i+1))))';  num = sscanf(char(strjoin(L(i+2:end),' ')),'%f');
D = reshape(num,numel(names),[])';
end
function A = fb(t,T,H)
t = t(:); w = 2*pi/T; A = ones(numel(t),2*H+1);
for k = 1:H, A(:,2*k) = cos(k*w*t); A(:,2*k+1) = sin(k*w*t); end
end
function [y,dy,ddy] = ev(c,t,T,H)
t = t(:); w = 2*pi/T; y = c(1)*ones(size(t)); dy = 0*t; ddy = 0*t;
for k = 1:H
    a = c(2*k); b = c(2*k+1); C = cos(k*w*t); Sn = sin(k*w*t);
    y = y + a*C + b*Sn; dy = dy + k*w*(-a*Sn + b*C); ddy = ddy - (k*w)^2*(a*C + b*Sn);
end
y = y'; dy = dy'; ddy = ddy';
end
function y = ternary(c,a,b), if c, y = a; else, y = b; end, end
