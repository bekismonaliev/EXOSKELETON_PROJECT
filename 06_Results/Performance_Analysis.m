function out = Performance_Analysis(op, varargin)
%PERFORMANCE_ANALYSIS  Metrik hesabı, karşılaştırma tablosu ve grafikler.
%   M   = Performance_Analysis('metrics', R)                 tek koşu metrikleri
%   tbl = Performance_Analysis('table', Rlist)               karşılaştırma tablosu (MATLAB table)
%   files = Performance_Analysis('plots', Rlist, outDir)     PNG grafikleri üretir (görünmez figür)
%   Rlist: Simulation_Manager çıktıları (cell). Hepsi AYNI profil/hareket/başlangıç koşulunda olmalıdır.
%   TANIMLAR (hepsi çözülen dinamikten):
%    RMSE/MAE/Max: 6 eklem, tüm zaman, derece.  Tepe/RMS tork: exo aktüatör torku (N·m).
%    Yerleşme süresi: |e| bandın içinde kalmaya başladığı an; band=max(0.5 deg, %5|e0|, 2xson-çevrim RMSE).
%    Aşım %: ilk min(1.5 s, kayıt) penceresinde e0'a ters yöndeki en büyük sapma / |e0| (|e0|<0.5 deg ise 0).
%    Kararlılık: sonlu + iptal yok + max|e|<30 deg + son çevrim RMSE <= 3x genel RMSE + 0.5 deg (sezgisel).
switch lower(op)
    case 'metrics', out = metrics(varargin{1});
    case 'table',   out = makeTable(varargin{1});
    case 'plots',   out = makePlots(varargin{:});
    case 'label',   out = labelOf(varargin{1});
    otherwise, error('Performance_Analysis:op','Bilinmeyen işlem: %s',op);
end
end

function M = metrics(R)
d2r = pi/180;  e = R.e/d2r;  t = R.t(:);  N = numel(t);
M.rmse6 = sqrt(mean(e.^2,1));  M.mae6 = mean(abs(e),1);  M.max6 = max(abs(e),[],1);
M.RMSE = sqrt(mean(e(:).^2));  M.MAE = mean(abs(e(:)));  M.MaxErr = max(abs(e(:)));
M.peakTau6 = max(abs(R.tauExo),[],1);  M.peakTau = max(M.peakTau6);
M.rmsTau6 = sqrt(mean(R.tauExo.^2,1));  M.rmsTau = sqrt(mean(R.tauExo(:).^2));
% son çevrim
n1 = max(round(N/ max(R.opts.nCycles,1)),10);  il = max(1,N-n1+1):N;
rmsLast = sqrt(mean(e(il,:).^2,1));
M.settle6 = zeros(1,6);  M.os6 = zeros(1,6);
tw = min(1.5,t(end));  iw = t <= tw;
for j = 1:6
    e0 = e(1,j);  band = max([0.5, 0.05*abs(e0), 2*rmsLast(j)]);
    idx = find(abs(e(:,j)) > band,1,'last');
    if isempty(idx), M.settle6(j) = 0; elseif idx >= N, M.settle6(j) = t(end); else, M.settle6(j) = t(idx+1); end
    if abs(e0) < 0.5, M.os6(j) = 0;
    else, M.os6(j) = 100*max(0,max(-sign(e0)*e(iw,j)))/abs(e0); end
end
M.settle = mean(M.settle6);  M.overshoot = mean(M.os6);
M.stable = ~R.aborted && all(isfinite(e(:))) && M.MaxErr < 30 && sqrt(mean(rmsLast.^2)) <= 3*M.RMSE + 0.5;
M.humanRMS = sqrt(mean(R.tauHuman(:).^2));  M.humanPeak = max(abs(R.tauHuman(:)));
M.humanWork_J = trapz(t,sum(max(R.tauHuman.*R.qd,0),2));
E = R.energy;
M.E_J = E.E_J;  M.E_Wh = E.E_Wh;  M.Pavg = E.Pavg;  M.Emech_pos_J = E.Emech_pos_J;
M.limitExcDeg = max(R.limitExcDeg);  M.satFrac = mean(R.satFrac);
end

function s = labelOf(R)
if ~R.opts.exoOn, s = 'Yardımsız'; else, s = R.opts.ctrl; end
end

function T = makeTable(Rlist)
n = numel(Rlist);
lab = cell(n,1);  v = zeros(n,13);
for i = 1:n
    R = Rlist{i};  lab{i} = labelOf(R);  m = R.metrics;
    v(i,:) = [m.RMSE m.MAE m.MaxErr m.peakTau m.rmsTau m.settle m.overshoot m.E_J m.E_Wh m.Pavg m.humanRMS m.humanWork_J double(m.stable)];
end
T = array2table(v,'VariableNames',{'RMSE_deg','MAE_deg','MaksHata_deg','TepeTork_Nm','RMSTork_Nm', ...
    'Yerlesme_s','Asim_yuzde','Enerji_J','Enerji_Wh','OrtGuc_W','InsanRMSTork_Nm','InsanPozitifIs_J','Kararli'});
T = addvars(T,lab,'Before',1,'NewVariableNames','Yontem');
end

function files = makePlots(Rlist,outDir)
if ~exist(outDir,'dir'), mkdir(outDir); end
n = numel(Rlist);  lab = cellfun(@labelOf,Rlist,'UniformOutput',false);
col = lines(max(n,3));  jn = Rlist{1}.J.names;  d2r = pi/180;
t0 = Rlist{1}.t;  files = {};
leg = 1;  ix = @(j) (leg-1)*3 + j;          % sağ bacak grafikleri
% 1) açılar
f = newFig('Açılar'); tl = tiledlayout(3,1,'TileSpacing','compact'); title(tl,'Referans ve gerçek eklem açıları (sağ bacak)');
for j = 1:3
    nexttile; hold on; grid on;
    plot(t0,Rlist{1}.qref(:,ix(j))/d2r,'k--','LineWidth',1.4,'DisplayName','Referans');
    for i = 1:n, plot(Rlist{i}.t,Rlist{i}.q(:,ix(j))/d2r,'Color',col(i,:),'DisplayName',lab{i}); end
    ylabel([jn{j} ' (deg)']); if j == 1, legend('Location','best'); end
end
xlabel('Zaman (s)'); files = save_(f,outDir,'01_acilar',files);;
% 2) hata
f = newFig('Hata'); tl = tiledlayout(3,1,'TileSpacing','compact'); title(tl,'Eklem açı takip hatası (sağ bacak)');
for j = 1:3
    nexttile; hold on; grid on;
    for i = 1:n, plot(Rlist{i}.t,Rlist{i}.e(:,ix(j))/d2r,'Color',col(i,:),'DisplayName',lab{i}); end
    ylabel([jn{j} ' (deg)']); if j == 1, legend('Location','best'); end
end
xlabel('Zaman (s)'); files = save_(f,outDir,'02_hata',files);;
% 3) tork
f = newFig('Tork'); tl = tiledlayout(3,1,'TileSpacing','compact'); title(tl,'Exo aktüatör torku (sağ bacak)');
for j = 1:3
    nexttile; hold on; grid on;
    for i = 1:n, plot(Rlist{i}.t,Rlist{i}.tauExo(:,ix(j)),'Color',col(i,:),'DisplayName',lab{i}); end
    yline(Rlist{1}.J.tauMax(j),'r:'); yline(-Rlist{1}.J.tauMax(j),'r:');
    ylabel([jn{j} ' (N·m)']); if j == 1, legend('Location','best'); end
end
xlabel('Zaman (s)'); files = save_(f,outDir,'03_tork',files);;
% 4) açısal hız
f = newFig('Hız'); tl = tiledlayout(3,1,'TileSpacing','compact'); title(tl,'Açısal hız (sağ bacak)');
for j = 1:3
    nexttile; hold on; grid on;
    for i = 1:n, plot(Rlist{i}.t,Rlist{i}.qd(:,ix(j)),'Color',col(i,:),'DisplayName',lab{i}); end
    ylabel([jn{j} ' (rad/s)']); if j == 1, legend('Location','best'); end
end
xlabel('Zaman (s)'); files = save_(f,outDir,'04_aci_hiz',files);;
% 5) güç ve enerji
f = newFig('Güç'); tl = tiledlayout(3,1,'TileSpacing','compact'); title(tl,'Güç ve enerji (6 eklem toplamı)');
nexttile; hold on; grid on; ylabel('Mekanik güç (W)');
for i = 1:n, plot(Rlist{i}.t,Rlist{i}.energy.PmechTot,'Color',col(i,:),'DisplayName',lab{i}); end
legend('Location','best');
nexttile; hold on; grid on; ylabel('Elektriksel güç (W)');
for i = 1:n, plot(Rlist{i}.t,Rlist{i}.energy.Ptot,'Color',col(i,:)); end
nexttile; hold on; grid on; ylabel('Toplam enerji (J)');
for i = 1:n, plot(Rlist{i}.t,Rlist{i}.energy.cumJ,'Color',col(i,:)); end
xlabel('Zaman (s)'); files = save_(f,outDir,'05_guc_enerji',files);;
% 6) yer tepki kuvveti (modelde dış yük olarak verilen)
f = newFig('GRF'); hold on; grid on;
plot(t0,Rlist{1}.Fz(:,1),'DisplayName','Sağ Fz'); plot(t0,Rlist{1}.Fz(:,2),'DisplayName','Sol Fz');
xlabel('Zaman (s)'); ylabel('Dikey yer tepkisi (N)'); legend('Location','best');
title('Yer tepki kuvveti (modelde verilen dış yük; manşet temas kuvveti DEĞİLDİR)'); files = save_(f,outDir,'06_yer_tepkisi',files);;
% 7) eklem limitleri
f = newFig('Limit'); tl = tiledlayout(3,1,'TileSpacing','compact'); title(tl,'Eklem açıları ve anatomik limitler (sağ bacak)');
for j = 1:3
    nexttile; hold on; grid on;
    for i = 1:n, plot(Rlist{i}.t,Rlist{i}.q(:,ix(j))/d2r,'Color',col(i,:),'DisplayName',lab{i}); end
    yline(Rlist{1}.J.limDeg(j,1),'r--'); yline(Rlist{1}.J.limDeg(j,2),'r--');
    ylabel([jn{j} ' (deg)']);
end
xlabel('Zaman (s)'); files = save_(f,outDir,'07_eklem_limitleri',files);;
% 8) algoritma bazında enerji + RMSE
f = newFig('Karşılaştırma'); tl = tiledlayout(1,2,'TileSpacing','compact');
nexttile; bar(categorical(lab,lab),cellfun(@(R) R.metrics.E_J,Rlist)); ylabel('Toplam elektriksel enerji (J)'); grid on; title('Enerji');
nexttile; bar(categorical(lab,lab),cellfun(@(R) R.metrics.RMSE,Rlist)); ylabel('RMSE (deg)'); grid on; title('Takip hatası');
files = save_(f,outDir,'08_algoritma_karsilastirma',files);;
end

function f = newFig(name)
f = figure('Visible','off','Color','w','Position',[100 100 1000 750],'Name',name);
end

function files = save_(f,outDir,name,files)
p = fullfile(outDir,[name '.png']);
try
    exportgraphics(f,p,'Resolution',150);
catch
    saveas(f,p);
end
files{end+1} = p;
close(f);
end
