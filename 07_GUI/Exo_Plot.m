function cursor = Exo_Plot(axP, R, choice)
%EXO_PLOT  M4 arayüzünün alt grafik paneli (10.12.2026). Arayüz (uiaxes) ve testler (axes) aynı kodu kullanır.
%   cursor = Exo_Plot(axP, R, choice)
%   choice: 'Dış iskelet torku' | 'Elektrik gücü' | 'İnsan torku' | 'Açı izleme (sağ)'
%   Dönüş: zaman imleci (xline). Her çizimde eksen tamamen sıfırlanır (görünüm, limit modları, önceki nesneler)
%   ve y sınırları veriden açıkça ayarlanır; veri yoksa/NaN ise eksende uyarı yazar.
%   (Hata düzeltmesi: yürümede grafik y 0-1 ve yalnız dikey çizgilerle görünüyordu.)
%   Simülasyon sonucu; değerler varsayımsal parametrelerle.

jn = {'Kalça R','Diz R','Bilek R','Kalça L','Diz L','Bilek L'};
cla(axP);  legend(axP,'off');                       % önceki çizim; görünüm ve limit modları elle sıfırlanır
set(axP, 'XLimMode','auto', 'YLimMode','auto', 'ZLimMode','auto', 'DataAspectRatioMode','auto', ...
    'PlotBoxAspectRatioMode','auto', 'XScale','linear', 'YScale','linear');   % ('reset' uiaxes Layout'unu bozabilir)
hold(axP,'on');  grid(axP,'on');  box(axP,'on');  view(axP,2);
cursor = gobjects(0);
if isempty(R), hold(axP,'off'); return; end
t = R.Time(:);
switch choice
    case 'Dış iskelet torku'
        Y = rows6(R.Torque, numel(t));  plot(axP, t, Y.');  ylabel(axP,'tau_{exo} (N·m)');  leg = jn;
    case 'İnsan torku'
        Y = rows6(R.TorqueHuman, numel(t));  plot(axP, t, Y.');  ylabel(axP,'tau_{insan} (N·m)');  leg = jn;
    case 'Elektrik gücü'
        t = R.Energy.Time(:);  Y = R.Energy.TimePower(:).';
        plot(axP, t, Y, 'k');  ylabel(axP,'P_{elek} toplam (W)');  leg = {};
        yline(axP, R.Energy.MeanPowerW, '--r', sprintf('ort. %.0f W', R.Energy.MeanPowerW), 'HandleVisibility','off');
    otherwise                                       % 'Açı izleme (sağ)'
        Q = rows6(R.Q, numel(t))*180/pi;  QR = rows6(R.QRef, numel(t))*180/pi;  c = lines(3);
        for j = 1:3
            plot(axP, t, QR(j,:), '--', 'Color', c(j,:));
            plot(axP, t, Q(j,:), '-', 'Color', c(j,:));
        end
        Y = [Q(1:3,:); QR(1:3,:)];  ylabel(axP,'açı (°)');
        leg = {'kalça ref','kalça','diz ref','diz','bilek ref','bilek'};
end
xlabel(axP,'zaman (s)');
ok = isfinite(Y);
if ~any(ok(:))
    text(axP, 0.5, 0.5, 'Veri yok (koşu başarısız?)', 'Units','normalized', 'HorizontalAlignment','center');
    hold(axP,'off');  return;
end
lo = min(Y(ok));  hi = max(Y(ok));  pad = max(0.08*(hi - lo), 1e-3);
xlim(axP, [t(1) t(end)]);  ylim(axP, [lo - pad, hi + pad]);
if ~isempty(leg), legend(axP, leg, 'Location','eastoutside', 'FontSize',7, 'AutoUpdate','off'); end
cursor = xline(axP, t(1), '-', 'Color',[0.4 0.4 0.4], 'HandleVisibility','off');
hold(axP,'off');
end

function Y = rows6(Y, n)
% 6 x N biçimine getir (sütun/satır yönünden bağımsız)
if size(Y,2) ~= n && size(Y,1) == n, Y = Y.'; end
end
