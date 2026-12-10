function H = Human_Effort(tauH, dq, t)
%HUMAN_EFFORT  İnsan eforu metrikleri (simülasyon sonucu; insan modeli varsayımsaldır).
%   H = Human_Effort(tauH, dq, t)
%   tauH : 6xN insan eklem torku (N·m)   dq : 6xN eklem hızı (rad/s)   t : 1xN veya Nx1 zaman (s)
%   Alanlar (6x1, eklem sırası [Hip_R Knee_R Ankle_R Hip_L Knee_L Ankle_L]):
%     RMS_Nm        sqrt(mean(tauH.^2))
%     Peak_Nm       max(|tauH|)
%     PosWork_J     ∫ max(tauH·dq, 0) dt     (trapz; kasın ürettiği pozitif iş)
%     AbsWork_J     ∫ |tauH·dq| dt           (trapz)
%   Toplamlar: TotalRMS_Nm (tüm eklemler birlikte RMS), TotalPosWork_J, TotalAbsWork_J.
t = t(:)';
P = tauH.*dq;
H = struct();
H.RMS_Nm    = sqrt(mean(tauH.^2,2));
H.Peak_Nm   = max(abs(tauH),[],2);
H.PosWork_J = trapz(t, max(P,0), 2);
H.AbsWork_J = trapz(t, abs(P), 2);
H.TotalRMS_Nm    = sqrt(mean(tauH(:).^2));
H.TotalPosWork_J = sum(H.PosWork_J);
H.TotalAbsWork_J = sum(H.AbsWork_J);
H.Note = 'Simülasyon sonucu; insan torku modeli ve parametreleri varsayımsaldır.';
end
