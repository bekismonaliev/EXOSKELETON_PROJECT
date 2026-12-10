function m = Motor_Model(tau,dq,p)
% DC motor quasi-static electrical model. Sign convention: positive power
% consumes energy; negative mechanical power may regenerate up to etaReg.
% Dişli (10.12.2026, VARSAYIMSAL değerler cfg.Motor.GearRatio / GearEff):
%   eklem torku = N·eta_g·motor torku  ->  tau_m = tau/(N·eta_g)
%   motor hızı  = N·eklem hızı         ->  w_m  = N·dq
%   Akım, gerilim, mekanik güç ve bakır kaybı MOTOR tarafında hesaplanır.
%   GearRatio/GearEff yoksa N = 1, eta_g = 1 (eski davranış, bit bit aynı).
%   Not: gerilim Vmax ile kırpılır ama elektriksel güç formülünde kullanılmaz;
%   VoltageSatFrac > 0 ise motor bu hızı gerçekte veremez (Ke/N uyumsuzluğu).
if nargin<3,p=struct('Kt',.25,'R',.35,'Ke',.25,'eta',.82,'Vmax',48,'Imax',35,'etaReg',.35);end
Ng=1; eg=1;
if isfield(p,'GearRatio'), Ng=p.GearRatio; end
if isfield(p,'GearEff'),   eg=p.GearEff;   end
tm=tau./(Ng*eg); wm=Ng.*dq;
Iraw=tm./p.Kt; I=max(min(Iraw,p.Imax),-p.Imax);
Vraw=p.R*I+p.Ke.*wm; V=max(min(Vraw,p.Vmax),-p.Vmax);
Pmech=tm.*wm; copper=p.R.*I.^2;
Pelec=max(Pmech,0)/p.eta+copper-p.etaReg*max(-Pmech,0);
m=struct('Current',I,'Voltage',V,'MechanicalPower',Pmech, ...
 'CopperLoss',copper,'ElectricalPower',max(Pelec,0),'ThermalLoss',copper);
m.GearRatio=Ng; m.GearEff=eg;
m.MotorTorque=tm; m.MotorSpeed=wm; m.JointPower=tau.*dq;
m.CurrentSatFrac=mean(abs(Iraw(:))>p.Imax);
m.VoltageSatFrac=mean(abs(Vraw(:))>p.Vmax);
end
