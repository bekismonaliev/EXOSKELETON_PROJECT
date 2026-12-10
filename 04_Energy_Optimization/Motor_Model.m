function m = Motor_Model(tau,dq,p)
% DC motor quasi-static electrical model. Sign convention: positive power
% consumes energy; negative mechanical power may regenerate up to etaReg.
if nargin<3,p=struct('Kt',.25,'R',.35,'Ke',.25,'eta',.82,'Vmax',48,'Imax',35,'etaReg',.35);end
I=tau./p.Kt; I=max(min(I,p.Imax),-p.Imax);
V=p.R*I+p.Ke.*dq; V=max(min(V,p.Vmax),-p.Vmax);
Pmech=tau.*dq; copper=p.R.*I.^2;
Pelec=max(Pmech,0)/p.eta+copper-p.etaReg*max(-Pmech,0);
m=struct('Current',I,'Voltage',V,'MechanicalPower',Pmech, ...
 'CopperLoss',copper,'ElectricalPower',max(Pelec,0),'ThermalLoss',copper);
end
