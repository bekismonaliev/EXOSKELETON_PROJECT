function E = Energy_Calculation(tau,dq,dt,motor)
m=Motor_Model(tau,dq,motor);
P=sum(m.ElectricalPower,1);
E=struct('TimePower',P,'EnergyJ',sum(P)*dt,'EnergyWh',sum(P)*dt/3600, ...
 'PeakPowerW',max(P),'MeanPowerW',mean(P),'Motor',m);
end
