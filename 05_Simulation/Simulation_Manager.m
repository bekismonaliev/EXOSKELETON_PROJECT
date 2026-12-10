function R=Simulation_Manager(D,motion,controller,duration,assist,cfg,opts)
% Deterministic 6-DOF virtual plant; not a full human-exoskeleton contact model.
% opts (isteğe bağlı, 10.12.2026): HumanModel 'none' (varsayılan, eski davranış) | 'offline' | 'closed_loop'.
%   Ayrıntı: Human_Torque_Model('options'). 6 argümanlı çağrılar değişmeden çalışır.
if nargin<7, opts=struct(); end
ho=Human_Torque_Model('options',opts);
if strncmpi(char(string(motion)),'ML_',3), Motion_Library('profile',D); end   % M2: kinematik profile göre
dt=cfg.SampleTime;t=(0:dt:duration)';N=numel(t);n=6;
q=zeros(n,N);dq=zeros(n,N);qref=zeros(n,N);dqref=zeros(n,N);tau=zeros(n,N);
q(:,1)=0;state=[];
% Approximate joint inertia from segment masses and lengths (kg m^2).
L=[D.ThighR D.ShankR .12 D.ThighL D.ShankL .12];
m=[D.SegmentMass.Thigh D.SegmentMass.Shank D.SegmentMass.Foot ...
   D.SegmentMass.Thigh D.SegmentMass.Shank D.SegmentMass.Foot];
J=max(m.*(L.^2)/3,0.025)';
limits=cfg.TorqueLimits(:);
qlo=deg2rad(cfg.AngleLimitsDeg(:,1)); qhi=deg2rad(cfg.AngleLimitsDeg(:,2));   % 10.12: koda gömülü değer yerine cfg
if strcmp(ho.HumanModel,'closed_loop')
 cf=@(qr,qq,dqr,dqq,st,h,lim,In) Controller_Manager(controller,qr,qq,dqr,dqq,st,h,lim,In);
 R=Human_Torque_Model('simulate',cf,upper(char(controller)),D,motion,duration,assist,cfg,J,ho);
 return
end
for k=1:N-1
 [qr,dqr]=Motion_Generator(t(k),motion,0);
 qref(:,k)=qr;dqref(:,k)=dqr;
 [tc,state]=Controller_Manager(controller,qr,q(:,k),dqr,dq(:,k),state,dt,limits,J);
 % Assist fraction scales exoskeleton torque; passive human+exo joint dynamics.
 tau(:,k)=assist*tc;
 grav=[0;0;0;0;0;0]; damping=0.7*dq(:,k);
 ddq=(tau(:,k)-grav-damping)./J;
 dq(:,k+1)=dq(:,k)+dt*ddq;
 q(:,k+1)=q(:,k)+dt*dq(:,k+1);
 % Numerical safety bounds
 q(:,k+1)=min(max(q(:,k+1),qlo),qhi);
end
[qref(:,N),dqref(:,N)]=Motion_Generator(t(N),motion,0);
tau(:,N)=tau(:,N-1);
motor=cfg.Motor; E=Energy_Calculation(tau,dq,dt,motor);
err=qref-q;
R=struct('Time',t,'Q',q,'DQ',dq,'QRef',qref,'DQRef',dqref,'Torque',tau, ...
 'RMSE',sqrt(mean(err.^2,2)),'MAE',mean(abs(err),2),'MaxError',max(abs(err),[],2), ...
 'Energy',E,'Motion',motion,'Controller',controller,'Assist',assist, ...
 'Profile',D,'ModelType','Reduced-order numerical joint plant; not Simscape Multibody');
R.PeakTorque=max(abs(tau),[],2);R.RMSTorque=sqrt(mean(tau.^2,2));
R.Stable=all(isfinite(q(:)))&&all(isfinite(dq(:)))&&all(isfinite(tau(:)));
R.HumanModel=ho.HumanModel;
if strcmp(ho.HumanModel,'offline'), R=Human_Torque_Model('offline',R,J); end
end
