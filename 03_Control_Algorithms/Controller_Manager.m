function [tau,state] = Controller_Manager(name,qref,q,dqref,dq,state,dt,limits,inertia)
n=numel(q); p=struct('TorqueLimit',limits(:),'Inertia',max(inertia(:),1e-3));
switch upper(name)
case 'PID'
 p.Kp=35*ones(n,1);p.Ki=2*ones(n,1);p.Kd=5*ones(n,1);p.Imax=2;
 [tau,state]=PID_Controller(qref,q,dqref,dq,state,p,dt);
case {'IMPEDANCE','EMPEDANS'}
 p.Stiffness=25*ones(n,1);p.Damping=3*ones(n,1);
 tau=Impedance_Controller(qref,q,dqref,dq,p);
case 'MPC'
 p.Qpos=80;p.Qvel=8;p.R=.08;p.Horizon=12;
 [tau,state]=MPC_Controller(qref,q,dqref,dq,state,p,dt);
otherwise,error('Bilinmeyen kontrolcü: %s',name);
end
end
