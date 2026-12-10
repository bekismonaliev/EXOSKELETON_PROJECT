function [tau,state] = MPC_Controller(qref,q,dqref,dq,state,par,dt)
% Receding-horizon linear quadratic predictive controller.
% Solves a finite-horizon quadratic program by unconstrained Riccati recursion,
% then applies torque saturation. No MPC Toolbox dependency.
n=numel(q); A=[eye(n),dt*eye(n);zeros(n),eye(n)];
B=[.5*dt^2*diag(1./par.Inertia);dt*diag(1./par.Inertia)];
Q=blkdiag(par.Qpos*eye(n),par.Qvel*eye(n)); R=par.R*eye(n);
P=Q; H=par.Horizon;
for k=1:H
 S=R+B'*P*B; K=S\(B'*P*A);
 P=Q+A'*P*(A-B*K);
end
x=[q-qref;dq-dqref]; u=-K*x;
tau=max(min(u,par.TorqueLimit),-par.TorqueLimit);
state=struct('Horizon',H);
end
