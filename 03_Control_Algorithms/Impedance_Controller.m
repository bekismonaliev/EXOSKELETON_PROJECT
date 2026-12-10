function tau = Impedance_Controller(qref,q,dqref,dq,par)
% Virtual spring-damper assistance; gains have Nm/rad and Nms/rad units.
tau=par.Stiffness.*(qref-q)+par.Damping.*(dqref-dq);
tau=max(min(tau,par.TorqueLimit),-par.TorqueLimit);
end
