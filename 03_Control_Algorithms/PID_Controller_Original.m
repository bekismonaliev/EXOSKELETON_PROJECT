function [tau,state] = PID_Controller(qref,q,dqref,dq,state,par,dt)
% Vector PID with integral clamping and torque saturation.
if isempty(state),state=struct('I',zeros(size(q)),'ePrev',zeros(size(q)));end
e=qref-q; state.I=state.I+e*dt;
state.I=max(min(state.I,par.Imax),-par.Imax);
de=(e-state.ePrev)/dt; state.ePrev=e;
tau=par.Kp.*e+par.Ki.*state.I+par.Kd.*(dqref-dq);
tau=max(min(tau,par.TorqueLimit),-par.TorqueLimit);
end
