
function [tau,state] = PID_Controller(qref,q,dqref,dq,state,par,dt)
% PID controller with filtered derivative and conditional anti-windup.

n = numel(q);

% Initialize controller state
if isempty(state)
    state = struct();
    state.I = zeros(n,1);
    state.Df = zeros(n,1);
end

% Ensure column vectors
qref = qref(:);
q = q(:);
dqref = dqref(:);
dq = dq(:);

e = qref-q;
ev = dqref-dq;

% Integral candidate
I_candidate = state.I + e*dt;
I_candidate = max(min(I_candidate,par.Imax),-par.Imax);

% Derivative filtering
alpha = 0.8;
D_raw = ev;
state.Df = alpha*state.Df + (1-alpha)*D_raw;

% Unsaturated torque
tau_raw = par.Kp.*e + par.Ki.*I_candidate + par.Kd.*state.Df;

% Torque saturation
tau = max(min(tau_raw,par.TorqueLimit),-par.TorqueLimit);

% Conditional anti-windup
saturatedHigh = tau_raw > par.TorqueLimit;
saturatedLow = tau_raw < -par.TorqueLimit;

integrateAllowed = ~( ...
    (saturatedHigh & e > 0) | ...
    (saturatedLow & e < 0));

state.I(integrateAllowed) = I_candidate(integrateAllowed);

end
