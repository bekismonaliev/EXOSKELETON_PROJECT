function [tau,state] = Hybrid_Controller_Manager( ...
    qref,q,dqref,dq,state,dt,limits,inertia)

% Hybrid control:
% Hip joints: MPC
% Knee and ankle joints: PID

n = numel(q);

if n ~= 6
    error('Hybrid controller requires 6 joints.');
end

if isempty(state)
    state = struct();
    state.PID = [];
    state.MPC = [];
end

tau = zeros(n,1);

% Hip joints: 1 and 4 -> MPC
pMPC = struct();
pMPC.TorqueLimit = limits([1 4]);
pMPC.Inertia = max(inertia([1 4]),1e-3);
pMPC.Qpos = 80;
pMPC.Qvel = 8;
pMPC.R = 0.08;
pMPC.Horizon = 12;

[tauHip,state.MPC] = MPC_Controller( ...
    qref([1 4]), ...
    q([1 4]), ...
    dqref([1 4]), ...
    dq([1 4]), ...
    state.MPC, ...
    pMPC,dt);

tau([1 4]) = tauHip;

% Knee and ankle joints: 2,3,5,6 -> PID
pPID = struct();
pPID.TorqueLimit = limits([2 3 5 6]);
pPID.Inertia = max(inertia([2 3 5 6]),1e-3);
pPID.Kp = 35*ones(4,1);
pPID.Ki = 2*ones(4,1);
pPID.Kd = 5*ones(4,1);
pPID.Imax = 2;

[tauOther,state.PID] = PID_Controller( ...
    qref([2 3 5 6]), ...
    q([2 3 5 6]), ...
    dqref([2 3 5 6]), ...
    dq([2 3 5 6]), ...
    state.PID, ...
    pPID,dt);

tau([2 3 5 6]) = tauOther;

end