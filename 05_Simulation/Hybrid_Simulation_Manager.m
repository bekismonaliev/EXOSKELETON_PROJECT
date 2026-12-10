
function R = Hybrid_Simulation_Manager(D,motion,duration,assist,cfg,opts)

% Hybrid exoskeleton simulation
% Hip joints: MPC
% Knee and ankle joints: PID
% Reduced-order numerical plant, not Simscape Multibody.
% opts (isteğe bağlı, 10.12.2026): HumanModel 'none' (varsayılan) | 'offline' | 'closed_loop'.
%   Ayrıntı: Human_Torque_Model('options'). 5 argümanlı çağrılar değişmeden çalışır.

if nargin < 6, opts = struct(); end
ho = Human_Torque_Model('options',opts);
if strncmpi(char(string(motion)),'ML_',3), Motion_Library('profile',D); end   % M2: kinematik profile göre

dt = cfg.SampleTime;
t = (0:dt:duration)';
N = numel(t);
n = 6;

q = zeros(n,N);
dq = zeros(n,N);
qref = zeros(n,N);
dqref = zeros(n,N);
tau = zeros(n,N);

% Approximate joint inertia
L = [D.ThighR D.ShankR .12 D.ThighL D.ShankL .12];

m = [D.SegmentMass.Thigh D.SegmentMass.Shank D.SegmentMass.Foot ...
    D.SegmentMass.Thigh D.SegmentMass.Shank D.SegmentMass.Foot];

J = max(m.*(L.^2)/3,0.025)';
limits = cfg.TorqueLimits(:);

if strcmp(ho.HumanModel,'closed_loop')
    R = Human_Torque_Model('simulate',@Hybrid_Controller_Manager,'HYBRID', ...
        D,motion,duration,assist,cfg,J,ho);
    return
end

state = [];

for k = 1:N-1

    [qr,dqr] = Motion_Generator(t(k),motion,0);

    qref(:,k) = qr;
    dqref(:,k) = dqr;

    [tc,state] = Hybrid_Controller_Manager( ...
        qr,q(:,k),dqr,dq(:,k),state,dt,limits,J);

    tau(:,k) = assist*tc;

    grav = zeros(6,1);
    damping = 0.7*dq(:,k);

    ddq = (tau(:,k)-grav-damping)./J;

    dq(:,k+1) = dq(:,k)+dt*ddq;
    q(:,k+1) = q(:,k)+dt*dq(:,k+1);

    q(:,k+1) = min(max(q(:,k+1), ...
        deg2rad(cfg.AngleLimitsDeg(:,1))), ...
        deg2rad(cfg.AngleLimitsDeg(:,2)));   % 10.12: koda gömülü değer yerine cfg

end

[qref(:,N),dqref(:,N)] = Motion_Generator(t(N),motion,0);

tau(:,N) = tau(:,N-1);

motor = cfg.Motor;
E = Energy_Calculation(tau,dq,dt,motor);

err = qref-q;

R = struct( ...
    'Time',t, ...
    'Q',q, ...
    'DQ',dq, ...
    'QRef',qref, ...
    'DQRef',dqref, ...
    'Torque',tau, ...
    'RMSE',sqrt(mean(err.^2,2)), ...
    'MAE',mean(abs(err),2), ...
    'MaxError',max(abs(err),[],2), ...
    'Energy',E, ...
    'Motion',motion, ...
    'Controller','HYBRID', ...
    'Assist',assist, ...
    'Profile',D, ...
    'ModelType','Reduced-order hybrid numerical plant; not Simscape Multibody');

R.PeakTorque = max(abs(tau),[],2);
R.RMSTorque = sqrt(mean(tau.^2,2));

R.Stable = all(isfinite(q(:))) && ...
    all(isfinite(dq(:))) && ...
    all(isfinite(tau(:)));

R.HumanModel = ho.HumanModel;
if strcmp(ho.HumanModel,'offline')
    R = Human_Torque_Model('offline',R,J);
end

end
