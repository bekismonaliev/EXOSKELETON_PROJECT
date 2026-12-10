function varargout = Leg_Dynamics(op, varargin)
%LEG_DYNAMICS  Tek bacak (uyluk-baldır-ayak) sagittal düzlem dinamiği, 3 serbestlik dereceli.
%
%   Lp  = Leg_Dynamics('params', P, leg, withExo, massScale, inertiaScale)
%   tau = Leg_Dynamics('inverse', Lp, q, qd, qdd, ab, F, s)
%   [qdd,Mq] = Leg_Dynamics('forward', Lp, q, qd, tau, ab, F, s)
%
%   q,qd,qdd,tau : 3x1 [kalça; diz; ayak bileği] (rad, rad/s, rad/s^2, N·m)
%   ab : 2x1 kalça (taban) ivmesi [ax; az] (m/s^2)      F : 2x1 yer tepki kuvveti [Fx; Fz] (N)
%   s  : basınç merkezinin bilekten ayak ekseni boyunca konumu (m)
%
%   MODEL: Kalça noktası verilen (kinematik) bir tabana bağlıdır. Segment kütle
%   merkezleri, mutlak açılar phi = T*q üzerinden yazılır:
%       phi1 = q1,  phi2 = q1-q2,  phi3 = q1-q2+q3.
%   Lagrange/Newton-Euler: Mq(q) qdd + b(q,qd) = tau.  Eklem koordinatlarındaki tork
%   işareti q ile aynıdır (kalça +fleksiyon, diz +fleksiyon, bilek +dorsifleksiyon).
%   Yer tepkisi (Fx,Fz) verilen bir DIŞ yük olarak alınır (temas dinamiği değildir).
%   Python prototipinde ID/FD tutarlılığı 1e-14 mertebesinde doğrulanmıştır.
switch lower(op)
    case 'params',  varargout{1} = makeParams(varargin{:});
    case 'inverse', varargout{1} = invDyn(varargin{:});
    case 'forward', [varargout{1}, varargout{2}] = fwdDyn(varargin{:});
    otherwise, error('Leg_Dynamics:op','Bilinmeyen işlem: %s',op);
end
end

function Lp = makeParams(P, leg, withExo, massScale, inertiaScale)
if nargin < 3, withExo = true; end
if nargin < 4, massScale = 1; end
if nargin < 5, inertiaScale = 1; end
L1 = P.leg(leg).L1;  L2 = P.leg(leg).L2;  Lf = P.leg(leg).Lft;
m = P.seg.m;
if withExo, m = m + P.exo.m; end
m = m*massScale;
rg = [P.seg.rog(1)*L1, P.seg.rog(2)*L2, P.seg.rog(3)*Lf];
Lp.m = m;  Lp.I = m.*rg.^2*inertiaScale;
Lp.L1 = L1; Lp.L2 = L2; Lp.c1 = P.seg.com(1); Lp.c2 = P.seg.com(2);
Lp.cfx = 0.25*Lf;  Lp.cfn = 0.5*P.hAnk;  Lp.off = P.footOff;
end

function T = Tmat()
T = [1 0 0; 1 -1 0; 1 -1 1];
end

function K = kin(Lp, q)
ph = Tmat()*q(:);
u1 = [sin(ph(1)); -cos(ph(1))];  u2 = [sin(ph(2)); -cos(ph(2))];
f  = [cos(ph(3)); sin(ph(3))];   n  = [sin(ph(3)); -cos(ph(3))];
d1 = [cos(ph(1)); sin(ph(1))];   d2 = [cos(ph(2)); sin(ph(2))];
df = [-sin(ph(3)); cos(ph(3))];  dn = [cos(ph(3)); sin(ph(3))];
z = [0; 0];
J = zeros(2,3,3);  Hh = zeros(2,3,3);
J(:,:,1)  = [Lp.c1*Lp.L1*d1, z, z];
Hh(:,:,1) = [-Lp.c1*Lp.L1*u1, z, z];
J(:,:,2)  = [Lp.L1*d1, Lp.c2*Lp.L2*d2, z];
Hh(:,:,2) = [-Lp.L1*u1, -Lp.c2*Lp.L2*u2, z];
J(:,:,3)  = [Lp.L1*d1, Lp.L2*d2, Lp.cfx*df + Lp.cfn*dn];
Hh(:,:,3) = [-Lp.L1*u1, -Lp.L2*u2, -(Lp.cfx*f + Lp.cfn*n)];
K.J = J;  K.H = Hh;  K.d1 = d1;  K.d2 = d2;  K.df = df;  K.dn = dn;
end

function tau = invDyn(Lp, q, qd, qdd, ab, F, s)
T = Tmat();  K = kin(Lp,q);
phd = T*qd(:);  phdd = T*qdd(:);  ab = ab(:);
tp = zeros(3,1);
for i = 1:3
    a = ab + K.J(:,:,i)*phdd + K.H(:,:,i)*(phd.^2);
    tp = tp + Lp.m(i)*K.J(:,:,i)'*(a + [0; 9.81]);
    tp(i) = tp(i) + Lp.I(i)*phdd(i);
end
Jc = [Lp.L1*K.d1, Lp.L2*K.d2, s*K.df + Lp.off*K.dn];
tp = tp - Jc'*F(:);
tau = T'*tp;
end

function [qdd, Mq] = fwdDyn(Lp, q, qd, tau, ab, F, s)
T = Tmat();  K = kin(Lp,q);
Mphi = diag(Lp.I);
for i = 1:3, Mphi = Mphi + Lp.m(i)*K.J(:,:,i)'*K.J(:,:,i); end
Mq = T'*Mphi*T;
b = invDyn(Lp,q,qd,zeros(3,1),ab,F,s);
qdd = Mq\(tau(:) - b);
end
