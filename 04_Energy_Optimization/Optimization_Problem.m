function out = Optimization_Problem(op, P, base, method, optOpt)
%OPTIMIZATION_PROBLEM  Enerji + takip hatası + güvenlik hedefli optimizasyon (gerçek simülasyonla).
%   out = Optimization_Problem('run', P, base, method, optOpt)
%   method: 'PSO' | 'GA' | 'Sweep'.  base: Simulation_Manager seçenekleri (ctrl, mode, ...).
%   Karar değişkenleri x = [alpha (0.1-1), gainScale (0.3-2.5), dScale (0.5-2)].
%   Maliyet = E/Eref + RMSE/RMSEref + 0.5*satFrac + 5*max(0,limitAşımı-1deg)
%             + 10*max(0, RMSE/RMSEref - 1.25) + (kararsızsa 1000).
%   Ref: varsayılan parametrelerle (x0=[0.3 1 1]) aynı koşuda koşulan taban değerler.
%   Aramada hızlı koşu: 1 çevrim, dt=2 ms. Önce/sonra karşılaştırması TAM koşuyla (base ayarları) yapılır.
%   Tek hedefli toplamsal maliyet bir TASARIM SEÇİMİDİR; takip hatası %25'ten fazla bozulursa ceza uygulanır.
if ~strcmpi(op,'run'), error('Optimization_Problem:op','Bilinmeyen işlem: %s',op); end
if nargin < 5, optOpt = struct(); end
lb = [0.1 0.3 0.5];  ub = [1 2.5 2];  x0 = [0.3 1 1];
fast = base;  fast.nCycles = 1;  fast.dt = 2e-3;
Mo = Motion_Generator(P,fast);  fast.motion = Mo;
R0 = Simulation_Manager(P,setx(fast,x0));
if ~R0.ok, error('Optimization_Problem:ref','Referans koşu başarısız: %s',R0.msg); end
fast.ff = cat(3,R0.ff(:,1:3),R0.ff(:,4:6));
Eref = max(R0.metrics.E_J,1e-6);  Rref = max(R0.metrics.RMSE,1e-3);
cost = @(x) costFun(x,P,fast,Eref,Rref);
t0 = tic;
switch upper(method)
    case 'PSO',   [xb,fb,hist,n] = PSO_Optimization(cost,lb,ub,optOpt);
    case 'GA',    [xb,fb,hist,n] = Genetic_Optimization(cost,lb,ub,optOpt);
    case 'SWEEP'
        ng = 5;  if isfield(optOpt,'nGrid'), ng = optOpt.nGrid; end
        [A,K] = ndgrid(linspace(lb(1),ub(1),ng),linspace(lb(2),ub(2),ng));
        c = zeros(size(A));
        for i = 1:numel(A), c(i) = cost([A(i) K(i) 1]); end
        [fb,ib] = min(c(:));  xb = [A(ib) K(ib) 1];  hist = c;  n = numel(A);
        out.grid = struct('alpha',A,'gainScale',K,'cost',c);
    otherwise, error('Optimization_Problem:method','Yöntem PSO, GA veya Sweep olmalıdır.');
end
full0 = Simulation_Manager(P,setx(withMotion(base,P),x0));
fullB = Simulation_Manager(P,setx(withMotion(base,P),xb));
out.method = method;  out.x0 = x0;  out.xBest = xb;  out.fBest = fb;  out.hist = hist;
out.nEval = n;  out.seconds = toc(t0);  out.before = full0;  out.after = fullB;
out.lb = lb;  out.ub = ub;
end

function o = setx(o,x)
o.alpha = x(1);  o.gainScale = x(2);  o.dScale = x(3);
end

function b = withMotion(b,P)
b.motion = [];  b.ff = [];
end

function c = costFun(x,P,fast,Eref,Rref)
R = Simulation_Manager(P,setx(fast,x));
if ~R.ok, c = 1e3; return; end
m = R.metrics;
c = m.E_J/Eref + m.RMSE/Rref + 0.5*m.satFrac + 5*max(0,m.limitExcDeg-1) + 10*max(0,m.RMSE/Rref-1.25);
if ~m.stable, c = c + 1e3; end
end
