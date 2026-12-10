function C = Collision_Configuration(op, P, Mo, geomMode)
%COLLISION_CONFIGURATION  Kinematik (geometrik) çarpışma / mesafe denetimi.
%   C = Collision_Configuration('check', P, Mo, geomMode)
%   geomMode: 'corrected' (varsayılan; aktüatör yarım uzunluğu dikkate alınır) veya 'original'
%             (mevcut Human_exoskeleton_hil.m ofseti: clr + 0.012*H/1.75).
%
%   KAPSAM VE SINIRLAR (dürüst tanım):
%    - Bu bir KİNEMATİK kapsül-kapsül mesafe denetimidir; Simscape Spatial Contact Force
%      DEĞİLDİR. Temas kuvveti, normal kuvvet ve gerçek penetrasyon dinamiği hesaplanmaz.
%      Bunlar Simscape Multibody aşamasında (Aşama 2) eklenecektir.
%    - İnsan segmentleri: sabit yarıçaplı kapsül (uyluk: rThTop, baldır: maksimum baldır
%      yarıçapı) -> muhafazakardır (gerçekte uç kısımlar daha incedir).
%    - Kasıtlı yakınlık (manşet, kendi bacağındaki exo) ayrı grupta raporlanır;
%      istenmeyen çarpışma grupları: bacak-bacak, exo-karşı bacak, exo-exo.
%    - Manşetler (insanı saran halkalar) kapsül olarak modellenmemiştir.
%   Çıktı: C.groups(i): name, intended, minClear_m, tMin_s, maxPen_m, nEvents, contactTime_s;
%          C.footPen_m (taban zemin penetrasyonu), C.minDist_m, C.ok (istenmeyen çarpışma yok).
if nargin < 4 || isempty(geomMode), geomMode = 'corrected'; end
if ~strcmpi(op,'check'), error('Collision_Configuration:op','Bilinmeyen işlem: %s',op); end
Hh = P.H;  s0 = Hh/1.75;  hh = P.hipHalf;
rSh = P.rKn + (P.rAnk-P.rKn)*linspace(0,1,21) + 0.012*Hh*P.g*sin(pi*linspace(0,1,21));
rShMax = max(rSh);  rTh = P.rThTop;
rBar = 0.0065*Hh;  rHipAct = 0.03*Hh;  rKnAct = 0.026*Hh;
if strcmpi(geomMode,'original')
    offH = 0.012*s0;  offK = 0.012*s0;
else
    offH = max(0.012*s0, 0.03*Hh);   % kalça aktüatör silindiri yarım uzunluğu (0.06H/2)
    offK = max(0.012*s0, 0.0275*Hh); % diz aktüatör silindiri yarım uzunluğu (0.055H/2)
end
step = max(1,round(0.01/Mo.dt));  idx = 1:step:Mo.N;
sides = [-1 1];  legName = {'R','L'};
names = {'İnsan sağ - insan sol','Exo sağ - insan sol','Exo sol - insan sağ','Exo sağ - exo sol', ...
         'Exo - kendi bacağı (kasıtlı yakınlık)'};
intended = [false false false false true];
clr = nan(numel(idx),5);   % grup başına min boşluk
for ii = 1:numel(idx)
    k = idx(ii);
    cap = struct('p',{},'q',{},'r',{},'own',{},'kind',{});
    for leg = 1:2
        sd = sides(leg);  Lg = legName{leg};
        hip = Mo.hip(k,:);  kn = Mo.pos.(Lg).knee(k,:);  an = Mo.pos.(Lg).ank(k,:);
        yh = sd*hh;
        yEH = sd*(hh + rTh  + P.clr + offH);
        yEK = sd*(hh + rShMax + P.clr + offK);
        h3 = [hip(1) yh hip(2)];  k3 = [kn(1) yh kn(2)];  a3 = [an(1) yh an(2)];
        cap(end+1) = mk(h3,k3,rTh,leg,'h');                 %#ok<AGROW> insan uyluk
        cap(end+1) = mk(k3,a3,rShMax,leg,'h');              %#ok<AGROW> insan baldır
        eH = [hip(1) yEH hip(2)];  eK = [kn(1) yEK kn(2)];  eA = [an(1) yEK an(2)];
        cap(end+1) = mk(eH,eK,rBar,leg,'e');                %#ok<AGROW> exo uyluk kolu
        cap(end+1) = mk(eK,eA,rBar,leg,'e');                %#ok<AGROW> exo baldır kolu
        cap(end+1) = mk(eH,eH,rHipAct,leg,'e');             %#ok<AGROW> kalça aktüatörü
        cap(end+1) = mk(eK,eK,rKnAct,leg,'e');              %#ok<AGROW> diz aktüatörü
    end
    for g = 1:5, clr(ii,g) = groupMin(cap,g); end
end
C.groups = struct('name',{},'intended',{},'minClear_m',{},'tMin_s',{},'maxPen_m',{},'nEvents',{},'contactTime_s',{});
for g = 1:5
    [mn,im] = min(clr(:,g));
    pen = clr(:,g) < 0;
    C.groups(g) = struct('name',names{g},'intended',intended(g),'minClear_m',mn,'tMin_s',Mo.t(idx(im)), ...
        'maxPen_m',max(0,-mn),'nEvents',sum(diff([0; pen]) == 1),'contactTime_s',sum(pen)*step*Mo.dt);
end
% zemin: taban noktaları
pen = 0;  minC = inf;
for leg = 1:2
    Lg = legName{leg};
    for pt = {'heel','toe'}
        p = Mo.pos.(Lg).(pt{1});
        c = p(:,2) - Mo.groundZ(p(:,1));
        minC = min(minC,min(c));  pen = max(pen,max(0,-min(c)));
    end
end
C.footMinClear_m = minC;  C.footPen_m = pen;
unint = ~[C.groups.intended];
C.minDist_m = min([C.groups(unint).minClear_m]);
C.ok = all([C.groups.minClear_m] >= 0) && pen <= 0.02;
C.geomMode = geomMode;
C.note = 'Kinematik kapsül denetimi; Simscape temas kuvveti değildir.';
end

function c = mk(p,q,r,leg,kind)
c = struct('p',p,'q',q,'r',r,'own',leg,'kind',kind);
end

function m = groupMin(cap,g)
m = inf;
for i = 1:numel(cap)
    for j = i+1:numel(cap)
        a = cap(i); b = cap(j);
        switch g
            case 1, ok = a.kind=='h' && b.kind=='h' && a.own ~= b.own;
            case 2, ok = ((a.kind=='e' && a.own==1 && b.kind=='h' && b.own==2) || (b.kind=='e' && b.own==1 && a.kind=='h' && a.own==2));
            case 3, ok = ((a.kind=='e' && a.own==2 && b.kind=='h' && b.own==1) || (b.kind=='e' && b.own==2 && a.kind=='h' && a.own==1));
            case 4, ok = a.kind=='e' && b.kind=='e' && a.own ~= b.own;
            case 5, ok = a.kind ~= b.kind && a.own == b.own;
        end
        if ok
            d = segDist(a.p,a.q,b.p,b.q) - a.r - b.r;
            if d < m, m = d; end
        end
    end
end
end

function d = segDist(p1,q1,p2,q2)
% İki doğru parçası arası en kısa mesafe (Ericson, Real-Time Collision Detection).
d1 = q1 - p1;  d2 = q2 - p2;  r = p1 - p2;
a = dot(d1,d1);  e = dot(d2,d2);  f = dot(d2,r);  epsv = 1e-12;
if a <= epsv && e <= epsv
    s = 0; t = 0;
elseif a <= epsv
    s = 0; t = min(max(f/e,0),1);
else
    c = dot(d1,r);
    if e <= epsv
        t = 0; s = min(max(-c/a,0),1);
    else
        b = dot(d1,d2);  den = a*e - b*b;
        if den > epsv, s = min(max((b*f - c*e)/den,0),1); else, s = 0; end
        t = (b*s + f)/e;
        if t < 0, t = 0; s = min(max(-c/a,0),1);
        elseif t > 1, t = 1; s = min(max((b - c)/a,0),1); end
    end
end
d = norm((p1 + d1*s) - (p2 + d2*t));
end
