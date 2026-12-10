function ID = Sagittal_Inverse_Dynamics(B, K)
%SAGITTAL_INVERSE_DYNAMICS  2B (sagittal) Newton-Euler ters dinamik, iki bacak + HAT (10.12.2026).
%
%   ID = Sagittal_Inverse_Dynamics(B, K)
%   B : OpenSim_Body_Model çıktısı
%   K : kinematik yapı (her alan 1xN veya 2xN; N örnek)
%       hip, ddhip           2xN kalça merkezi konumu ve ivmesi [x; z] (m, m/s^2)
%       bP,dbP,ddbP          pelvis açısı β (rad; CCW, x ileri z yukarı; öne eğim = -β)
%       bT,dbT,ddbT          gövde (torso) açısı β
%       R.bt,R.dbt,R.ddbt    sağ uyluk β (dikeyden ileri = +), R.bs.. baldır, R.bf.. ayak (burun yukarı = +)
%       L.(aynı)             sol bacak
%       w                    2xN destek payı [sağ; sol] (0 = salınım; temas varsa toplam 1)
%       zsole                2xN (isteğe bağlı) CoP için zemin yüksekliği (m); yoksa bilek z - B.soleZ
%       GRFin, CoPin         (isteğe bağlı) ölçülen yer tepkisi 2x2xN [Fx;Fz]x[sağ sol] ve CoP 2x2xN [x;z]x[sağ sol].
%                            Verilirse her bacak ölçülen yer tepkisiyle AŞAĞIDAN YUKARI çözülür (klasik ID);
%                            w kullanılmaz. Doğrulama içindir.
%   Çıkış:
%     tau   6xN  [Hip_R Knee_R Ankle_R Hip_L Knee_L Ankle_L], N·m, POZİTİF = eklem açısını artıran yön
%           (kalça +fleksiyon, diz +fleksiyon, bilek +dorsifleksiyon; proje ve OpenSim_Reference_Loader ile aynı)
%     GRF   2x2xN [Fx; Fz] x [sağ sol];  CoPx 2xN (m, dünya x);  CoPrel 2xN (bilek x'e göre)
%   Yöntem: salınımdaki bacak ayaktan yukarı (yer tepkisi 0), HAT'ın gerektirdiği kalça yükü
%   (kuvvet + moment) destekteki bacaklara w oranında paylaştırılır ve bacak yukarıdan aşağı çözülür.
%   Yer tepkisi ve CoP sonuçtur (girdi değildir) -> fiziksel tutarlılık kontrolü için kullanılır.
%   Serbest moment ve 3B etkiler yok sayılır.

g = [0; -9.81];
N = size(K.hip,2);
cr = @(r,F) r(1,:).*F(2,:) - r(2,:).*F(1,:);            % 2B çapraz çarpım (CCW +)
Rot = @(b,v) [cos(b).*v(1,:) - sin(b).*v(2,:); sin(b).*v(1,:) + cos(b).*v(2,:)];
perp = @(r) [-r(2,:); r(1,:)];
acc = @(aP,r,db,ddb) aP + ddb.*perp(r) - (db.^2).*r;    % rijit cisimde nokta ivmesi
rep = @(v) repmat(v(:),1,N);

% --- HAT: pelvis + gövde, kalça merkezi O etrafında ---
aO = K.ddhip;
rPc = Rot(K.bP, rep(B.pelvis.c));
aPc = acc(aO, rPc, K.dbP, K.ddbP);
rBk = Rot(K.bP, rep(B.backRel));
aBk = acc(aO, rBk, K.dbP, K.ddbP);
rTl = Rot(K.bT, rep(B.torso.c));
rTc = rBk + rTl;
aTc = acc(aBk, rTl, K.dbT, K.ddbT);
FP = B.pelvis.m*(aPc - g);  FT = B.torso.m*(aTc - g);
FH = FP + FT;                                              % bacakların HAT'a toplam kuvveti
MH = B.pelvis.I*K.ddbP + cr(rPc,FP) + B.torso.I*K.ddbT + cr(rTc,FT);   % ... ve O etrafında momenti

% --- Bacak kinematiği ---
sides = {'R','L'};
L = struct();
for s = 1:2
    Q = K.(sides{s});
    lg = struct();
    lg.rTc = Rot(Q.bt, rep(B.thigh.c));   lg.rK = Rot(Q.bt, rep([0;-B.Lt]));
    lg.aTc = acc(aO, lg.rTc, Q.dbt, Q.ddbt);  lg.aK = acc(aO, lg.rK, Q.dbt, Q.ddbt);
    lg.rSc = Rot(Q.bs, rep(B.shank.c));   lg.rA = Rot(Q.bs, rep([0;-B.Ls]));
    lg.aSc = acc(lg.aK, lg.rSc, Q.dbs, Q.ddbs);  lg.aA = acc(lg.aK, lg.rA, Q.dbs, Q.ddbs);
    lg.rFc = Rot(Q.bf, rep(B.foot.c));
    lg.aFc = acc(lg.aA, lg.rFc, Q.dbf, Q.ddbf);
    lg.pK = K.hip + lg.rK;  lg.pA = lg.pK + lg.rA;  lg.pFc = lg.pA + lg.rFc;
    lg.Q = Q;
    L.(sides{s}) = lg;
end

% --- Ölçülen yer tepkisiyle klasik aşağıdan yukarı ID (doğrulama modu) ---
if isfield(K,'GRFin')
    tau = zeros(6,N);
    for s = 1:2
        lg = L.(sides{s});  Q = lg.Q;
        Fg = reshape(K.GRFin(:,s,:),2,N);  pc = reshape(K.CoPin(:,s,:),2,N);
        rc = pc - lg.pFc;  rA = -lg.rFc;
        Fa = B.foot.m*(lg.aFc - g) - Fg;                   % bilekten ayağa
        Ma = B.foot.I*Q.ddbf - cr(rA,Fa) - cr(rc,Fg);
        Fd = -Fa;  Md = -Ma;                               % baldıra distal yük
        rp = -lg.rSc;  rd = lg.rA - lg.rSc;
        Fp = B.shank.m*(lg.aSc - g) - Fd;
        Mp = B.shank.I*Q.ddbs - Md - cr(rp,Fp) - cr(rd,Fd);
        Fd = -Fp;  Mdk = -Mp;                              % uyluğa distal yük
        rp = -lg.rTc;  rd = lg.rK - lg.rTc;
        Fh = B.thigh.m*(lg.aTc - g) - Fd;
        Mh = B.thigh.I*Q.ddbt - Mdk - cr(rp,Fh) - cr(rd,Fd);
        j = (s-1)*3;
        tau(j+1,:) = Mh;  tau(j+2,:) = Mdk;  tau(j+3,:) = Ma;
    end
    ID = struct('tau',tau,'GRF',K.GRFin,'CoPx',reshape(K.CoPin(1,:,:),2,N),'Mode','bottom-up (ölçülen GRF)');
    return
end

% --- Salınımdaki bacak: aşağıdan yukarı (yer tepkisi yok) ---
w = K.w;  stance = w > 0;
Fhip = zeros(2,N,2);  Mhip = zeros(N,2);                  % HAT'tan uyluğa (kalçada)
for s = 1:2
    lg = L.(sides{s});  Q = lg.Q;
    [Fh,Mh] = bottomUp(B, lg, Q, g, cr);
    Fhip(:,:,s) = Fh;  Mhip(:,s) = Mh';
end
% --- Destekteki bacaklar: HAT gereksinimini paylaştır ---
Frem = FH;  Mrem = MH;
for s = 1:2
    sw = ~stance(s,:);
    Frem(:,sw) = Frem(:,sw) + Fhip(:,sw,s);                % salınım bacağının HAT'a kuvveti = -Fhip
    Mrem(sw)   = Mrem(sw)   + Mhip(sw,s)';
end
wsum = sum(w.*stance,1);  wsum(wsum == 0) = 1;
for s = 1:2
    st = stance(s,:);
    ws = w(s,:)./wsum;
    Fhip(:,st,s) = -ws(st).*Frem(:,st);
    Mhip(st,s)   = (-ws(st).*Mrem(st))';
end

% --- Her bacakta yukarıdan aşağı: eklem momentleri, yer tepkisi, CoP ---
tau = zeros(6,N);  GRF = zeros(2,2,N);  CoPx = nan(2,N);  CoPrel = nan(2,N);
for s = 1:2
    lg = L.(sides{s});  Q = lg.Q;
    Fp = Fhip(:,:,s);  Mp = Mhip(:,s)';
    % uyluk
    rp = -lg.rTc;  rd = lg.rK - lg.rTc;
    Fd = B.thigh.m*(lg.aTc - g) - Fp;
    Md = B.thigh.I*Q.ddbt - Mp - cr(rp,Fp) - cr(rd,Fd);
    tauHip = Mp;  tauKnee = Md;                            % diz: baldıra etki -Md (CCW) -> fleksiyon +Md
    % baldır
    Fp2 = -Fd;  Mp2 = -Md;
    rp = -lg.rSc;  rd = lg.rA - lg.rSc;
    Fd2 = B.shank.m*(lg.aSc - g) - Fp2;
    Md2 = B.shank.I*Q.ddbs - Mp2 - cr(rp,Fp2) - cr(rd,Fd2);
    % ayak
    Fa = -Fd2;  Ma = -Md2;                                 % bilekten ayağa
    tauAnk = Ma;
    rA = -lg.rFc;
    Fg = B.foot.m*(lg.aFc - g) - Fa;                       % yer tepkisi (salınımda ~0 olmalı)
    Mc = B.foot.I*Q.ddbf - Ma - cr(rA,Fa);                 % yer tepkisinin ayak kütle merkezi etrafında momenti
    if isfield(K,'zsole')
        zs = K.zsole(s,:);
    elseif isfield(K,'soleDepth')
        zs = lg.pA(2,:) - K.soleDepth;                     % bilek yüksekliği (taban -> bilek)
    else
        zs = lg.pA(2,:) - B.soleZ;
    end
    ok = Fg(2,:) > 20;                                     % anlamlı temas
    xc = lg.pFc(1,:) + (Mc + (zs - lg.pFc(2,:)).*Fg(1,:))./Fg(2,:);
    CoPx(s,ok) = xc(ok);  CoPrel(s,ok) = xc(ok) - lg.pA(1,ok);
    GRF(:,s,:) = reshape(Fg,2,1,N);
    j = (s-1)*3;
    tau(j+1,:) = tauHip;  tau(j+2,:) = tauKnee;  tau(j+3,:) = tauAnk;
end
ID = struct('tau',tau,'GRF',GRF,'CoPx',CoPx,'CoPrel',CoPrel,'FH',FH,'MH',MH, ...
    'JointNames',{{'Hip_R','Knee_R','Ankle_R','Hip_L','Knee_L','Ankle_L'}}, ...
    'Note','2B sagittal Newton-Euler; pozitif = eklem açısını artıran moment; serbest moment yok.');
end

function [Fh,Mh] = bottomUp(B, lg, Q, g, cr)
% Yer tepkisi sıfır kabulüyle ayaktan kalçaya; kalçada HAT'tan uyluğa yük.
Ff = B.foot.m*(lg.aFc - g);                                % bilekten ayağa kuvvet
Mf = B.foot.I*Q.ddbf - cr(-lg.rFc, Ff);                    % bilekten ayağa moment
% baldır: distal yük (ayaktan) = -Ff, -Mf
Fd = -Ff;  Md = -Mf;
rp = -lg.rSc;  rd = lg.rA - lg.rSc;
Fp = B.shank.m*(lg.aSc - g) - Fd;
Mp = B.shank.I*Q.ddbs - Md - cr(rp,Fp) - cr(rd,Fd);
% uyluk: distal yük (baldırdan) = -Fp, -Mp
Fd = -Fp;  Md = -Mp;
rp = -lg.rTc;  rd = lg.rK - lg.rTc;
Fh = B.thigh.m*(lg.aTc - g) - Fd;
Mh = B.thigh.I*Q.ddbt - Md - cr(rp,Fh) - cr(rd,Fd);
end
