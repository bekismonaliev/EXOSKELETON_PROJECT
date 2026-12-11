function mdl = build_exo_bilateral(mode, D, opts)
%BUILD_EXO_BILATERAL  Simscape Multibody bilateral alt ekstremite modelini BETİKLE kurar (M3, 10.12.2026).
%
%   mdl = build_exo_bilateral('forward', D)   eklemler tork girişli (tauIn), q/w çıkışı (qOut, wOut)
%   mdl = build_exo_bilateral('inverse', D)   eklemler hareket girişli (qIn), tork çıkışı (tauOut)
%   mdl = build_exo_bilateral('closed', D)    kapalı çevrim (M3 adım 2, 10.12.2026): Exo_Bilateral_M3_CL
%     eklem torku = tau_exo + tau_h - d - c*dq   (Human_Torque_Model closed_loop ile aynı yapı)
%       tau_exo : MATLAB Function bloğu 'Controller' (ZOH, clTc periyodu) -> Simscape_Controller_Step (extrinsic;
%                 Controller_Manager / Hybrid_Controller_Manager kodunun AYNISI)
%       tau_h   = clFF*tau_bio - clKh.*(q - q_ref) - clDh.*(dq - dq_ref)   (sürekli, Simulink blokları)
%       d       = refIn'deki yük (Simscape_Simulation_Manager hesaplar), c = clC
%     Girdi: refIn [t, q_ref(6), dq_ref(6), tau_bio(6), d(6)]; değişkenler clKh clDh clFF clC clTc clq0 cldq0 clLim
%     (base workspace). Açı limitleri yumuşak mekanik durdurucu (clLim, deg, PROJE işareti; varsayımsal rijitlik).
%     Çıkış: qOut, wOut, teOut.
%   opts.ExoMass (varsayılan false): dış iskelet segment kütleleri (Exo_Parameters, VARSAYIMSAL) ve görselleri.
%     Kapalı çevrimde true kullanılır; ters dinamik (tau_serbest) modeli kütlesiz kurulur ki d yükü dış
%     iskeletin ağırlığını iptal etmesin. İnsan görselleri yarı saydamdır (opaklık 0.35).
%   opts.HumanMesh (varsayılan true): insan görseli MakeHuman mesh'inden segment STL'leri (Human_Mesh_STL,
%     File Solid, 1 mg nokta kütle, opak). Kütle/atalet DEĞİŞMEZ. Dış iskelet çubuk/manşet/kemer yerleri
%     mesh'e göre (manşet = deri zarfı + 4 mm). Üretilemezse eski yuvarlak segmentler (10.12.2026).
%   opts.Save (varsayılan true): 02_Exoskeleton_Model\<mdl>.slx olarak YENİ adla kaydeder.
%     Var olan eski .slx dosyalarına dokunmaz; aynı adlı dosya varsa _backup\<tarih>\02_Exoskeleton_Model'e
%     kopyalandıktan sonra yenisi yazılır.
%
%   Yapı (sagittal düzlem; x ileri, y yukarı, z sağa = OpenSim çerçevesi; yerçekimi -y):
%     World -> Prismatic X -> Prismatic Y -> Revolute Z (pelvis eğimi β_p)  [kinematik sürülür: pelvisIn]
%     Pelvis çerçevesi = kalça merkezi. Sağ/sol kalça z = ±yarı kalça genişliği (OpenSim hip_r z ölçekli).
%     Her bacak: Kalça (Rev Z) -> Uyluk -> Diz (Rev Z) -> Baldır -> Bilek (Rev Z) -> Ayak.
%   Kütle/atalet: OpenSim_Body_Model(D) (gait2354 subject01, profile ölçekli). Dış iskelet segment kütleleri
%   HENÜZ EKLENMEDİ (bilinmiyor; sonraki adım). HAT (pelvis+gövde) pelvis çerçevesinde, kinematik sürülür.
%   İşaret: Simscape eklem açısı = takipçinin tabana göre z etrafında dönüşü.
%     kalça_sim = kalça fleksiyonu, diz_sim = -diz fleksiyonu, bilek_sim = dorsifleksiyon.
%     Diz işareti model içindeki Gain(-1) bloklarıyla dönüştürülür; giriş/çıkışlar PROJE işaretindedir.
%   Girdiler (workspace, [t, ...] matris; hareket girişlerinde türevler DOĞRUDAN verilir, filtre yok):
%     pelvisIn [t, x y tilt, dx dy dtilt, ddx ddy ddtilt]   (m, rad; tilt = β_p, CCW +)
%     forward: tauIn [t, 6 tork N·m]
%     inverse: qIn   [t, q(6), dq(6), ddq(6)]               (rad, rad/s, rad/s^2; PROJE işareti)
%   Sıra [Hip_R Knee_R Ankle_R Hip_L Knee_L Ankle_L].

if nargin < 1 || isempty(mode), mode = 'forward'; end
if nargin < 2 || isempty(D), D = Human_Parameters(1.75,75); end
if nargin < 3, opts = struct(); end
if ~isfield(opts,'Save'), opts.Save = true; end
if ~isfield(opts,'ExoMass'), opts.ExoMass = false; end
if ~isfield(opts,'HumanMesh'), opts.HumanMesh = true; end
mode = lower(mode);
assert(any(strcmp(mode,{'forward','inverse','closed'})), 'mode: forward | inverse | closed');
mdl = 'Exo_Bilateral_M3';  if strcmp(mode,'inverse'), mdl = 'Exo_Bilateral_M3_ID'; end
if strcmp(mode,'closed'), mdl = 'Exo_Bilateral_M3_CL'; end
isFwd = ~strcmp(mode,'inverse');                % forward ve closed: tork girişli eklemler
B = OpenSim_Body_Model(D);
hz = 0.0855522*B.LengthScale;                 % OpenSim subject01 hip_r z ofseti (m), ölçekli
X = Exo_Parameters(B);  hOp = 0.35;           % dış iskelet (varsayımsal); insan görsel opaklığı
HM = [];  hOpM = 1;                           % MakeHuman mesh STL'leri (Karar 10.12.2026: opak, dış iskelet deri dışında)
if opts.HumanMesh
    try
        HM = Human_Mesh_STL(D);
    catch err
        warning('build_exo_bilateral:mesh','İnsan mesh STL''leri üretilemedi, basit görsel: %s', err.message);
    end
end

if bdIsLoaded(mdl), close_system(mdl,0); end
new_system(mdl);  load_system('sm_lib');  load_system('nesl_utility');
set_param(mdl,'SolverName','ode23t','StopTime','4','RelTol','1e-5','MaxStep','1e-3');

% ---- Ortak bloklar ----
blk(mdl,'World','sm_lib/Frames and Transforms/World Frame',[30 300]);
blk(mdl,'Mech','sm_lib/Utilities/Mechanism Configuration',[30 400],'UniformGravity','Constant','GravityVector','[0 -9.81 0]');
blk(mdl,'Solver','nesl_utility/Solver Configuration',[30 480]);
con(mdl,'Mech','RConn',1,'World','RConn',1);
con(mdl,'Solver','RConn',1,'World','RConn',1);

% ---- Pelvis sürücüsü: Prismatic X, Prismatic Y, Revolute Z (kinematik) ----
blk(mdl,'RT_X_in','sm_lib/Frames and Transforms/Rigid Transform',[150 300],'RotationMethod','StandardAxis','RotationStandardAxis','+Y','RotationAngle','90','TranslationMethod','None');
blk(mdl,'Pelvis_X','sm_lib/Joints/Prismatic Joint',[250 300],'MotionActuationMode','InputMotion','TorqueActuationMode','ComputedTorque');
blk(mdl,'RT_X_out','sm_lib/Frames and Transforms/Rigid Transform',[350 300],'RotationMethod','StandardAxis','RotationStandardAxis','+Y','RotationAngle','-90','TranslationMethod','None');
blk(mdl,'RT_Y_in','sm_lib/Frames and Transforms/Rigid Transform',[450 300],'RotationMethod','StandardAxis','RotationStandardAxis','+X','RotationAngle','-90','TranslationMethod','None');
blk(mdl,'Pelvis_Y','sm_lib/Joints/Prismatic Joint',[550 300],'MotionActuationMode','InputMotion','TorqueActuationMode','ComputedTorque');
blk(mdl,'RT_Y_out','sm_lib/Frames and Transforms/Rigid Transform',[650 300],'RotationMethod','StandardAxis','RotationStandardAxis','+X','RotationAngle','90','TranslationMethod','None');
blk(mdl,'Pelvis_Tilt','sm_lib/Joints/Revolute Joint',[750 300],'MotionActuationMode','InputMotion','TorqueActuationMode','ComputedTorque');
con(mdl,'World','RConn',1,'RT_X_in','LConn',1);
con(mdl,'RT_X_in','RConn',1,'Pelvis_X','LConn',1);
con(mdl,'Pelvis_X','RConn',1,'RT_X_out','LConn',1);
con(mdl,'RT_X_out','RConn',1,'RT_Y_in','LConn',1);
con(mdl,'RT_Y_in','RConn',1,'Pelvis_Y','LConn',1);
con(mdl,'Pelvis_Y','RConn',1,'RT_Y_out','LConn',1);
con(mdl,'RT_Y_out','RConn',1,'Pelvis_Tilt','LConn',1);
% HAT (pelvis + gövde, dik duruş) - görsel ve kütle; kinematik sürüldüğü için bacak dinamiğini etkilemez
hatM = B.pelvis.m + B.torso.m;
hatC = (B.pelvis.m*B.pelvis.c + B.torso.m*(B.backRel(:) + B.torso.c))/hatM;
inertia(mdl,'HAT',[860 200],hatM,[hatC(1) hatC(2) 0],B.pelvis.I + B.torso.I);
conF(mdl,'Pelvis_Tilt','RConn',1,'HAT');
% Görsel (Karar 10.12.2026; yalnız görünüm, kütleler Inertia bloklarında): insan yarı saydam, yuvarlak hatlı
sc = D.Height/1.75;  br = B.backRel(:)';  P0 = {'Pelvis_Tilt','RConn',1};
skin = [0.94 0.78 0.66];  shirt = [0.55 0.66 0.82];  pants = [0.32 0.37 0.52];  shoe = [0.14 0.14 0.17];
if ~isempty(HM)
    meshSolids(mdl,P0,HM,'HAT',[860 120],hOpM);
else
vshape(mdl,P0,'HAT_pelvis',[860 120],'ell',[0.11 0.10 hz+0.07]*1,[-0.01 0.05 0],false,pants,hOp);
vshape(mdl,P0,'HAT_torso',[860 160],'cyl',[0.14*sc 0.50*sc],[br(1) br(2)+0.25*sc 0],true,shirt,hOp);
vshape(mdl,P0,'HAT_head',[860 200],'sph',0.11*sc,[br(1) br(2)+0.63*sc 0],false,skin,hOp);
for zz = [-1 1]
    vshape(mdl,P0,sprintf('HAT_arm%d',zz+2),[860 240+20*zz],'cyl',[0.04*sc 0.55*sc], ...
        [br(1) br(2)+(0.47-0.275)*sc zz*0.19*sc],true,shirt,hOp);
end
end
if opts.ExoMass                                % dış iskelet pelvis çerçevesi (kinematik sürülür)
    inertia(mdl,'Exo_Pelvis',[860 20],X.pelvis.m,[X.pelvis.c 0],X.pelvis.I);
    conF(mdl,'Pelvis_Tilt','RConn',1,'Exo_Pelvis');
    if ~isempty(HM)                            % kemer: bel kesiti (tişört dahil) + 6 mm halka; kutu kemere bağlı
        vshape(mdl,P0,'Exo_Pelvis_belt',[1060 20],'file',HM.exo.beltFile,[0 0 0],false,X.Color,1);
        vshape(mdl,P0,'Exo_Pelvis_box',[1060 60],'brick',HM.exo.box.dims,HM.exo.box.center,false,[0.20 0.25 0.35],1);
        for k = 1:2                            % kemer yanından kalça motoruna plaka
            vshape(mdl,P0,sprintf('Exo_Pelvis_link%d',k),[1060 60+40*k],'brick',HM.exo.link(k).dims,HM.exo.link(k).center,false,X.Color,1);
        end
    else
        wy = hz + X.LateralOffset;             % kemer (bel) + sırt kutusu (batarya/elektronik)
        vshape(mdl,P0,'Exo_Pelvis_belt',[1060 20],'brick',[0.05 0.08 2*wy],[-0.125 0.06 0],false,X.Color,1);
        vshape(mdl,P0,'Exo_Pelvis_box',[1060 60],'brick',[0.07 0.16 0.24],[-0.185 0.08 0],false,[0.20 0.25 0.35],1);
    end
end
% Pelvis girişleri
blk(mdl,'pelvisIn','simulink/Sources/From Workspace',[150 560],'VariableName','pelvisIn','Interpolate','on','OutputAfterFinalValue','Holding final value');
blk(mdl,'pelvisDemux','simulink/Signal Routing/Demux',[250 560],'Outputs','9');
add_line(mdl,'pelvisIn/1','pelvisDemux/1');
pn = {'SPS_px','SPS_py','SPS_pt'};  pu = {'m','m','rad'};
for c = 1:3
    spsD(mdl,pn{c},[350 470+50*c],pu{c});                 % konum, hız, ivme doğrudan (filtre yok)
    for d = 0:2, add_line(mdl,sprintf('pelvisDemux/%d',c+3*d),sprintf('%s/%d',pn{c},d+1)); end
end
con(mdl,'SPS_px','RConn',1,'Pelvis_X','LConn',2);
con(mdl,'SPS_py','RConn',1,'Pelvis_Y','LConn',2);
con(mdl,'SPS_pt','RConn',1,'Pelvis_Tilt','LConn',2);

% ---- Bacaklar ----
if isFwd
    blk(mdl,'tauDemux','simulink/Signal Routing/Demux',[250 760],'Outputs','6');
    if strcmp(mode,'forward')
        blk(mdl,'tauIn','simulink/Sources/From Workspace',[150 760],'VariableName','tauIn','Interpolate','on','OutputAfterFinalValue','Holding final value');
        add_line(mdl,'tauIn/1','tauDemux/1');
    end
    blk(mdl,'qMux','simulink/Signal Routing/Mux',[1600 700],'Inputs','6');
    blk(mdl,'wMux','simulink/Signal Routing/Mux',[1600 820],'Inputs','6');
    blk(mdl,'qOut','simulink/Sinks/To Workspace',[1700 700],'VariableName','qOut','SaveFormat','Timeseries');
    blk(mdl,'wOut','simulink/Sinks/To Workspace',[1700 820],'VariableName','wOut','SaveFormat','Timeseries');
    add_line(mdl,'qMux/1','qOut/1');  add_line(mdl,'wMux/1','wOut/1');
    if strcmp(mode,'closed'), closedLoop(mdl);  floorVis(mdl); end
else
    blk(mdl,'qIn','simulink/Sources/From Workspace',[150 760],'VariableName','qIn','Interpolate','on','OutputAfterFinalValue','Holding final value');
    blk(mdl,'qSign','simulink/Math Operations/Gain',[200 760],'Gain',mat2str(repmat([1 -1 1 1 -1 1],1,3)), ...
        'Multiplication','Element-wise(K.*u)');               % proje -> Simscape işareti (diz -1), q/dq/ddq
    blk(mdl,'qDemux','simulink/Signal Routing/Demux',[270 760],'Outputs','18');
    add_line(mdl,'qIn/1','qSign/1');  add_line(mdl,'qSign/1','qDemux/1');
    blk(mdl,'tauMux','simulink/Signal Routing/Mux',[1600 700],'Inputs','6');
    blk(mdl,'tauOut','simulink/Sinks/To Workspace',[1700 700],'VariableName','tauOut','SaveFormat','Timeseries');
    add_line(mdl,'tauMux/1','tauOut/1');
end
sides = {'R','L'};  zs = [hz -hz];  jn = {'Hip','Knee','Ankle'};
for s = 1:2
    S = sides{s};  y0 = 80 + (s-1)*420;  x0 = 950;
    blk(mdl,[S '_HipOffset'],'sm_lib/Frames and Transforms/Rigid Transform',[x0 y0],'RotationMethod','None', ...
        'TranslationMethod','Cartesian','TranslationCartesianOffset',mat2str([0 0 zs(s)]));
    con(mdl,'Pelvis_Tilt','RConn',1,[S '_HipOffset'],'LConn',1);
    prev = [S '_HipOffset'];
    seg = {B.thigh, B.shank, B.foot};  len = [B.Lt B.Ls 0];  segName = {'Thigh','Shank','Foot'};
    for j = 1:3
        J = [S '_' jn{j}];  xj = x0 + 120 + (j-1)*230;
        if isFwd
            blk(mdl,J,'sm_lib/Joints/Revolute Joint',[xj y0],'TorqueActuationMode','InputTorque','MotionActuationMode','ComputedMotion', ...
                'SensePosition','on','SenseVelocity','on');
            idx0 = (s-1)*3 + j;  sg0 = 1 - 2*(j == 2);
            if strcmp(mode,'closed')                           % başlangıç ve limitler workspace değişkenlerinden
                set_param([mdl '/' J],'PositionTargetSpecify','on','PositionTargetPriority','High', ...
                    'PositionTargetValue',sprintf('%d*clq0(%d)',sg0,idx0),'PositionTargetValueUnits','rad', ...
                    'VelocityTargetSpecify','on','VelocityTargetPriority','High', ...
                    'VelocityTargetValue',sprintf('%d*cldq0(%d)',sg0,idx0),'VelocityTargetValueUnits','rad/s');
                if sg0 > 0, lb = sprintf('clLim(%d,1)',idx0);  ub = sprintf('clLim(%d,2)',idx0);
                else,       lb = sprintf('-clLim(%d,2)',idx0); ub = sprintf('-clLim(%d,1)',idx0); end
                % Yumuşak mekanik durdurucu (Karar, varsayımsal): 1e4 N·m/rad, 50 N·m·s/rad
                set_param([mdl '/' J],'LowerLimitSpecify','on','LowerLimitBound',lb,'LowerLimitBoundUnits','deg', ...
                    'LowerLimitStiffness','1e4','LowerLimitStiffnessUnits','N*m/rad', ...
                    'LowerLimitDamping','50','LowerLimitDampingUnits','N*m/(rad/s)', ...
                    'UpperLimitSpecify','on','UpperLimitBound',ub,'UpperLimitBoundUnits','deg', ...
                    'UpperLimitStiffness','1e4','UpperLimitStiffnessUnits','N*m/rad', ...
                    'UpperLimitDamping','50','UpperLimitDampingUnits','N*m/(rad/s)');
            elseif isfield(opts,'q0')                              % başlangıç durumu (proje işareti, rad)
                set_param([mdl '/' J],'PositionTargetSpecify','on','PositionTargetPriority','High', ...
                    'PositionTargetValue',num2str(sg0*opts.q0(idx0),12),'PositionTargetValueUnits','rad', ...
                    'VelocityTargetSpecify','on','VelocityTargetPriority','High', ...
                    'VelocityTargetValue',num2str(sg0*opts.dq0(idx0),12),'VelocityTargetValueUnits','rad/s');
            end
        else
            blk(mdl,J,'sm_lib/Joints/Revolute Joint',[xj y0],'TorqueActuationMode','ComputedTorque','MotionActuationMode','InputMotion', ...
                'SenseTorqueForce','on');
        end
        con(mdl,prev,'RConn',1,J,'LConn',1);
        % segment kütlesi ve görseli
        G = seg{j};  sn = [S '_' segName{j}];
        inertia(mdl,sn,[xj+60 y0+110],G.m,[G.c(1) G.c(2) 0],G.I);
        conF(mdl,J,'RConn',1,sn);
        PJ = {J,'RConn',1};  rr = [0.075 0.05 0.045]*sc;       % uyluk, baldır yarıçapı; bilek küresi
        if ~isempty(HM)                                % MakeHuman segment STL'leri
            meshSolids(mdl,PJ,HM,sn,[xj+60 y0+190],hOpM);
        elseif j < 3                                   % yuvarlak uçlu silindir: gövde + proksimal küre
            vshape(mdl,PJ,[sn '_vis'],[xj+60 y0+190],'cyl',[rr(j) len(j)],[0 -len(j)/2 0],true,pants,hOp);
            vshape(mdl,PJ,[sn '_cap'],[xj+60 y0+230],'sph',rr(j),[0 0 0],false,pants,hOp);
        else
            vshape(mdl,PJ,[sn '_vis'],[xj+60 y0+190],'brick',[(B.mtpX-B.heelX+0.04) -0.02-B.soleZ 0.09], ...
                [(B.mtpX+0.04+B.heelX)/2 (B.soleZ-0.02)/2 0],false,shoe,0.6);
            vshape(mdl,PJ,[sn '_cap'],[xj+60 y0+230],'sph',rr(3),[0 0 0],false,skin,hOp);
        end
        if opts.ExoMass                            % dış iskelet segmenti: kütle + çubuk + eklem aktüatörü
            XS = X.(lower(segName{j}));  zo = sign(zs(s))*X.LateralOffset;  en = [sn '_Exo'];
            zf = 0;                                    % ayak plakası z (mesh ayağının altında)
            if ~isempty(HM)                            % çubuk deri dışında: mesh'ten (ayak: baldırınki)
                zo = HM.exo.zo.([lower(segName{min(j,2)}) '_' S]);  zf = sign(zs(s))*HM.exo.dz;
            end
            inertia(mdl,en,[xj+60 y0+30],XS.m,[XS.c 0],XS.I);
            conF(mdl,J,'RConn',1,en);
            if j < 3, d3 = [0.03 len(j) 0.02];  o3 = [0 -len(j)/2 zo];
            else,     d3 = [(B.mtpX-B.heelX) 0.012 0.11];  o3 = [(B.mtpX+B.heelX)/2 -0.09 zf]; end
            vshape(mdl,PJ,[en '_vis'],[xj+60 y0-40],'brick',d3,o3,false,X.Color,1);          % dış yan çubuk / ayak plakası
            % motor (Karar 11.12): çap 8 cm, kalınlık 5 cm, eksen z (eklem ekseni), çubuğun dış yüzünden dışa;
            % diz motoru uyluk/baldır çubuklarından dıştakinin dışında. Yalnız görsel (1 mg).
            zm = abs(zo);
            if j == 2 && ~isempty(HM), zm = max(abs(HM.exo.zo.(['thigh_' S])), abs(HM.exo.zo.(['shank_' S]))); end
            zm = sign(zs(s))*(zm + X.BarHalfThick + X.MotorWidth/2);
            vshape(mdl,PJ,[en '_mot'],[xj+60 y0-90],'cyl',[X.MotorRadius X.MotorWidth],[0 0 zm],false,X.MotorColor,1);
            if j < 3 && ~isempty(HM)                   % manşet: deri zarfı + 4 mm (STL)
                vshape(mdl,PJ,[en '_cuff'],[xj+60 y0-130],'file',HM.exo.cuffFile.([lower(segName{j}) '_' S]),[0 0 0],false,[0.20 0.50 0.85],0.95);
            elseif j < 3                               % manşet
                vshape(mdl,PJ,[en '_cuff'],[xj+60 y0-130],'cyl',[rr(j)+0.012 0.05],[0 -0.45*len(j) 0],true,[0.20 0.50 0.85],0.9);
            end
        end
        if j < 3
            T = [sn '_to_' jn{j+1}];
            blk(mdl,T,'sm_lib/Frames and Transforms/Rigid Transform',[xj+150 y0],'RotationMethod','None', ...
                'TranslationMethod','Cartesian','TranslationCartesianOffset',mat2str([0 -len(j) 0]));
            con(mdl,J,'RConn',1,T,'LConn',1);
            prev = T;
        end
        % sinyaller (proje işareti; diz -1)
        idx = (s-1)*3 + j;  sg = 1 - 2*(j == 2);
        gn = [J '_sgn'];
        if isFwd
            blk(mdl,gn,'simulink/Math Operations/Gain',[xj-60 y0+260],'Gain',num2str(sg));
            add_line(mdl,sprintf('tauDemux/%d',idx),[gn '/1']);
            blk(mdl,[J '_tau'],'nesl_utility/Simulink-PS Converter',[xj y0+260],'Unit','N*m','FilteringAndDerivatives','zero');
            add_line(mdl,[gn '/1'],[J '_tau/1']);
            con(mdl,[J '_tau'],'RConn',1,J,'LConn',2);
            psS(mdl,[J '_q'],[xj+100 y0+300],'rad');  psS(mdl,[J '_w'],[xj+100 y0+340],'rad/s');
            con(mdl,J,'RConn',2,[J '_q'],'LConn',1);  con(mdl,J,'RConn',3,[J '_w'],'LConn',1);
            blk(mdl,[J '_qs'],'simulink/Math Operations/Gain',[xj+170 y0+300],'Gain',num2str(sg));
            blk(mdl,[J '_ws'],'simulink/Math Operations/Gain',[xj+170 y0+340],'Gain',num2str(sg));
            add_line(mdl,[J '_q/1'],[J '_qs/1']);  add_line(mdl,[J '_w/1'],[J '_ws/1']);
            add_line(mdl,[J '_qs/1'],sprintf('qMux/%d',idx));  add_line(mdl,[J '_ws/1'],sprintf('wMux/%d',idx));
        else
            spsD(mdl,[J '_qin'],[xj y0+260],'rad');
            for d = 0:2, add_line(mdl,sprintf('qDemux/%d',idx+6*d),sprintf('%s_qin/%d',J,d+1)); end
            con(mdl,[J '_qin'],'RConn',1,J,'LConn',2);
            psS(mdl,[J '_t'],[xj+100 y0+300],'N*m');
            con(mdl,J,'RConn',2,[J '_t'],'LConn',1);
            blk(mdl,[J '_ts'],'simulink/Math Operations/Gain',[xj+170 y0+300],'Gain',num2str(sg));
            add_line(mdl,[J '_t/1'],[J '_ts/1']);
            add_line(mdl,[J '_ts/1'],sprintf('tauMux/%d',idx));
        end
    end
end
set_param(mdl,'ZoomFactor','FitSystem');
set_param(mdl,'SimMechanicsOpenEditorOnUpdate','off');   % Karar 10.12: toplu koşularda Mechanics Explorer açılmaz
if opts.Save
    here = fileparts(mfilename('fullpath'));  f = fullfile(here,[mdl '.slx']);
    if isfile(f)
        bk = fullfile(fileparts(here),'_backup',char(datetime('now','Format','yyyyMMdd')),'02_Exoskeleton_Model');
        if ~isfolder(bk), mkdir(bk); end
        copyfile(f, fullfile(bk,[mdl '_' char(datetime('now','Format','HHmmss')) '.slx']));
    end
    save_system(mdl, f);
end
end

% ---------------------------------------------------------------------------------------------
function closedLoop(mdl)
% Kapalı çevrim: kontrolcü (ZOH, MATLAB Function + extrinsic), insan torku, yük ve sönüm -> tauDemux
blk(mdl,'refIn','simulink/Sources/From Workspace',[150 900],'VariableName','refIn','Interpolate','on','OutputAfterFinalValue','Holding final value');
blk(mdl,'refDemux','simulink/Signal Routing/Demux',[250 900],'Outputs','[6 6 6 6]');   % q_ref dq_ref tau_bio d
add_line(mdl,'refIn/1','refDemux/1');
src = {'qMux/1','wMux/1','refDemux/1','refDemux/2','refDemux/3'};
for i = 1:5
    z = sprintf('ZOH%d',i);
    blk(mdl,z,'simulink/Discrete/Zero-Order Hold',[1800 1000+60*i],'SampleTime','clTc');
    add_line(mdl,src{i},[z '/1'],'autorouting','on');
end
blk(mdl,'Controller','simulink/User-Defined Functions/MATLAB Function',[1900 1100]);
ch = find(sfroot,'-isa','Stateflow.EMChart','Path',[mdl '/Controller']);
ch.Script = sprintf(['function te = ctrl(q, dq, qr, dqr, tb)\n' ...
    '%%#codegen\n' ...
    '%% Dış iskelet kontrolcüsü: Simscape_Controller_Step (Controller_Manager / Hybrid_Controller_Manager)\n' ...
    'coder.extrinsic(''Simscape_Controller_Step'');\n' ...
    'te = zeros(6,1);\n' ...
    'te = Simscape_Controller_Step(''step'', q, dq, qr, dqr, tb);\n' ...
    'end\n']);
for i = 1:5, add_line(mdl,sprintf('ZOH%d/1',i),sprintf('Controller/%d',i)); end
blk(mdl,'teOut','simulink/Sinks/To Workspace',[2050 1050],'VariableName','teOut','SaveFormat','Timeseries');
add_line(mdl,'Controller/1','teOut/1');
% insan torku tau_h = clFF*tau_bio - clKh.*(q - q_ref) - clDh.*(dq - dq_ref)
blk(mdl,'eq','simulink/Math Operations/Sum',[1800 1500],'Inputs','+-');
blk(mdl,'edq','simulink/Math Operations/Sum',[1800 1580],'Inputs','+-');
add_line(mdl,'qMux/1','eq/1','autorouting','on');  add_line(mdl,'refDemux/1','eq/2','autorouting','on');
add_line(mdl,'wMux/1','edq/1','autorouting','on');  add_line(mdl,'refDemux/2','edq/2','autorouting','on');
blk(mdl,'Kh','simulink/Math Operations/Gain',[1900 1500],'Gain','clKh','Multiplication','Element-wise(K.*u)');
blk(mdl,'Dh','simulink/Math Operations/Gain',[1900 1580],'Gain','clDh','Multiplication','Element-wise(K.*u)');
blk(mdl,'FF','simulink/Math Operations/Gain',[1900 1420],'Gain','clFF');
add_line(mdl,'eq/1','Kh/1');  add_line(mdl,'edq/1','Dh/1');  add_line(mdl,'refDemux/3','FF/1','autorouting','on');
blk(mdl,'tauH','simulink/Math Operations/Sum',[2000 1500],'Inputs','+--');
add_line(mdl,'FF/1','tauH/1');  add_line(mdl,'Kh/1','tauH/2');  add_line(mdl,'Dh/1','tauH/3');
blk(mdl,'thOut','simulink/Sinks/To Workspace',[2100 1420],'VariableName','thOut','SaveFormat','Timeseries');
add_line(mdl,'tauH/1','thOut/1');
% viskoz sönüm c*dq ve toplam
blk(mdl,'C','simulink/Math Operations/Gain',[1900 1660],'Gain','clC');
add_line(mdl,'wMux/1','C/1','autorouting','on');
blk(mdl,'tauSum','simulink/Math Operations/Sum',[2150 1300],'Inputs','++--');
add_line(mdl,'Controller/1','tauSum/1','autorouting','on');  add_line(mdl,'tauH/1','tauSum/2','autorouting','on');
add_line(mdl,'refDemux/4','tauSum/3','autorouting','on');    add_line(mdl,'C/1','tauSum/4','autorouting','on');
add_line(mdl,'tauSum/1','tauDemux/1','autorouting','on');
end

function blk(mdl,name,lib,pos,varargin)
add_block(lib,[mdl '/' name],'Position',[pos pos+[60 40]]);
if ~isempty(varargin), set_param([mdl '/' name],varargin{:}); end
end
function con(mdl,a,ta,ia,b,tb,ib)
pa = get_param([mdl '/' a],'PortHandles');  pb = get_param([mdl '/' b],'PortHandles');
add_line(mdl, pa.(ta)(ia), pb.(tb)(ib), 'autorouting','on');
end
function inertia(mdl,name,pos,m,c,I)
blk(mdl,name,'sm_lib/Body Elements/Inertia',pos);
set_param([mdl '/' name],'InertiaType','Custom','Mass',num2str(m,10),'CenterOfMass',mat2str(c,10), ...
    'MomentsOfInertia',mat2str([I I I],10),'ProductsOfInertia','[0 0 0]');
end
function vshape(mdl,par,name,pos,shape,sz,offset,rotX,color,opacity)
% Kütlesiz (1 mg) görsel katı: par = {blok, port türü, indis}. shape: 'brick' [dx dy dz], 'cyl' [r uzunluk]
% (eksen z; rotX = true -> eksen y), 'sph' r, 'ell' [rx ry rz]. Kütle/atalet ayrı Inertia bloklarında.
rt = [name '_off'];
if rotX
    blk(mdl,rt,'sm_lib/Frames and Transforms/Rigid Transform',pos-[90 0],'RotationMethod','StandardAxis', ...
        'RotationStandardAxis','+X','RotationAngle','90','TranslationMethod','Cartesian','TranslationCartesianOffset',mat2str(offset,6));
else
    blk(mdl,rt,'sm_lib/Frames and Transforms/Rigid Transform',pos-[90 0],'RotationMethod','None', ...
        'TranslationMethod','Cartesian','TranslationCartesianOffset',mat2str(offset,6));
end
g = [visInertia() {'GraphicDiffuseColor',mat2str(color),'GraphicOpacity',num2str(opacity)}];
switch shape
    case 'brick', blk(mdl,name,'sm_lib/Body Elements/Brick Solid',pos,'BrickDimensions',mat2str(sz,6),g{:});
    case 'cyl',   blk(mdl,name,'sm_lib/Body Elements/Cylindrical Solid',pos,'CylinderRadius',num2str(sz(1),6),'CylinderLength',num2str(sz(2),6),g{:});
    case 'sph',   blk(mdl,name,'sm_lib/Body Elements/Spherical Solid',pos,'SphereRadius',num2str(sz,6),g{:});
    case 'ell',   blk(mdl,name,'sm_lib/Body Elements/Ellipsoidal Solid',pos,'EllipsoidRadii',mat2str(sz,6),g{:});
    case 'file',  blk(mdl,name,'sm_lib/Body Elements/File Solid',pos,'ExtGeomFileName',sz,'UnitType','Custom', ...
                      'ExtGeomFileUnits','m',g{:});
end
con(mdl,par{1},par{2},par{3},rt,'LConn',1);
pr = get_param([mdl '/' rt],'PortHandles');
add_line(mdl, pr.RConn(1), framePort(mdl,name), 'autorouting','on');
end
function meshSolids(mdl,par,HM,grp,pos,op)
% Bir grubun (HAT, R_Thigh, ...) malzeme STL'leri, ilgili çerçeveye (görsel, 1 mg)
% Renk (Karar 10.12.2026, kullanıcı: Mechanics Explorer'da arayüzle aynı ton): gelişmiş görsel özellikler;
% ortam = dağınık renk, öz ışıma = 0.30*renk (ME'nin koyu ışığını telafi eder), düşük parlaklık.
sl = HM.solids(strcmp({HM.solids.group}, grp));
for i = 1:numel(sl)
    nm = sprintf('%s_mesh_%s',grp,sl(i).material);  c = round(sl(i).color,3);
    vshape(mdl,par,nm,pos+[0 45*(i-1)],'file',sl(i).file,[0 0 0],false,c,op);
    set_param([mdl '/' nm],'GraphicVisPropType','AdvancedVisualProperties', ...
        'GraphicDiffuseColor',mat2str([c op],3),'GraphicAmbientColor',mat2str([c 1],3), ...
        'GraphicEmissiveColor',mat2str([0.30*c 1],3),'GraphicSpecularColor','[0.12 0.12 0.12 1]', ...
        'GraphicShininess','12');
end
end
function floorVis(mdl)
% Zemin / basamaklar (yalnız görsel, dünyaya sabit): clSteps (nFloorBricks x 5) = [cx cy dx dy opaklık]
% satır başına tuğla. Simscape_Simulation_Manager harekete göre doldurur (yürüme: koşu bandı zemini, merdiven:
% basamaklar, insanın tüm yolu + 2 basamak). 24 tuğla: arayüzün en uzun süresi (8 s) merdivende ~20 basamak.
for i = 1:nFloorBricks()
    rt = sprintf('Floor%d_off',i);  nm = sprintf('Floor%d',i);
    blk(mdl,rt,'sm_lib/Frames and Transforms/Rigid Transform',[60 1000+50*i],'RotationMethod','None', ...
        'TranslationMethod','Cartesian','TranslationCartesianOffset',sprintf('[clSteps(%d,1) clSteps(%d,2) 0]',i,i));
    vi = visInertia();
    blk(mdl,nm,'sm_lib/Body Elements/Brick Solid',[150 1000+50*i],'BrickDimensions',sprintf('[clSteps(%d,3) clSteps(%d,4) 1.2]',i,i), ...
        vi{:},'GraphicDiffuseColor','[0.72 0.70 0.66]', ...
        'GraphicOpacity',sprintf('clSteps(%d,5)',i));
    con(mdl,'World','RConn',1,rt,'LConn',1);
    pr = get_param([mdl '/' rt],'PortHandles');
    add_line(mdl, pr.RConn(1), framePort(mdl,nm), 'autorouting','on');
end
end
function n = nFloorBricks(), n = 24; end
function c = visInertia()
% Görsel solid'lerin kütlesi (11.12.2026, kullanıcı): 'PointMass' Mechanics Explorer'da eklemlerin yanında gri
% ağırlık simgesi çiziyordu. 'Custom': kütle aynı (1e-6 kg), kütle merkezi [0 0 0], atalet 1e-12 kg·m^2.
% Gerçek kütle/atalet Inertia bloklarında; değişmez.
c = {'InertiaType','Custom','Mass','1e-6','CenterOfMass','[0 0 0]', ...
     'MomentsOfInertia','[1e-12 1e-12 1e-12]','ProductsOfInertia','[0 0 0]'};
end
function conF(mdl,a,ta,ia,b)
% a'nın portunu tek çerçeve portlu b bloğuna (Inertia/Solid) bağlar
pa = get_param([mdl '/' a],'PortHandles');
add_line(mdl, pa.(ta)(ia), framePort(mdl,b), 'autorouting','on');
end
function h = framePort(mdl,b)
ph = get_param([mdl '/' b],'PortHandles');
if ~isempty(ph.RConn), h = ph.RConn(1); else, h = ph.LConn(1); end
end
function spsD(mdl,name,pos,unit)
% Hareket girişi: konum, hız ve ivme kullanıcıdan (giriş 1, 2, 3); filtre yok.
blk(mdl,name,'nesl_utility/Simulink-PS Converter',pos,'Unit',unit,'FilteringAndDerivatives','provide', ...
    'UdotUserProvided','2');
end
function psS(mdl,name,pos,unit)
blk(mdl,name,'nesl_utility/PS-Simulink Converter',pos,'Unit',unit);
end
