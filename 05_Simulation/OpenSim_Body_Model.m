function B = OpenSim_Body_Model(D, osimFile)
%OPENSIM_BODY_MODEL  OpenSim modelinden sagittal (2B) gövde parametreleri (10.12.2026).
%
%   B = OpenSim_Body_Model(D)            subject01 (gait2354) modeli, profile D'ye ölçekli
%   B = OpenSim_Body_Model([], osimFile) dosyadaki model, ÖLÇEKSİZ (doğrulama için)
%
%   Kaynak modeli: opensim-models Gait2354_Simbody, OutputReference\subject01_simbody.osim
%   (OpenSim Inverse Dynamics'in kullandığı ölçeklenmiş model; 72.6 kg). Kütle, kütle merkezi,
%   atalet (Izz) ve eklem konumları dosyadan OKUNUR; elle sayı girilmez.
%   Ölçekleme (D verilirse): uzunluk s = (D.ThighR + D.ShankR)/(Lt + Ls), kütle r = D.Mass/Mtoplam,
%   atalet r·s². Bu basit izotropik ölçeklemedir (varsayım).
%
%   Koordinatlar: x ileri, z yukarı (OpenSim x ileri, y yukarı). Her segmentin yerel çerçevesinin
%   başlangıcı proksimal eklemdir:
%     HAT (pelvis + gövde): başlangıç kalça merkezi (2B'de iki kalça çakışır)
%     uyluk: kalça; diz (0,-Lt)     baldır: diz; bilek (0,-Ls)     ayak: bilek (talus+calcn+toes birleşik)
%   Alanlar: m, c (2x1 yerel kütle merkezi), I (Izz, kütle merkezi etrafında); Lt, Ls; ayak topuk/MTP x.

persistent CACHE
if nargin < 2 || isempty(osimFile)
    osimFile = fullfile('C:\Users\W11\Documents\opensim-models-master\Pipelines\Gait2354_Simbody', ...
        'OutputReference','subject01_simbody.osim');
end
key = matlab.lang.makeValidName(osimFile);
if isempty(CACHE) || ~isfield(CACHE,key), CACHE.(key) = readModel(osimFile); end
R = CACHE.(key);

if nargin < 1 || isempty(D)
    s = 1;  r = 1;
else
    s = (D.ThighR + D.ShankR)/(R.Lt + R.Ls);
    r = D.Mass/R.Mtotal;
end
B = struct();
B.Source = osimFile;  B.LengthScale = s;  B.MassScale = r;
B.Mtotal = R.Mtotal*r;
B.Lt = R.Lt*s;  B.Ls = R.Ls*s;
B.pelvis = scaleSeg(R.pelvis,s,r);  B.torso = scaleSeg(R.torso,s,r);
B.backRel = R.backRel*s;                         % lomber eklem, kalça merkezine göre (pelvis çerçevesi)
B.hipOff = R.hipOff(:)*s;                        % pelvis başlangıcından kalça merkezine (pelvis çerçevesi)
B.thigh = scaleSeg(R.thigh,s,r);  B.shank = scaleSeg(R.shank,s,r);  B.foot = scaleSeg(R.foot,s,r);
B.heelX = R.heelX*s;  B.mtpX = R.mtpX*s;  B.soleZ = R.soleZ*s;   % ayak, bilek çerçevesinde
B.Note = 'OpenSim gait2354 subject01 (Delp 1990; Anderson & Pandy 1999/2001) parametreleri; 2B sagittal indirgeme.';
end

function g = scaleSeg(g,s,r)
g.m = g.m*r;  g.c = g.c*s;  g.I = g.I*r*s^2;
end

% ---------------------------------------------------------------------------------------------
function R = readModel(file)
if ~isfile(file), error('OpenSim_Body_Model:file','Model dosyası yok: %s',file); end
doc = xmlread(file);
bodies = struct();
bl = doc.getElementsByTagName('Body');
for i = 0:bl.getLength-1
    b = bl.item(i);  n = char(b.getAttribute('name'));
    bodies.(n) = struct('m',num(b,'mass'),'c',vec(b,'mass_center'),'I',vec(b,'inertia'));
end
R.Mtotal = sum(cellfun(@(f) bodies.(f).m, fieldnames(bodies)));

hip   = jointOffset(doc,'hip_r','pelvis_offset');
back  = jointOffset(doc,'back','pelvis_offset');
ank   = jointOffset(doc,'ankle_r','tibia_r_offset');
subt  = jointOffset(doc,'subtalar_r','talus_r_offset');
mtp   = jointOffset(doc,'mtp_r','calcn_r_offset');
R.Lt  = -kneeY0(doc);                              % diz merkezi, 0 rad'da uyluk ekseni boyunca
R.Ls  = -ank(2);

p = bodies.pelvis;  t = bodies.torso;
R.pelvis = seg(p.m, p.c(1:2) - hip(1:2), p.I(3));
R.backRel = back(1:2) - hip(1:2);
R.hipOff  = hip(1:2);                              % pelvis başlangıcından kalça merkezine
R.torso  = seg(t.m, t.c(1:2), t.I(3));             % gövde kütle merkezi, lomber ekleme göre
R.thigh  = seg(bodies.femur_r.m, bodies.femur_r.c(1:2), bodies.femur_r.I(3));
R.shank  = seg(bodies.tibia_r.m, bodies.tibia_r.c(1:2), bodies.tibia_r.I(3));
% Ayak: talus (bilekte) + calcn + toes, birleşik rijit cisim
ta = bodies.talus_r;  ca = bodies.calcn_r;  to = bodies.toes_r;
pc = subt(1:2);  pt = subt(1:2) + mtp(1:2);
P = [ta.c(1:2)', (pc + ca.c(1:2))', (pt + to.c(1:2))'];   % 2x3, sütunlar = kütle merkezleri
m = [ta.m ca.m to.m];  M = sum(m);  C = P*m'/M;
Izz = sum([ta.I(3) ca.I(3) to.I(3)] + m.*sum((P - C).^2,1));
R.foot = seg(M, C, Izz);
R.heelX = pc(1);  R.mtpX = pt(1);  R.soleZ = pc(2); % topuk (calcn başlangıcı) ve MTP, bilek çerçevesinde
end

function g = seg(m,c,I), g = struct('m',m,'c',c(:),'I',I); end

function v = num(node,tag)
v = str2double(char(node.getElementsByTagName(tag).item(0).getTextContent));
end
function v = vec(node,tag)
v = sscanf(char(node.getElementsByTagName(tag).item(0).getTextContent),'%f')';
end

function tr = jointOffset(doc,jointName,frameName)
for tag = {'CustomJoint','PinJoint','WeldJoint','UniversalJoint','BallJoint'}
    jl = doc.getElementsByTagName(tag{1});
    for i = 0:jl.getLength-1
        j = jl.item(i);
        if ~strcmp(char(j.getAttribute('name')),jointName), continue; end
        fl = j.getElementsByTagName('PhysicalOffsetFrame');
        for k = 0:fl.getLength-1
            f = fl.item(k);
            if strcmp(char(f.getAttribute('name')),frameName)
                tr = sscanf(char(f.getElementsByTagName('translation').item(0).getTextContent),'%f')';
                return
            end
        end
    end
end
error('OpenSim_Body_Model:joint','Eklem çerçevesi bulunamadı: %s/%s',jointName,frameName);
end

function y0 = kneeY0(doc)
% knee_r translation2 (dikey) fonksiyonunun 0 rad'daki değeri; MultiplierFunction ölçeği dahil.
jl = doc.getElementsByTagName('CustomJoint');
for i = 0:jl.getLength-1
    j = jl.item(i);
    if ~strcmp(char(j.getAttribute('name')),'knee_r'), continue; end
    tl = j.getElementsByTagName('TransformAxis');
    for k = 0:tl.getLength-1
        ta = tl.item(k);
        if ~strcmp(char(ta.getAttribute('name')),'translation2'), continue; end
        x = sscanf(char(ta.getElementsByTagName('x').item(0).getTextContent),'%f');
        y = sscanf(char(ta.getElementsByTagName('y').item(0).getTextContent),'%f');
        sc = 1;
        ml = ta.getElementsByTagName('MultiplierFunction');
        if ml.getLength > 0
            sn = ml.item(0).getElementsByTagName('scale');
            if sn.getLength > 0, sc = str2double(char(sn.item(0).getTextContent)); end
        end
        y0 = sc*interp1(x,y,0,'spline');
        return
    end
end
error('OpenSim_Body_Model:knee','knee_r translation2 bulunamadı');
end
