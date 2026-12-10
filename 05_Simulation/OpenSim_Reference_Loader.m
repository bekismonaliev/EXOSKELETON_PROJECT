function varargout = OpenSim_Reference_Loader(op, varargin)
%OPENSIM_REFERENCE_LOADER  OpenSim gait2354 yürüyüş verisini projenin 6 eklemli referansına çevirir.
%
%   ref          = OpenSim_Reference_Loader('load')          dosyaları okur, modeli kurar (önbelleğe alır)
%   ref          = OpenSim_Reference_Loader('load', opts)    opts alanları aşağıda
%   [q,dq]       = OpenSim_Reference_Loader('sample', t)
%   [q,dq,tau]   = OpenSim_Reference_Loader('sample', t, phaseRad, massKg)
%                  OpenSim_Reference_Loader('clear')         önbelleği temizler
%
%   Çıkış sırası ve birimleri (proje ile aynı):
%     [Hip_R; Knee_R; Ankle_R; Hip_L; Knee_L; Ankle_L], q rad, dq rad/s, tau N·m (6xN).
%   İşaret: kalça +fleksiyon, diz +fleksiyon, bilek +dorsifleksiyon.
%     OpenSim'de knee_angle fleksiyonda NEGATİFTİR; bu yüzden diz açısı ve diz momenti -1 ile çarpılır.
%   tau: OpenSim Inverse Dynamics eklem momenti (insanın biyolojik toplam momenti). massKg verilirse
%     denek kütlesine (SubjectMass) oranla ölçeklenir. Dış iskelet torku DEĞİLDİR.
%
%   Yöntem: IK ve ID verisi, kuvvet plakasından bulunan adım periyoduyla (iki ardışık sağ topuk
%   teması arası) Fourier serisine en küçük kareler ile oturtulur. Böylece referans periyodiktir,
%   istenen süre kadar tekrarlanır ve dq analitik türevdir. t = 0 sağ topuk temasıdır.
%   Uyum hatası ref.FitRMS_deg ve ref.FitRMS_Nm alanlarında raporlanır.
%
%   opts alanları (hepsi isteğe bağlı):
%     Root         gait2354 pipeline klasörü
%     IKFile       IK dosyası (varsayılan OutputReference\subject01_walk1_ik.mot)
%     IDFile       ID dosyası (varsayılan OutputReference\ResultsInverseDynamics\inverse_dynamics.sto)
%     GRFFile      kuvvet plakası (varsayılan subject01_walk1_grf.mot)
%     Period       adım periyodu (s); boşsa GRF'den bulunur
%     HarmonicsQ   açı için harmonik sayısı (varsayılan 8)
%     HarmonicsTau moment için harmonik sayısı (varsayılan 10)
%     SubjectMass  denek kütlesi (kg; varsayılan 72.6, subject01_Setup_Scale.xml)
%
%   Kaynak: opensim-models (Gait2354_Simbody pipeline, OutputReference). Veri tek bir deneğe aittir;
%   genel insan yürüyüşünü temsil ettiği varsayılmamalıdır.

persistent REF

if nargin < 1, op = 'load'; end
switch lower(op)
    case 'load'
        if nargin >= 2, opts = varargin{1}; else, opts = struct(); end
        REF = buildReference(opts);
        varargout{1} = REF;
    case 'sample'
        if isempty(REF), REF = buildReference(struct()); end
        [varargout{1:max(nargout,1)}] = sampleReference(REF, varargin{:});
    case 'clear'
        REF = [];
    otherwise
        error('OpenSim_Reference_Loader:op','Bilinmeyen işlem: %s (load, sample, clear)',op);
end
end

% ---------------------------------------------------------------------------------------------
function ref = buildReference(opts)
d.Root = 'C:\Users\W11\Documents\opensim-models-master\Pipelines\Gait2354_Simbody';
d.IKFile = '';  d.IDFile = '';  d.GRFFile = '';  d.Period = [];
d.HarmonicsQ = 8;  d.HarmonicsTau = 10;  d.SubjectMass = 72.6;
f = fieldnames(opts);
for i = 1:numel(f), d.(f{i}) = opts.(f{i}); end
if isempty(d.IKFile),  d.IKFile  = fullfile(d.Root,'OutputReference','subject01_walk1_ik.mot'); end
if isempty(d.IDFile),  d.IDFile  = fullfile(d.Root,'OutputReference','ResultsInverseDynamics','inverse_dynamics.sto'); end
if isempty(d.GRFFile), d.GRFFile = fullfile(d.Root,'subject01_walk1_grf.mot'); end

qCols   = {'hip_flexion_r','knee_angle_r','ankle_angle_r','hip_flexion_l','knee_angle_l','ankle_angle_l'};
tauCols = strcat(qCols,'_moment');
sgn     = [1 -1 1 1 -1 1];                 % OpenSim -> proje işaret dönüşümü

[hQ,DQ,inDeg] = readStorage(d.IKFile);
[hT,DT]       = readStorage(d.IDFile);
tQ = DQ(:,strcmp(hQ,'time'));  tT = DT(:,strcmp(hT,'time'));
Qraw = pickCols(hQ,DQ,qCols,d.IKFile);
Traw = pickCols(hT,DT,tauCols,d.IDFile);
if inDeg, Qraw = Qraw*pi/180; end
Qraw = Qraw.*sgn;  Traw = Traw.*sgn;

% Adım periyodu ve sağ topuk teması (sağ ayak = 'ground_force_vy' sütunu; 10.12.2026'da sağ diz
% açısının tam ekstansiyona yaklaştığı an (0.583 s) ile ilk temas (0.618 s) karşılaştırılarak doğrulandı).
[T, t0] = detectStride(d.GRFFile, 'ground_force_vy', 20);
if ~isempty(d.Period), T = d.Period; end
if isempty(t0), t0 = tQ(1); end

Aq = fourierBasis(tQ - t0, T, d.HarmonicsQ);
At = fourierBasis(tT - t0, T, d.HarmonicsTau);
Cq = Aq \ Qraw;
Ct = At \ Traw;

ref = struct();
ref.Period = T;  ref.T0 = t0;  ref.HarmonicsQ = d.HarmonicsQ;  ref.HarmonicsTau = d.HarmonicsTau;
ref.CoefQ = Cq;  ref.CoefTau = Ct;  ref.SubjectMass = d.SubjectMass;
ref.FitRMS_deg = sqrt(mean((Qraw - Aq*Cq).^2,1))*180/pi;
ref.FitRMS_Nm  = sqrt(mean((Traw - At*Ct).^2,1));
ref.Raw = struct('tQ',tQ - t0,'Q',Qraw,'tTau',tT - t0,'Tau',Traw);
ref.JointNames = {'Hip_R','Knee_R','Ankle_R','Hip_L','Knee_L','Ankle_L'};
ref.SourceColumns = struct('q',{qCols},'tau',{tauCols});
ref.Files = struct('IK',d.IKFile,'ID',d.IDFile,'GRF',d.GRFFile);
ref.SignConvention = 'Proje: kalça/diz +fleksiyon, bilek +dorsifleksiyon; OpenSim knee_angle ve momenti -1 ile çarpıldı.';
ref.Note = 'Tek denek (gait2354 subject01) yürüyüşü; Fourier uyumu. tau insan biyolojik momentidir.';
end

% ---------------------------------------------------------------------------------------------
function varargout = sampleReference(ref, t, phaseRad, massKg)
if nargin < 3 || isempty(phaseRad), phaseRad = 0; end
if nargin < 4 || isempty(massKg),   massKg = ref.SubjectMass; end
tt = t(:) + phaseRad/(2*pi)*ref.Period;
q  = (fourierBasis(tt, ref.Period, ref.HarmonicsQ)      * ref.CoefQ)';
dq = (fourierBasisDeriv(tt, ref.Period, ref.HarmonicsQ) * ref.CoefQ)';
varargout{1} = q;
if nargout >= 2, varargout{2} = dq; end
if nargout >= 3
    varargout{3} = (fourierBasis(tt, ref.Period, ref.HarmonicsTau) * ref.CoefTau)' * (massKg/ref.SubjectMass);
end
end

% ---------------------------------------------------------------------------------------------
function [names, D, inDeg] = readStorage(file)
% OpenSim .mot/.sto düz metin okuyucu (OpenSim API gerektirmez).
if ~isfile(file)
    error('OpenSim_Reference_Loader:file','Dosya bulunamadı: %s',file);
end
lines = splitlines(string(fileread(file)));
iEnd = find(strcmpi(strtrim(lines),'endheader'),1);
if isempty(iEnd)
    error('OpenSim_Reference_Loader:header','endheader satırı yok: %s',file);
end
hdr = lines(1:iEnd);
inDeg = any(contains(lower(hdr),'indegrees=yes'));
names = cellstr(split(strtrim(lines(iEnd+1))))';
body = strjoin(lines(iEnd+2:end),' ');
num = sscanf(char(body),'%f');
nC = numel(names);
if mod(numel(num),nC) ~= 0
    error('OpenSim_Reference_Loader:shape','Veri sayısı (%d) sütun sayısına (%d) bölünmüyor: %s',numel(num),nC,file);
end
D = reshape(num,nC,[])';
end

function X = pickCols(names, D, cols, file)
X = zeros(size(D,1),numel(cols));
for i = 1:numel(cols)
    k = find(strcmp(names,cols{i}),1);
    if isempty(k)
        error('OpenSim_Reference_Loader:column','Sütun yok: %s (%s)',cols{i},file);
    end
    X(:,i) = D(:,k);
end
end

function [T, t0] = detectStride(file, col, thrN)
% Dikey yer tepkisinin thrN üstüne çıktığı ardışık iki an = bir adım döngüsü.
T = 1.235;  t0 = [];                       % yedek değer (10.12.2026 analizinden)
try
    [h,G] = readStorage(file);
    t = G(:,strcmp(h,'time'));  fz = G(:,strcmp(h,col));
    on = fz > thrN;
    rise = find(diff(on) == 1) + 1;
    if numel(rise) >= 2
        t0 = t(rise(1));  T = t(rise(2)) - t(rise(1));
    end
catch ME
    warning('OpenSim_Reference_Loader:grf','GRF okunamadı, T=%.3f s kullanılıyor: %s',T,ME.message);
end
end

function A = fourierBasis(t, T, H)
t = t(:);  w = 2*pi/T;  A = ones(numel(t),2*H+1);
for k = 1:H
    A(:,2*k)   = cos(k*w*t);
    A(:,2*k+1) = sin(k*w*t);
end
end

function dA = fourierBasisDeriv(t, T, H)
t = t(:);  w = 2*pi/T;  dA = zeros(numel(t),2*H+1);
for k = 1:H
    dA(:,2*k)   = -k*w*sin(k*w*t);
    dA(:,2*k+1) =  k*w*cos(k*w*t);
end
end
