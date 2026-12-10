function X = Exo_Parameters(B)
%EXO_PARAMETERS  Dış iskelet segment kütleleri ve görsel ölçüleri (M3, 10.12.2026). DEĞERLER VARSAYIMSALDIR.
%   X = Exo_Parameters(B)   B = OpenSim_Body_Model(D) (segment boyları için)
%   Yalnız pelvis + iki bacak. Her segment: bağlantı çubuğu + manşet + bir sonraki eklemin aktüatörü
%   (kalça aktüatörleri pelvis çerçevesinde, diz aktüatörü uylukta, bilek aktüatörü baldırda).
%   Kütle merkezi segment boyunun oranı olarak (yakın eklemden); atalet ince çubuk yaklaşımı m*L^2/12.
%   Bu değerler ölçülmüş/üretici verisi DEĞİLDİR; toplam ~12.8 kg, tipik alt ekstremite dış iskelet
%   mertebesinde seçilmiş varsayımlardır. Raporda "varsayımsal" etiketiyle kullanılmalıdır.

X.Label = 'varsayımsal dış iskelet kütleleri (pelvis 4.0, uyluk 2.2, baldır 1.6, ayak 0.6 kg/taraf)';
X.pelvis = struct('m',4.0,'c',[0 0],'I',4.0*0.30^2/12);                  % çerçeve + 2 kalça aktüatörü
X.thigh  = struct('m',2.2,'c',[0 -0.60*B.Lt],'I',2.2*B.Lt^2/12);         % çubuk + manşet + diz aktüatörü
X.shank  = struct('m',1.6,'c',[0 -0.65*B.Ls],'I',1.6*B.Ls^2/12);         % çubuk + manşet + bilek aktüatörü
footL = B.mtpX - B.heelX;
X.foot   = struct('m',0.6,'c',[(B.mtpX + B.heelX)/2 -0.05],'I',0.6*footL^2/12);   % ayak plakası
X.TotalMass = X.pelvis.m + 2*(X.thigh.m + X.shank.m + X.foot.m);
X.LateralOffset = 0.09;          % m, çubukların bacak ekseninden dışa uzaklığı (görsel)
X.Color = [0.15 0.17 0.20];      % görsel: koyu metal
X.MotorColor = [0.85 0.35 0.10];
% Görsel motor (Karar 11.12.2026, kullanıcı): çap 8 cm, kalınlık 5 cm, eklem ekseni (lateral) boyunca, çubuğun
% dış yüzünden dışa. Yalnız görsel; kütle/atalet yukarıdaki segment kütlelerinde (değişmedi).
X.MotorRadius = 0.04;  X.MotorWidth = 0.05;  X.BarHalfThick = 0.01;
end
