function [q,dq] = Motion_Generator(t,motion,sidePhase)
% Joint reference [hip knee ankle] in rad, smooth analytic trajectories.
if nargin<3,sidePhase=0;end
% OpenSim gait2354 yürüyüş referansı (10.12.2026). sidePhase: tüm yürüyüşü zamanda kaydırır (rad).
if any(strcmpi(string(motion),["OpenSim_Gait2354","OpenSim Yürüme"]))
 [q,dq]=OpenSim_Reference_Loader('sample',t,sidePhase);
 return
end
% Motion_Library (M2, 10.12.2026): 'ML_' önekli adlar (ML_Yurume, ML_Merdiven_Cikma, ML_Merdiven_Inme,
% ML_Comelme, ML_One_Egilme). Geçerli profil Motion_Library('profile',D) ile ayarlanır. sidePhase kullanılmaz.
if strncmpi(char(string(motion)),'ML_',3)
 [q,dq]=Motion_Library('sample',motion,t);
 return
end
w=2*pi; s=sin(w*t+sidePhase); c=cos(w*t+sidePhase);
switch lower(string(motion))
case "yürüme"
 qdeg=[18*s, 8+28*(.5+.5*cos(w*t+sidePhase-pi/2)).^3, -4+10*cos(w*t+sidePhase-pi/3)];
case "merdiven çıkma"
 qdeg=[22*s, 12+38*(.5+.5*s), 8+8*c];
case "merdiven inme"
 qdeg=[14*s, 10+32*(.5+.5*s), -4+10*c];
case "çömelme"
 z=.5-.5*cos(w*t/2); qdeg=[25*z,95*z,-20*z];
case "öne eğilme"
 z=.5-.5*cos(w*t/2); qdeg=[18*z,22*z,-5*z];
case "ayakta duruş"
 qdeg=[0*t,0*t,0*t];
case "oturup kalkma"
 z=.5-.5*cos(w*t/2); qdeg=[-10*z,75*z,-8*z];
otherwise,error('Desteklenmeyen hareket: %s',motion);
end
q=[qdeg(:);qdeg(:)]*pi/180;
% derivative by central finite difference of analytic reference
h=1e-4;
qp=motionAngles(t+h,motion,sidePhase); qm=motionAngles(t-h,motion,sidePhase);
dq=(qp-qm)/(2*h);
end
function q=motionAngles(t,motion,phase)
[q,~]=Motion_Generator_no_derivative(t,motion,phase);
end
function [q,dq]=Motion_Generator_no_derivative(t,motion,phase)
% Duplicate compact evaluator to avoid recursion.
w=2*pi;s=sin(w*t+phase);c=cos(w*t+phase);
switch lower(string(motion))
case "yürüme", a=[18*s,8+28*(.5+.5*cos(w*t+phase-pi/2)).^3,-4+10*cos(w*t+phase-pi/3)];
case "merdiven çıkma",a=[22*s,12+38*(.5+.5*s),8+8*c];
case "merdiven inme",a=[14*s,10+32*(.5+.5*s),-4+10*c];
case "çömelme",z=.5-.5*cos(w*t/2);a=[25*z,95*z,-20*z];
case "öne eğilme",z=.5-.5*cos(w*t/2);a=[18*z,22*z,-5*z];
case "ayakta duruş",a=[0*t,0*t,0*t];
case "oturup kalkma",z=.5-.5*cos(w*t/2);a=[-10*z,75*z,-8*z];
otherwise,error('Hareket tanımsız');
end
q=[a(:);a(:)]*pi/180;dq=zeros(6,1);
end
