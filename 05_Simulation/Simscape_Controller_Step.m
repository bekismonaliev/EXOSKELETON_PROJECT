function out = Simscape_Controller_Step(op, varargin)
%SIMSCAPE_CONTROLLER_STEP  Simscape kapalı çevrim modelindeki kontrolcü bloğunun MATLAB tarafı (M3 adım 2, 10.12.2026).
%   Exo_Bilateral_M3_CL/Controller (MATLAB Function, ZOH periyodu clTc) bunu coder.extrinsic ile çağırır.
%   Kontrolcü kodu sayısal çekirdekle AYNIDIR (Controller_Manager / Hybrid_Controller_Manager); durum burada tutulur.
%
%   Simscape_Controller_Step('init', ctrlName, assist, limits, J, Tc, exoOn, gainScale)
%       gainScale (isteğe bağlı, varsayılan 1): tc -> gainScale*tc (M5 optimizasyonu)
%   te = Simscape_Controller_Step('step', q, dq, qr, dqr, tb)
%       te = sat(tc + assist*tb, limits)   (Human_Torque_Model closed_loop ile aynı; tc assist ile ölçeklenmez)
%       exoOn = false -> te = 0
%   S  = Simscape_Controller_Step('stats')   çağrı sayısı ve doyma oranları

persistent S
switch lower(op)
    case 'init'
        [name, assist, limits, J, Tc, exoOn] = varargin{1:6};
        gs = 1;  if numel(varargin) >= 7, gs = varargin{7}; end
        name = upper(char(name));
        if strcmp(name,'HYBRID')
            fun = @Hybrid_Controller_Manager;
        else
            fun = @(qr,q,dqr,dq,st,h,lim,In) Controller_Manager(name,qr,q,dqr,dq,st,h,lim,In);
        end
        S = struct('Name',name,'Fun',fun,'Assist',assist,'Limits',limits(:),'J',J(:),'Tc',Tc, ...
            'ExoOn',logical(exoOn),'Gain',gs,'State',[],'nCall',0,'nSat',zeros(6,1));
        out = S;
    case 'step'
        if isempty(S), error('Simscape_Controller_Step:init','Önce ''init'' çağrılmalı.'); end
        [q, dq, qr, dqr, tb] = varargin{1:5};
        if ~S.ExoOn, out = zeros(6,1); return; end
        [tc, S.State] = S.Fun(qr(:), q(:), dqr(:), dq(:), S.State, S.Tc, S.Limits, S.J);
        raw = S.Gain*tc(:) + S.Assist*tb(:);
        out = min(max(raw, -S.Limits), S.Limits);
        S.nCall = S.nCall + 1;  S.nSat = S.nSat + (abs(raw) > S.Limits);
    case 'stats'
        out = S;
    otherwise
        error('Simscape_Controller_Step:op','Bilinmeyen işlem: %s',op);
end
end
