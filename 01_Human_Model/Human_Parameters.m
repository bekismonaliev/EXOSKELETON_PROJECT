function D = Human_Parameters(height_m,mass_kg,varargin)
% Anthropometric approximation. Winter-style segment fractions are estimates,
% not subject-specific clinical measurements. Lengths are user-overridable.
p=inputParser; addParameter(p,'Sex','Male'); addParameter(p,'RightThigh',[]);
addParameter(p,'LeftThigh',[]); addParameter(p,'RightShank',[]);
addParameter(p,'LeftShank',[]); addParameter(p,'RightFoot',[]);
addParameter(p,'LeftFoot',[]); addParameter(p,'PelvisWidth',[]);
parse(p,varargin{:}); o=p.Results;
validateattributes(height_m,{'numeric'},{'scalar','finite','>',0.9,'<',2.2});
validateattributes(mass_kg,{'numeric'},{'scalar','finite','>',25,'<',250});
female=strcmpi(o.Sex,'Female')||strcmpi(o.Sex,'Kadın');
D=struct('Height',height_m,'Mass',mass_kg,'Sex',char(o.Sex));
D.ThighR=pick(o.RightThigh,.245*height_m); D.ThighL=pick(o.LeftThigh,D.ThighR);
D.ShankR=pick(o.RightShank,.246*height_m); D.ShankL=pick(o.LeftShank,D.ShankR);
D.FootR=pick(o.RightFoot,.152*height_m); D.FootL=pick(o.LeftFoot,D.FootR);
D.PelvisWidth=pick(o.PelvisWidth,.104*height_m*(1+0.04*female));
D.AnkleHeight=.039*height_m;
D.SegmentMass=struct('Thigh',.100*mass_kg,'Shank',.0465*mass_kg,'Foot',.0145*mass_kg);
D.COMFraction=struct('Thigh',.433,'Shank',.433,'Foot',.5);
D.Inertia=struct('Thigh',D.SegmentMass.Thigh*(.323*mean([D.ThighR D.ThighL]))^2, ...
 'Shank',D.SegmentMass.Shank*(.302*mean([D.ShankR D.ShankL]))^2, ...
 'Foot',D.SegmentMass.Foot*(.475*mean([D.FootR D.FootL]))^2);
D.BMI=mass_kg/height_m^2;
D.ValidationWarnings={};
if abs(D.ThighR-D.ThighL)>.08, D.ValidationWarnings{end+1}='Belirgin sağ-sol uyluk uzunluk farkı.'; end
end
function v=pick(x,def),if isempty(x),v=def;else,v=x;end;validateattributes(v,{'numeric'},{'scalar','finite','>',.05,'<',.9});end
