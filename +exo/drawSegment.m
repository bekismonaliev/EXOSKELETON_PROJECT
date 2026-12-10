
function h = drawSegment(ax,p1,p2,r1,r2,color,alpha)
% DRAWSEGMENT Draw a tapered cylindrical link between two 3-D points.
% p1, p2: endpoints
% r1, r2: endpoint radii
% color: RGB color
% alpha: transparency

p1 = p1(:);
p2 = p2(:);

v = p2-p1;
L = norm(v);

if L < eps
    h = gobjects(0);
    return;
end

% Normalize segment direction
v = v/L;

% Construct two perpendicular vectors
ref = [0;0;1];

if abs(dot(v,ref)) > 0.92
    ref = [0;1;0];
end

u = cross(v,ref);
u = u/norm(u);

w = cross(v,u);
w = w/norm(w);

% Generate cylinder surface
theta = linspace(0,2*pi,32);
t = linspace(0,1,12);

[TH,T] = meshgrid(theta,t);

% Variable radius
R = r1 + (r2-r1).*T;

% Calculate surface coordinates
X = p1(1) + L*T*v(1) + R.*(cos(TH)*u(1) + sin(TH)*w(1));
Y = p1(2) + L*T*v(2) + R.*(cos(TH)*u(2) + sin(TH)*w(2));
Z = p1(3) + L*T*v(3) + R.*(cos(TH)*u(3) + sin(TH)*w(3));

% Draw segment
h = surf(ax,X,Y,Z, ...
    'FaceColor',color, ...
    'EdgeColor','none', ...
    'FaceAlpha',alpha, ...
    'FaceLighting','gouraud');

end
