function h = drawRing(ax,center,semiAxes,tubeRadius,color,n)
% DRAWRING Draw an elliptical belt/cuff ring in a horizontal plane.
if nargin < 6, n = 24; end
theta = linspace(0,2*pi,n+1);
x = center(1)+semiAxes(1)*cos(theta);
y = center(2)+semiAxes(2)*sin(theta);
z = center(3)+zeros(size(theta));
h = plot3(ax,x,y,z,'Color',color,'LineWidth',max(2,round(100*tubeRadius)));
end
