function h = drawEllipsoid(ax,center,radii,color,alpha)
% DRAWELLIPSOID Draw an ellipsoid centered at [x y z].
[x,y,z] = sphere(18);
h = surf(ax,center(1)+radii(1)*x,center(2)+radii(2)*y, ...
    center(3)+radii(3)*z,'FaceColor',color,'EdgeColor','none', ...
    'FaceAlpha',alpha);
end
