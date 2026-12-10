function C = defaultConfig
% DEFAULTCONFIG Initial anthropometric and visualization parameters.
% Lengths are in metres, mass in kg, angles in degrees.
C.height = 1.75;
C.mass = 75;
C.pelvisWidth = 0.32;
C.thighLength = 0.245*C.height;
C.shankLength = 0.246*C.height;
C.footLength = 0.152*C.height;
C.exoClearance = 0.020;
C.hipAngleR = 0;
C.kneeAngleR = 0;
C.ankleAngleR = 0;
C.hipAngleL = 0;
C.kneeAngleL = 0;
C.ankleAngleL = 0;
C.showHuman = true;
C.showExo = true;
C.showGround = true;
end
