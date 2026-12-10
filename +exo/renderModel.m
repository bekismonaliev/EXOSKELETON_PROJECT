function metrics = renderModel(ax,C)
% RENDERMODEL Draw pelvis, bilateral lower limbs and exoskeleton.
% Coordinate convention: X forward, Y left, Z upward. Angles are degrees.
H = C.height;
% Pelvis height based on leg lengths and neutral foot offset
hipZ = C.thighLength + C.shankLength + 0.035*H;
hipHalf = C.pelvisWidth/2;
sideData = { ...
    struct('name','Sağ','side',-1,'hip',C.hipAngleR,'knee',C.kneeAngleR,'ankle',C.ankleAngleR), ...
    struct('name','Sol','side', 1,'hip',C.hipAngleL,'knee',C.kneeAngleL,'ankle',C.ankleAngleL)};

hold(ax,'on');
if C.showGround
    patch(ax,[-0.75 0.75 0.75 -0.75],[-0.65 -0.65 0.65 0.65],[0 0 0 0], ...
        [0.88 0.90 0.93],'EdgeColor','none','FaceAlpha',0.8);
end

% Pelvis reference volume: rounded ellipsoid, no torso/arms.
if C.showHuman
    exo.drawEllipsoid(ax,[0 0 hipZ],[0.105*H 0.5*C.pelvisWidth 0.075*H],[0.78 0.48 0.38],0.95);
end

% Exoskeleton waist belt, as an elliptical ring.
if C.showExo
    exo.drawRing(ax,[0 0 hipZ+0.005],[0.125*H 0.5*C.pelvisWidth+0.018],0.035*H,[0.24 0.27 0.31],24);
    % Rear equipment plate is deliberately omitted from this lower-limb prototype.
end

for n = 1:2
    S = sideData{n};
    yHip = S.side*hipHalf;
    hip = [0 yHip hipZ];

    h = deg2rad(S.hip);
    k = deg2rad(S.knee);
    a = deg2rad(S.ankle);

    thighVec = [sin(h) 0 -cos(h)]*C.thighLength;
    % Swing foot lift supplied by gait animation
    footLift = 0;

    if strcmp(S.name,'Sağ') && isfield(C,'footLiftR')
        footLift = C.footLiftR;
    elseif strcmp(S.name,'Sol') && isfield(C,'footLiftL')
        footLift = C.footLiftL;
    end

    % Slightly distribute foot lift along the leg
    knee = hip + thighVec + [0 0 0.35*footLift];

    shankAbs = h-k;
    shankVec = [sin(shankAbs) 0 -cos(shankAbs)]*C.shankLength;

    ankle = knee + shankVec + [0 0 0.65*footLift];
    footAbs = shankAbs+a;
    footDir = [cos(footAbs) 0 sin(footAbs)];
    heel = ankle - 0.25*C.footLength*footDir + [0 0 -0.035*H];
    toe = ankle + 0.75*C.footLength*footDir + [0 0 -0.035*H];

    % Human segments and joints.
    if C.showHuman
        exo.drawSegment(ax,hip,knee,0.075*H,0.060*H,[0.34 0.39 0.52],0.92);
        exo.drawSegment(ax,knee,ankle,0.052*H,0.045*H,[0.34 0.39 0.52],0.92);
        exo.drawEllipsoid(ax,hip,[0.055 0.050 0.055],[0.78 0.48 0.38],1);
        exo.drawEllipsoid(ax,knee,[0.043 0.043 0.043],[0.78 0.48 0.38],1);
        exo.drawEllipsoid(ax,ankle,[0.030 0.030 0.030],[0.78 0.48 0.38],1);
        exo.drawSegment(ax,heel,toe,0.035*H,0.020*H,[0.12 0.13 0.16],1);
    end

    % Exoskeleton rails are placed laterally outside each leg.
    if C.showExo
        yOffset = S.side*(C.exoClearance+0.075*H);
        pH = hip + [0 yOffset 0];
        pK = knee + [0 yOffset 0];
        pA = ankle + [0 yOffset 0];

        % Waist-to-hip bracket and hip actuator.
        exo.drawSegment(ax,[0 S.side*(hipHalf+0.015) hipZ+0.005],pH,0.014,0.014,[0.25 0.28 0.32],1);
        exo.drawSegment(ax,pH+[-0.025 0 0],pH+[0.025 0 0],0.030,0.030,[0.92 0.43 0.10],1);

        % Thigh rail and upper cuff.
        exo.drawSegment(ax,pH,pK,0.012,0.012,[0.25 0.28 0.32],1);
        exo.drawRing(ax,(pH+pK)/2,[0.075*H 0.050*H],0.018,[0.15 0.43 0.75],20);

        % Knee actuator and shank rail.
        exo.drawSegment(ax,pK+[-0.022 0 0],pK+[0.022 0 0],0.026,0.026,[0.92 0.43 0.10],1);
        exo.drawSegment(ax,pK,pA,0.010,0.010,[0.25 0.28 0.32],1);
        exo.drawRing(ax,(pK+pA)/2,[0.052*H 0.042*H],0.016,[0.15 0.43 0.75],20);

        % Ankle link and foot plate.
        exo.drawSegment(ax,pA,ankle+[0 S.side*0.025 -0.025],0.009,0.009,[0.65 0.68 0.72],1);
        plateHeel = heel+[0 yOffset 0.012];
        plateToe = toe+[0 yOffset 0.012];
        exo.drawSegment(ax,plateHeel,plateToe,0.012,0.009,[0.25 0.28 0.32],1);
    end
end

axis(ax,'equal');
xlim(ax,[-0.55 0.55]);
ylim(ax,[-0.55 0.55]);
zlim(ax,[0 max(1.05*H,1.2)]);
view(ax,35,18);
grid(ax,'on');
xlabel(ax,'X – ileri (m)'); ylabel(ax,'Y – sol (m)'); zlabel(ax,'Z – yukarı (m)');
title(ax,'Bel ve çift alt uzuv dış iskeleti – geometrik önizleme');
hold(ax,'off');
metrics.hipHeight = hipZ;
end
