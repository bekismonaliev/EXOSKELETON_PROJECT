
function launch
% LAUNCH Interactive bilateral lower-limb exoskeleton with gait animation.

C0 = exo.defaultConfig();

fig = uifigure('Name','EXOSKELETON V2 | Alt Uzuv Sanal Modeli', ...
    'Position',[80 60 1450 850], 'Color',[0.96 0.97 0.99]);

% Main layout
main = uigridlayout(fig,[1 2]);
main.ColumnWidth = {360,'1x'};
main.Padding = [12 12 12 12];
main.ColumnSpacing = 12;

panel = uipanel(main,'Title','Kullanıcı ve Model Parametreleri', ...
    'FontWeight','bold');
panel.Layout.Row = 1;
panel.Layout.Column = 1;

% Increased row count for animation controls
pg = uigridlayout(panel,[27 2]);
pg.ColumnWidth = {'1.2x','1x'};
pg.RowHeight = repmat({26},1,27);
pg.Padding = [8 8 8 8];
pg.RowSpacing = 5;

right = uigridlayout(main,[2 1]);
right.Layout.Row = 1;
right.Layout.Column = 2;
right.RowHeight = {'3x','1x'};

ax = uiaxes(right);
ax.Layout.Row = 1;
ax.Box = 'on';
ax.XGrid = 'on';
ax.YGrid = 'on';
ax.ZGrid = 'on';
ax.DataAspectRatio = [1 1 1];
xlabel(ax,'X – ileri (m)');
ylabel(ax,'Y – sol (m)');
zlabel(ax,'Z – yukarı (m)');
view(ax,35,18);

info = uitextarea(right,'Editable','off','FontName','Consolas');
info.Layout.Row = 2;
info.Value = {'Model hazır. Parametreleri değiştirip "Modeli Güncelle" düğmesine basın.'};

% Anthropometry
addHeader(pg,1,'İNSAN ÖLÇÜLERİ');

fHeight = addNum(pg,2,'Boy (m)',C0.height,[1.2 2.2]);
fMass = addNum(pg,3,'Kütle (kg)',C0.mass,[30 200]);
fPelvis = addNum(pg,4,'Pelvis genişliği (m)',C0.pelvisWidth,[0.20 0.50]);
fThigh = addNum(pg,5,'Uyluk uzunluğu (m)',C0.thighLength,[0.25 0.70]);
fShank = addNum(pg,6,'Baldır uzunluğu (m)',C0.shankLength,[0.25 0.70]);
fFoot = addNum(pg,7,'Ayak uzunluğu (m)',C0.footLength,[0.15 0.35]);
fGap = addNum(pg,8,'Exo boşluğu (m)',C0.exoClearance,[0 0.06]);

% Right leg
addHeader(pg,9,'SAĞ BACAK EKLEM AÇILARI');
fHipR = addNum(pg,10,'Kalça (°)',0,[-120 120]);
fKneeR = addNum(pg,11,'Diz (°)',0,[-120 120]);
fAnkleR = addNum(pg,12,'Ayak bileği (°)',0,[-120 120]);

% Left leg
addHeader(pg,13,'SOL BACAK EKLEM AÇILARI');
fHipL = addNum(pg,14,'Kalça (°)',0,[-120 120]);
fKneeL = addNum(pg,15,'Diz (°)',0,[-120 120]);
fAnkleL = addNum(pg,16,'Ayak bileği (°)',0,[-120 120]);

% Visibility
addHeader(pg,17,'GÖRÜNÜM');

cHuman = uicheckbox(pg,'Text','İnsan modelini göster','Value',true);
cHuman.Layout.Row = 18;
cHuman.Layout.Column = [1 2];

cExo = uicheckbox(pg,'Text','Dış iskeleti göster','Value',true);
cExo.Layout.Row = 19;
cExo.Layout.Column = [1 2];

cGround = uicheckbox(pg,'Text','Zemini göster','Value',true);
cGround.Layout.Row = 20;
cGround.Layout.Column = [1 2];

% Manual update
btn = uibutton(pg,'push','Text','MODELİ GÜNCELLE', ...
    'FontWeight','bold', ...
    'ButtonPushedFcn',@(~,~)refreshModel());
btn.Layout.Row = 21;
btn.Layout.Column = [1 2];

resetBtn = uibutton(pg,'push','Text','Varsayılan ölçülere dön', ...
    'ButtonPushedFcn',@(~,~)resetValues());
resetBtn.Layout.Row = 22;
resetBtn.Layout.Column = [1 2];

% Animation controls
startBtn = uibutton(pg,'push','Text','YÜRÜMEYİ BAŞLAT', ...
    'FontWeight','bold', ...
    'BackgroundColor',[0.78 0.91 0.80], ...
    'ButtonPushedFcn',@(~,~)startAnimation());
startBtn.Layout.Row = 23;
startBtn.Layout.Column = [1 2];

stopBtn = uibutton(pg,'push','Text','ANİMASYONU DURDUR', ...
    'FontWeight','bold', ...
    'BackgroundColor',[0.95 0.82 0.80], ...
    'ButtonPushedFcn',@(~,~)stopAnimation());
stopBtn.Layout.Row = 24;
stopBtn.Layout.Column = [1 2];

note = uitextarea(pg,'Editable','off','Value',{ ...
    'Not: Bu sürüm geometrik/kinematik önizlemedir.', ...
    'Yürüme hareketi örnek sinüzoidal profildir.', ...
    'Henüz Simscape dinamiği veya temas kuvveti yoktur.', ...
    'Biyomekanik doğrulama gerektirir.'});
note.Layout.Row = [25 27];
note.Layout.Column = [1 2];

% Animation state
phase = 0;
isAnimating = false;
dt = 0.05;
gaitFrequency = 0.8;

gaitTimer = timer( ...
    'ExecutionMode','fixedSpacing', ...
    'Period',dt, ...
    'BusyMode','drop', ...
    'TimerFcn',@(~,~)animationStep());

% Initial model
refreshModel();

% Close-window cleanup
fig.CloseRequestFcn = @(~,~)closeApp();

    function C = readConfig()
        C = exo.defaultConfig();

        C.height = fHeight.Value;
        C.mass = fMass.Value;
        C.pelvisWidth = fPelvis.Value;
        C.thighLength = fThigh.Value;
        C.shankLength = fShank.Value;
        C.footLength = fFoot.Value;
        C.exoClearance = fGap.Value;

        C.hipAngleR = fHipR.Value;
        C.kneeAngleR = fKneeR.Value;
        C.ankleAngleR = fAnkleR.Value;

        C.hipAngleL = fHipL.Value;
        C.kneeAngleL = fKneeL.Value;
        C.ankleAngleL = fAnkleL.Value;

        C.showHuman = cHuman.Value;
        C.showExo = cExo.Value;
        C.showGround = cGround.Value;

        C = exo.validateConfig(C);
    end

    function refreshModel()
        try
            C = readConfig();
            cla(ax);

            metrics = exo.renderModel(ax,C);

            info.Value = {
                'MODEL DURUMU: Geometrik önizleme oluşturuldu'
                sprintf('Boy: %.2f m | Kütle: %.1f kg',C.height,C.mass)
                sprintf('Pelvis genişliği: %.3f m',C.pelvisWidth)
                sprintf('Uyluk / baldır: %.3f / %.3f m', ...
                    C.thighLength,C.shankLength)
                sprintf('Ayak: %.3f m | Exo boşluğu: %.3f m', ...
                    C.footLength,C.exoClearance)
                sprintf('Sağ kalça/diz/bilek: %.1f / %.1f / %.1f°', ...
                    C.hipAngleR,C.kneeAngleR,C.ankleAngleR)
                sprintf('Sol kalça/diz/bilek: %.1f / %.1f / %.1f°', ...
                    C.hipAngleL,C.kneeAngleL,C.ankleAngleL)
                sprintf('Pelvis referans yüksekliği: %.3f m', ...
                    metrics.hipHeight)
                ' '
                'Segment kütleleri başlangıç varsayımıdır.'
                'Bu model henüz dinamik olarak doğrulanmamıştır.'
            };

        catch ME
            uialert(fig,ME.message,'Parametre veya model hatası');
        end
    end

    function startAnimation()
        if isAnimating
            return;
        end

        phase = 0;
        isAnimating = true;

        % Prevent duplicate timer starts
        if strcmp(gaitTimer.Running,'off')
            start(gaitTimer);
        end

        info.Value = {'YÜRÜME ANİMASYONU ÇALIŞIYOR'; ...
            'Örnek hareket profili kullanılıyor.'};
    end

    function stopAnimation()
        isAnimating = false;

        if isvalid(gaitTimer) && strcmp(gaitTimer.Running,'on')
            stop(gaitTimer);
        end

        % Keep the last displayed pose
        info.Value = {'ANİMASYON DURDURULDU'; ...
            'Son eklem pozisyonları ekranda tutuldu.'};
    end


    function animationStep()
        if ~isvalid(fig) || ~isAnimating
            return;
        end

        try
            % Advance the gait cycle
            phase = mod(phase + 2*pi*gaitFrequency*dt,2*pi);

            % Opposite phases for right and left legs
            phaseR = mod(phase/(2*pi),1);
            phaseL = mod(phaseR+0.5,1);

            % Calculate gait angles and foot lift
            [hipR,kneeR,ankleR,liftR] = gaitProfile(phaseR);
            [hipL,kneeL,ankleL,liftL] = gaitProfile(phaseL);

            % Update angle fields
            fHipR.Value = hipR;
            fKneeR.Value = kneeR;
            fAnkleR.Value = ankleR;

            fHipL.Value = hipL;
            fKneeL.Value = kneeL;
            fAnkleL.Value = ankleL;

            % Read configuration and add foot lift
            C = readConfig();
            C.footLiftR = liftR;
            C.footLiftL = liftL;

            % Redraw model
            cla(ax);
            exo.renderModel(ax,C);

            info.Value = {
                'YÜRÜME ANİMASYONU ÇALIŞIYOR'
                sprintf('Döngü frekansı: %.2f Hz',gaitFrequency)
                sprintf('Sağ bacak fazı: %.0f %%',100*phaseR)
                sprintf('Sol bacak fazı: %.0f %%',100*phaseL)
                sprintf('Sağ ayak yükselmesi: %.3f m',liftR)
                sprintf('Sol ayak yükselmesi: %.3f m',liftL)
                ' '
                'Basma ve salinim fazlari kullaniliyor.'
                'Bu model kinematik bir yaklasimdir.'
                };

        catch ME
            stopAnimation();
            uialert(fig,ME.message,'Animasyon hatası');
        end
    end

    function [hip,knee,ankle,lift] = gaitProfile(p)
        % p is normalized gait phase: 0 to 1
        % 0-60 percent: stance
        % 60-100 percent: swing

        stanceEnd = 0.60;

        % Hip angle: smooth periodic movement
        hip = 20*cos(2*pi*p);

        if p >= stanceEnd
            % Swing phase
            s = (p-stanceEnd)/(1-stanceEnd);

            % Smooth knee flexion and extension
            knee = 5 + 45*sin(pi*s);

            % Foot rises during swing
            lift = 0.09*sin(pi*s);

            % Ankle movement during swing
            ankle = -8*cos(2*pi*s);
        else
            % Stance phase
            s = p/stanceEnd;

            knee = 5 + 5*sin(pi*s);
            lift = 0;

            ankle = 8*sin(2*pi*s);
        end
    end

    function resetValues()
        stopAnimation();

        fHeight.Value = C0.height;
        fMass.Value = C0.mass;
        fPelvis.Value = C0.pelvisWidth;
        fThigh.Value = C0.thighLength;
        fShank.Value = C0.shankLength;
        fFoot.Value = C0.footLength;
        fGap.Value = C0.exoClearance;

        fHipR.Value = 0;
        fKneeR.Value = 0;
        fAnkleR.Value = 0;

        fHipL.Value = 0;
        fKneeL.Value = 0;
        fAnkleL.Value = 0;

        cHuman.Value = true;
        cExo.Value = true;
        cGround.Value = true;

        phase = 0;
        refreshModel();
    end

    function closeApp()
        isAnimating = false;

        if isvalid(gaitTimer)
            if strcmp(gaitTimer.Running,'on')
                stop(gaitTimer);
            end
            delete(gaitTimer);
        end

        delete(fig);
    end
end

function addHeader(parent,row,str)
l = uilabel(parent,'Text',str, ...
    'FontWeight','bold', ...
    'FontColor',[0.10 0.25 0.42]);
l.Layout.Row = row;
l.Layout.Column = [1 2];
end

function f = addNum(parent,row,str,val,limits)
l = uilabel(parent,'Text',str);
l.Layout.Row = row;
l.Layout.Column = 1;

f = uieditfield(parent,'numeric', ...
    'Value',val, ...
    'Limits',limits);
f.Layout.Row = row;
f.Layout.Column = 2;
end
