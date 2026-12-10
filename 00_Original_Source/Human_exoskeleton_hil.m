function Human_exoskeleton_hil
%% ########################################################################
%  DIŞ İSKELET (EXO) SANAL TEST PLATFORMU  -  v2
%  ########################################################################
%  BU DOSYA NE YAPAR?
%    Bir insan modelini (çift bacak + bel + gövde + kollar) ve üzerine takılı
%    mekanik dış iskeleti 3B olarak çizer, farklı hareketlerde oynatır ve
%    basit bir tork / enerji tahmini yapar.
%
%  NASIL ÇALIŞTIRILIR? 
%    MATLAB'da bu dosyanın olduğu klasöre gelin ve komut penceresine yazın:
%        >> exoskeleton_hil_sim
%    Gereksinim: MATLAB R2020b veya üstü. Ek toolbox gerekmez.
%    Dosyayı UTF-8 kaydedin (Türkçe karakterler için).
%
%  KOD HARİTASI (hangi bölüm ne işe yarıyor)
%    BÖLÜM 1  : Genel sabitler ve renkler
%    BÖLÜM 2  : Program değişkenleri + HAREKET PARAMETRELERİ (kolayca değiştirilebilir)
%    BÖLÜM 3  : Kullanıcı arayüzü (butonlar, kutular, grafik alanları)
%    BÖLÜM 4  : Başlatma (ilk çizim + animasyon zamanlayıcısı)
%    BÖLÜM 5  : Arayüz olayları (kullanıcı bir değer değiştirince ne olur)
%    BÖLÜM 6  : Çizim yardımcıları (silindir, küre, kutu çizen küçük araçlar)
%    BÖLÜM 7  : Sahne kurulumu (insan parçaları + exo parçaları oluşturulur)
%    BÖLÜM 8  : HAREKET HESABI (her modda eklem açıları nasıl bulunur)
%    BÖLÜM 9  : Her karede modeli güncelleme (animasyon)
%    BÖLÜM 10 : Tork ve enerji hesabı
%    BÖLÜM 11 : Grafik, tablo ve yazı alanlarının güncellenmesi
%    BÖLÜM 12 : Yerel fonksiyonlar (VÜCUT PARAMETRELERİ, yürüyüş eğrileri, UI araçları)
%
%  EKSEN DÜZENİ: x = ileri, y = sol, z = yukarı. Hareketler x-z düzleminde
%  (sagittal düzlem) olur. Açılar derece cinsindendir.
%  ########################################################################


%% ########################################################################
%  BÖLÜM 1 - GENEL SABİTLER VE RENKLER
%  Kısa bilgi: Çizim kalitesi ve renkler burada. Kodu bilmeyenler sadece
%  renkleri değiştirmek isterse [R G B] (0-1 arası) değerlerini düzenleyebilir.
%  ########################################################################
NS = 22;                         % silindirlerin yüzey kesit sayısı (büyük = daha yuvarlak, yavaş)
[sx_, sy_, sz_] = sphere(12);    % birim küre verisi (eklem/baş çizimi için)
d2r = pi/180;                    % derece -> radyan çevirici

skin   = [0.94 0.78 0.66];       % ten rengi
shirt  = [0.55 0.66 0.82];       % gövde (tişört)
pants  = [0.32 0.37 0.52];       % bacak (pantolon)
shoe   = [0.14 0.14 0.17];       % ayakkabı
metal  = [0.28 0.30 0.34];       % exo metal parçalar
silver = [0.72 0.74 0.78];       % exo iç teleskopik çubuklar
orange = [0.95 0.55 0.10];       % aktüatör (motor) rengi
blue   = [0.20 0.50 0.85];       % exo manşetleri
boxc   = [0.20 0.25 0.35];       % sırt kutusu (batarya/elektronik)


%% ########################################################################
%  BÖLÜM 2 - PROGRAM DEĞİŞKENLERİ VE HAREKET PARAMETRELERİ
%  ########################################################################

% --- 2.1 Hareket modları --------------------------------------------------
modeNames = {'Yürüme','Merdiven çıkma','Merdiven inme','Çömelme','Öne eğilme'};
mode = 1;                        % şu an seçili mod (1..5)

% --- 2.2 HAREKET PARAMETRELERİ (istediğiniz gibi değiştirebilirsiniz) ------
HP = struct();
HP.stance      = 0.6;            % yürüyüşte basma fazının oranı (çevrimin %60'ı)
HP.rise        = 0.17;           % merdiven basamak yüksekliği (m)  [arayüzden de değişir]
HP.tread       = 0.28;           % merdiven basamak derinliği (m)
HP.walkTrunk   = 2;              % yürürken gövdenin öne eğimi (derece)
HP.stairTrunkUp   = 8;           % merdiven çıkarken gövde eğimi (derece)
HP.stairTrunkDown = 4;           % merdiven inerken gövde eğimi (derece)
HP.squatKnee   = 115;            % çömelmede en fazla diz bükülmesi (derece)
HP.squatTilt   = 30;             % çömelmede baldırın öne eğimi (derece)
HP.squatTrunk  = 50;             % çömelmede gövde eğimi (derece)
HP.squatArm    = 85;             % çömelmede kolların öne kalkma açısı (derece)
HP.bendKnee    = 28;             % eğilmede diz bükülmesi (derece)
HP.bendTilt    = 10;             % eğilmede baldır eğimi (derece)
HP.bendTrunk   = 80;             % eğilmede gövde eğimi (derece)
HP.amp         = 1.0;            % çömelme/eğilme genlik çarpanı (1.0 = %100) [arayüzden değişir]
HP.Tdef        = [1.1 1.4 1.4 3.0 3.0];   % her mod için varsayılan çevrim süresi (s)

% --- 2.3 İnsan + exo ölçüleri (D yapısı) -----------------------------------
%  D içinde: boy, kilo, cinsiyet, segment uzunlukları, kalınlıklar, exo boşluğu.
D = anthro(1.75, 75, 1);         % 175 cm, 75 kg, erkek ile başla
D.clr = 0.020;                   % exo ile vücut arasındaki boşluk (m)
D = derived(D);                  % kalınlık ve genişlikleri hesapla

% --- 2.4 Durum değişkenleri ------------------------------------------------
G = struct();  tf = [];  tfT = [];  tq = struct();   % grafik tutamaçları, dönüşümler, tork verisi
phase = 0;                       % hareket fazı (0..1 arası, bir çevrim)
playing = true;                  % animasyon oynuyor mu?
T = HP.Tdef(1);                  % bir çevrimin süresi (s)
assist = 0.6;                    % exo yardım oranı (0..1)
showHuman = true;  showExo = true;
viewDone = false;                % kamera açısı bir kez ayarlansın diye
trunkNow = 0;                    % o anki gövde eğimi (derece)
tm = [];  tClock = tic;  tLast = 0;


%% ########################################################################
%  BÖLÜM 3 - KULLANICI ARAYÜZÜ
%  Kısa bilgi: Sol panel = girişler, sağ üst = 3B görünüm, sağ alt = tork
%  grafiği + ölçü tablosu + sonuç yazıları.
%  ########################################################################
fig  = uifigure('Name','Dış İskelet (Exo) Sanal Test Platformu','Position',[30 30 1320 800]);
fig.CloseRequestFcn = @(~,~)onClose();
root = uigridlayout(fig,[1 2]);
root.ColumnWidth = {340,'1x'};  root.Padding = [6 6 6 6];

% ---- Sol panel (20 satır) ----
left = uigridlayout(root,[20 2]);
left.Layout.Row = 1;  left.Layout.Column = 1;
left.RowHeight = [repmat({28},1,19) {'1x'}];
left.ColumnWidth = {'1.5x','1x'};  left.RowSpacing = 5;  left.Padding = [4 4 4 4];

% 3.1 Vücut ölçüleri girişleri
addHeader(left,1,'VÜCUT ÖLÇÜLERİ (Enter / kutu dışına tıklayınca uygulanır)');
fBoy  = addField(left,2,'Boy (cm)',            D.H*100,        [140 210], @(~,~)runSafe(@onAnthro));
fKilo = addField(left,3,'Kilo (kg)',           D.M,            [35 200],  @(~,~)runSafe(@onAnthro));
addLabel(left,4,'Cinsiyet');
fSex = uidropdown(left,'Items',{'Erkek','Kadın'},'Value','Erkek','ValueChangedFcn',@(~,~)runSafe(@onAnthro));
fSex.Layout.Row = 4;  fSex.Layout.Column = 2;
fLth  = addField(left,5,'Uyluk uzunluğu (cm)', D.Lth*100,      [25 70],   @(~,~)runSafe(@onApply));
fLsh  = addField(left,6,'Baldır uzunluğu (cm)',D.Lsh*100,      [25 70],   @(~,~)runSafe(@onApply));
fLft  = addField(left,7,'Ayak uzunluğu (cm)',  D.Lft*100,      [15 35],   @(~,~)runSafe(@onApply));
fHip  = addField(left,8,'Kalça eklem aralığı (cm)', 2*D.hipHalf*100, [8 35], @(~,~)runSafe(@onApply));
fClr  = addField(left,9,'Exo-vücut boşluğu (mm)',   D.clr*1000, [0 60],   @(~,~)runSafe(@onApply));
bAuto = uibutton(left,'Text','Ölçüleri otomatik hesapla','ButtonPushedFcn',@(~,~)runSafe(@onAnthro));
bAuto.Layout.Row = 10;  bAuto.Layout.Column = 1;
bApply = uibutton(left,'Text','Uygula','FontWeight','bold','ButtonPushedFcn',@(~,~)runSafe(@onApply));
bApply.Layout.Row = 10;  bApply.Layout.Column = 2;

% 3.2 Simülasyon ve hareket girişleri
addHeader(left,11,'HAREKET VE SİMÜLASYON');
addLabel(left,12,'Hareket modu');
dMode = uidropdown(left,'Items',modeNames,'Value',modeNames{1},'ValueChangedFcn',@(~,~)runSafe(@onMode));
dMode.Layout.Row = 12;  dMode.Layout.Column = 2;
addLabel(left,13,'Çevrim süresi (s)');
sT = uislider(left,'Limits',[0.8 6],'Value',T,'MajorTicks',[],'MinorTicks',[],'ValueChangedFcn',@(src,~)runSafe(@()onT(src.Value)));
sT.Layout.Row = 13;  sT.Layout.Column = 2;
addLabel(left,14,'Yardım oranı (%)');
sA = uislider(left,'Limits',[0 100],'Value',assist*100,'MajorTicks',[],'MinorTicks',[],'ValueChangedFcn',@(src,~)runSafe(@()onAssist(src.Value)));
sA.Layout.Row = 14;  sA.Layout.Column = 2;
fRise = addField(left,15,'Basamak yüksekliği (cm)',HP.rise*100,[8 25],@(~,~)runSafe(@onApply));
fAmp  = addField(left,16,'Çömelme/eğilme genliği (%)',100,[30 120],@(~,~)runSafe(@onApply));
cH = uicheckbox(left,'Text','İnsan modelini göster','Value',true,'ValueChangedFcn',@(~,~)runSafe(@onVis));
cH.Layout.Row = 17;  cH.Layout.Column = [1 2];
cE = uicheckbox(left,'Text','Exo (mekanik iskelet) göster','Value',true,'ValueChangedFcn',@(~,~)runSafe(@onVis));
cE.Layout.Row = 18;  cE.Layout.Column = [1 2];
bPlay = uibutton(left,'Text','Durdur','ButtonPushedFcn',@(~,~)runSafe(@onPlay));
bPlay.Layout.Row = 19;  bPlay.Layout.Column = [1 2];
status = uilabel(left,'Text','Hazır.','WordWrap','on','VerticalAlignment','top');
status.Layout.Row = 20;  status.Layout.Column = [1 2];

% ---- Sağ taraf: 3B görünüm + alt panel ----
right = uigridlayout(root,[2 1]);
right.Layout.Row = 1;  right.Layout.Column = 2;  right.RowHeight = {'2.3x','1x'};
ax = uiaxes(right);  ax.Layout.Row = 1;                      % 3B görünüm
bottom = uigridlayout(right,[1 3]);
bottom.Layout.Row = 2;  bottom.ColumnWidth = {'1.2x','1.1x','1x'};
axT = uiaxes(bottom);  axT.Layout.Column = 1;                % tork grafiği
tbl = uitable(bottom,'ColumnName',{'Parametre','İnsan (cm)','Exo (cm)'},'RowName',{});
tbl.Layout.Column = 2;                                       % ölçü tablosu
txt = uitextarea(bottom,'Editable','off');  txt.Layout.Column = 3;   % sonuç yazıları


%% ########################################################################
%  BÖLÜM 4 - BAŞLATMA
%  Kısa bilgi: Önce sahne çizilir, sonra bir zamanlayıcı (timer) her 40 ms'de
%  bir modeli ilerletir. Timer kullanıldığı için arayüz olayları (Enter,
%  tıklama) sorunsuz çalışır ve parametre değişince model hemen güncellenir.
%  ########################################################################
refresh();
tm = timer('ExecutionMode','fixedSpacing','Period',0.04,'BusyMode','drop','TimerFcn',@(~,~)tick());
start(tm);

%% ########################################################################
%  BÖLÜM 5 - ARAYÜZ OLAYLARI (CALLBACK'LER)
%  Kısa bilgi: Kullanıcı bir kutuyu/slider'ı değiştirince burası çalışır.
%  Hepsi sonunda refresh() çağırır; yani sahne yeni ölçülerle yeniden kurulur.
%  ########################################################################

    function runSafe(fcn)
        % Hata olursa programı bozmadan ekranda uyarı gösterir.
        try
            fcn();
        catch ME
            try, uialert(fig,ME.message,'Hata'); catch, disp(ME.message); end
        end
    end

    function onClose()
        % Pencere kapanınca zamanlayıcıyı da temizler.
        try, stop(tm); delete(tm); catch, end
        delete(fig);
    end

    function tick()
        % Timer'ın her çağrısı: fazı ilerlet, modeli çiz.
        if ~isvalid(fig), return; end
        try
            tNow = toc(tClock);  dtk = tNow - tLast;  tLast = tNow;
            if playing
                phase = mod(phase + dtk/T, 1);
                updateFrame();
            end
            drawnow limitrate;
        catch ME
            disp(ME.message);
        end
    end

    function onAnthro()
        % Boy/Kilo/Cinsiyet değişince: segment uzunluklarını antropometriden yeniden hesapla.
        sexIdx = 1 + strcmp(fSex.Value,'Kadın');
        D = anthro(fBoy.Value/100, fKilo.Value, sexIdx);
        fLth.Value = D.Lth*100;  fLsh.Value = D.Lsh*100;
        fLft.Value = D.Lft*100;  fHip.Value = 2*D.hipHalf*100;
        onApply();
    end

    function onApply()
        % Kutulardaki TÜM değerleri okuyup modele uygular (segmentler elle de değiştirilebilir).
        D.H = fBoy.Value/100;  D.M = fKilo.Value;  D.sex = 1 + strcmp(fSex.Value,'Kadın');
        D.hAnk = 0.039*D.H;
        D.Lth = fLth.Value/100;  D.Lsh = fLsh.Value/100;  D.Lft = fLft.Value/100;
        D.hipHalf = fHip.Value/200;  D.clr = fClr.Value/1000;
        HP.rise = fRise.Value/100;   HP.amp = fAmp.Value/100;
        refresh();
    end

    function onMode()
        % Hareket modu değişince: mod numarasını ve varsayılan çevrim süresini ayarla.
        mode = find(strcmp(modeNames,dMode.Value),1);
        T = HP.Tdef(mode);  sT.Value = T;  phase = 0;
        refresh();
    end

    function onT(v)
        T = v;  computeTorques();  drawTorquePlot();  updateMetrics();
    end

    function onAssist(v)
        assist = v/100;  computeTorques();  drawTorquePlot();  updateMetrics();
    end

    function onVis()
        showHuman = cH.Value;  showExo = cE.Value;
        applyVis();  updateFrame();
    end

    function onPlay()
        playing = ~playing;
        if playing, bPlay.Text = 'Durdur'; else, bPlay.Text = 'Oynat'; end
    end

    function applyVis()
        set(G.human,'Visible',onoff(showHuman));
        set(G.exo,'Visible',onoff(showExo));
    end

    function refresh()
        % Ölçüler veya mod değişince her şeyi yeniden kurar ve hesaplar.
        D = derived(D);
        buildScene();
        computeTorques();
        drawTorquePlot();
        updateTable();
        updateMetrics();
        applyVis();
        updateFrame();
        status.Text = sprintf('Güncellendi: Boy %.0f cm, Kilo %.0f kg, VKİ %.1f | Mod: %s', ...
            D.H*100, D.M, D.M/D.H^2, modeNames{mode});
    end


%% ########################################################################
%  BÖLÜM 6 - ÇİZİM YARDIMCILARI
%  Kısa bilgi: Tüm vücut ve exo parçaları 3 temel şekilden yapılır:
%  "tüp" (silindir/koni), "küre" ve "kutu". Burada bu şekilleri oluşturan ve
%  konumlandıran küçük araçlar var.
%  ########################################################################

    function par = parentOf(grp)
        % grp harfi büyükse parça "üst gövde grubuna" (bele göre eğilir), küçükse bacak grubuna bağlanır.
        if isstrprop(grp,'upper'), par = tfT; else, par = tf; end
    end

    function register(h,grp)
        % h/H = insan parçası, e/E = exo parçası. Göster/gizle için listeye eklenir.
        if lower(grp) == 'h', G.human(end+1) = h; else, G.exo(end+1) = h; end
    end

    function h = mkTube(nr,col,alp,grp)
        % Boş bir tüp yüzeyi oluşturur (nr = boyuna halka sayısı).
        Z0 = zeros(nr,NS+1);
        h = surface(Z0,Z0,Z0,'Parent',parentOf(grp),'FaceColor',col,'EdgeColor','none','FaceAlpha',alp, ...
            'FaceLighting','gouraud','AmbientStrength',0.55,'SpecularStrength',0.25);
        register(h,grp);
    end

    function h = mkSph(col,alp,grp)
        Z0 = zeros(size(sx_));
        h = surface(Z0,Z0,Z0,'Parent',parentOf(grp),'FaceColor',col,'EdgeColor','none','FaceAlpha',alp, ...
            'FaceLighting','gouraud','AmbientStrength',0.55,'SpecularStrength',0.25);
        register(h,grp);
    end

    function h = mkBox(col,grp)
        h = patch('Parent',parentOf(grp),'Vertices',zeros(8,3),'Faces',[1 2 3 4;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8], ...
            'FaceColor',col,'EdgeColor',[0.1 0.1 0.12],'FaceLighting','flat');
        register(h,grp);
    end

    function setTube(h,p1,p2,a,b)
        % p1'den p2'ye uzanan tüp. a: yanal yarıçap, b: ön-arka yarıçap (her halka için vektör).
        nr = numel(a);
        t  = linspace(0,1,nr)';
        d  = p2(:)' - p1(:)';  Ln = norm(d);
        if Ln < 1e-9, d = [0 0 -1]; else, d = d/Ln; end
        u = [0 1 0];
        if abs(dot(d,u)) > 0.95, u = [1 0 0]; end
        v = cross(d,u);  v = v/norm(v);
        u = cross(v,d);
        ang = linspace(0,2*pi,NS+1);
        C = p1(:)' + t*(p2(:)' - p1(:)');
        ca = cos(ang);  sa = sin(ang);
        X = C(:,1) + a(:).*ca*u(1) + b(:).*sa*v(1);
        Y = C(:,2) + a(:).*ca*u(2) + b(:).*sa*v(2);
        Z = C(:,3) + a(:).*ca*u(3) + b(:).*sa*v(3);
        set(h,'XData',X,'YData',Y,'ZData',Z);
    end

    function setT2(h,p1,p2,r)
        % Sabit yarıçaplı ince çubuk.
        setTube(h,p1,p2,[r r],[r r]);
    end

    function cyl(h,c,R,len)
        % y ekseni boyunca uzanan, uçları yuvarlatılmış motor/aktüatör silindiri.
        pr = R*[0.35 1 1 1 1 0.35];
        setTube(h,c-[0 len/2 0],c+[0 len/2 0],pr,pr);
    end

    function setSph(h,c,rx,ry,rz)
        set(h,'XData',c(1)+rx*sx_,'YData',c(2)+ry*sy_,'ZData',c(3)+rz*sz_);
    end

    function setBox(h,c,sz)
        V = c + 0.5*sz.*[-1 -1 -1; 1 -1 -1; 1 1 -1; -1 1 -1; -1 -1 1; 1 -1 1; 1 1 1; -1 1 1];
        set(h,'Vertices',V);
    end


%% ########################################################################
%  BÖLÜM 7 - SAHNE KURULUMU
%  Kısa bilgi: Ölçüler veya mod her değiştiğinde çalışır. Zemin/merdiveni,
%  insan parçalarını ve exo parçalarını oluşturur. Parçaların konumu burada
%  değil, BÖLÜM 9'da her karede hesaplanır.
%  Dönüşüm yapısı:  tf (dünyadaki konum)  ->  tfT (bel+gövde, öne eğilir)
%  ########################################################################

    function L = makeLeg()
        % Bir bacağın tüm parçaları: insan (h) + exo (e)
        L.thigh = mkTube(5,pants,0.55,'h');  L.shank = mkTube(5,pants,0.55,'h');
        L.foot  = mkTube(3,shoe,0.95,'h');
        L.sHip  = mkSph(pants,0.55,'h');     L.sKnee = mkSph(pants,0.55,'h');
        L.hipAct = mkTube(6,orange,1,'e');   L.hipBr = mkTube(2,metal,1,'e');   % kalça motoru + bel braketi
        L.thOut = mkTube(2,metal,1,'e');     L.thIn  = mkTube(2,silver,1,'e');  % uyluk teleskopik kol
        L.thCuff = mkTube(2,blue,0.75,'e');  L.thCon = mkTube(2,metal,1,'e');   % uyluk manşeti
        L.knAct = mkTube(6,orange,1,'e');                                        % diz motoru
        L.shOut = mkTube(2,metal,1,'e');     L.shIn  = mkTube(2,silver,1,'e');  % baldır teleskopik kol
        L.shCuff = mkTube(2,blue,0.75,'e');  L.shCon = mkTube(2,metal,1,'e');   % baldır manşeti
        L.ankJ  = mkTube(6,silver,1,'e');    L.ankBr = mkTube(2,metal,1,'e');   % bilek mafsalı
        L.plate = mkTube(3,metal,1,'e');                                         % ayak plakası
    end

    function A = makeArm()
        A.sh = mkSph(shirt,0.75,'H');  A.up = mkTube(2,shirt,0.75,'H');
        A.el = mkSph(skin,0.9,'H');    A.fo = mkTube(2,skin,0.9,'H');
        A.hand = mkSph(skin,0.95,'H');
    end

    function buildScene()
        cla(ax);  hold(ax,'on');
        H = D.H;  s = H/1.75;
        G = struct('human',gobjects(0),'exo',gobjects(0));
        tf  = hgtransform('Parent',ax);          % bütün modelin dünyadaki konumu
        tfT = hgtransform('Parent',tf);          % bel + gövde (kalça ekseni etrafında eğilir)

        % --- 7.1 Zemin veya merdiven ---
        if mode == 2 || mode == 3
            sp = stairParams();
            G.stairs = gobjects(0);
            F = [1 2 3 4;5 6 7 8;1 2 6 5;2 3 7 6;3 4 8 7;4 1 5 8];
            imin = floor((-0.8*H - sp.xo)/sp.Tt) - 1;
            imax = ceil((2*sp.Tt + 0.8*H - sp.xo)/sp.Tt) + 1;
            yy = 0.28*H;
            for i = imin:imax                      % her basamak bir kutu
                x0 = i*sp.Tt - sp.xo;  x1 = x0 + sp.Tt;
                z1 = i*sp.Rs;          z0 = z1 - 2*abs(sp.Rs);
                V = [x0 -yy z0; x1 -yy z0; x1 yy z0; x0 yy z0; x0 -yy z1; x1 -yy z1; x1 yy z1; x0 yy z1];
                G.stairs(end+1) = patch(ax,'Vertices',V,'Faces',F,'FaceColor',[0.72 0.74 0.78], ...
                    'EdgeColor',[0.45 0.47 0.52],'FaceLighting','flat');
            end
        else
            Lx = 0.7*H;  Wy = 0.45*H;  nS = 14;
            patch(ax,'XData',[-Lx Lx Lx -Lx],'YData',[-Wy -Wy Wy Wy],'ZData',[0 0 0 0], ...
                'FaceColor',[0.82 0.85 0.90],'EdgeColor','none');
            G.stripes = gobjects(nS,1);            % yürürken kayan çizgiler (koşu bandı hissi)
            for i = 1:nS
                G.stripes(i) = line(ax,[0 0],[-Wy Wy],[0.001 0.001],'Color',[0.62 0.68 0.78],'LineWidth',1);
            end
            G.spacing = 2*Lx/nS;  G.Lx = Lx;  G.nS = nS;
        end

        % --- 7.2 Üst gövde (insan): karın, göğüs, boyun, baş, kalça küresi ---
        G.abd = mkTube(4,shirt,0.75,'H');  G.chest = mkTube(5,shirt,0.75,'H');
        G.neck = mkTube(2,skin,0.95,'H');  G.head = mkSph(skin,0.95,'H');
        G.pel = mkSph(pants,0.6,'H');
        t4 = linspace(0,1,4)';  t5 = linspace(0,1,5)';
        setTube(G.abd,[0 0 -0.04*H],[0 0 0.12*H], D.aP*(1-0.12*t4), D.bP*(1-0.08*t4));
        a0 = D.aP*0.88;  b0 = D.bP*0.92;
        setTube(G.chest,[0 0 0.12*H],[0 0 0.272*H], a0+(D.aC-a0)*t5.^1.6, b0+(D.bC-b0)*t5);
        setTube(G.neck,[0 0 0.272*H],[0 0 0.35*H],[0.026 0.022]*H*sqrt(D.g),[0.026 0.022]*H*sqrt(D.g));
        setSph(G.head,[0.008*H 0 0.404*H],0.052*H,0.045*H,0.066*H);
        setSph(G.pel,[0 0 -0.012*H],D.aP,D.bP,0.06*H);

        % --- 7.3 Exo'nun sabit parçaları: bel kemeri + sırt kutusu ---
        aB = 0.95*D.aP + 0.015*s;  bB = 0.95*D.bP + 0.015*s;      % kemer, belden biraz geniş
        G.belt = mkTube(2,metal,0.95,'E');
        setTube(G.belt,[0 0 0.03*H],[0 0 0.085*H],[aB aB],[bB bB]);
        G.box = mkBox(boxc,'E');
        setBox(G.box,[-(bB+0.035*s) 0 0.0575*H],[0.07 0.20 0.16]*s);
        G.aB = aB;  G.bB = bB;

        % --- 7.4 Bacaklar ve kollar ---
        G.R = makeLeg();  G.L = makeLeg();
        G.AR = makeArm(); G.AL = makeArm();

        % --- 7.5 Işık ve kamera ---
        try
            light(ax,'Position',[2 -3 4],'Style','infinite');
            light(ax,'Position',[-2 2 1],'Style','infinite','Color',[0.4 0.4 0.5]);
        catch
        end
        ax.DataAspectRatio = [1 1 1];
        ax.XLim = [-0.7 0.7]*H;  ax.YLim = [-0.45 0.45]*H;  ax.ZLim = [0 1.1]*H;
        if ~viewDone, view(ax,[28 14]); viewDone = true; end
        ax.Visible = 'off';
    end


%% ########################################################################
%  BÖLÜM 8 - HAREKET HESABI
%  Kısa bilgi: Her hareket için kalça (h), diz (k) ve bilek (a) açıları,
%  hareketin fazı g (0..1 arası) kullanılarak bulunur.
%    - Yürüme       : hazır yürüyüş eğrileri (BÖLÜM 12'deki gaitAngles)
%    - Merdiven     : ayağın gideceği nokta belirlenir, açılar "ters kinematik"
%                     ile hesaplanır (bacağın iki parçalı kol gibi uzanması)
%    - Çömelme/Eğilme: açılar hareket derinliğine bağlı basit formüllerle bulunur
%  Fazın karşılığı: g=0 -> hareketin başı, g=1 -> bir çevrim tamamlanır.
%  ########################################################################

    function sp = stairParams()
        % Merdiven geometrisi ve yürüyüşün merdivene uyarlanmış sabitleri.
        sp.Tt  = HP.tread;                       % basamak derinliği
        sp.Rs  = HP.rise;                        % basamak yüksekliği (+ çıkış)
        if mode == 3, sp.Rs = -HP.rise; end      % inerken negatif
        sp.off  = D.hAnk + 0.008*D.H;            % bilek ile taban arası (ayakkabı + exo plakası)
        sp.Lleg = D.Lth + D.Lsh;                 % bacak uzunluğu
        sp.xs   = 0.6*sp.Tt;                     % basma süresince ayağın sabit kaldığı x konumu
        sp.P0   = sqrt(max((0.985*sp.Lleg)^2 - (0.6*sp.Tt)^2, 0.01)) - max(0,1.2*sp.Rs);
        sp.xo   = 0.5*sp.Tt - (sp.xs + 0.25*D.Lft);   % basamakları ayağın altına hizalar
    end

    function [h,k,a] = stairAngles(gl)
        % Merdiven için ters kinematik. gl: o bacağın kendi fazı (0..1)
        sp = stairParams();
        u  = min(max((gl-HP.stance)/(1-HP.stance),0),1);      % salınım (havada) fazı ilerlemesi
        sm = @(x) x.^2.*(3-2*x);                                % yumuşak geçiş fonksiyonu
        xf = sp.xs + 2*sp.Tt*sm(min(max((u-0.2)/0.8,0),1));     % ayağın x konumu (iki basamak ilerler)
        zr = 2*sp.Rs*sm(min(u/0.7,1)) + 0.05*(D.H/1.75)*sin(pi*u);   % ayağın yükselmesi + kaldırma payı
        bob = 0.012*(D.H/1.75)*cos(4*pi*gl);                    % kalçanın küçük inip kalkması
        Pa = sp.P0 + 2*sp.Rs*gl + bob;                          % kalça yüksekliği (bileğe göre)
        dx = xf - 2*sp.Tt*gl;                                   % bilek - kalça (x)
        dz = zr - Pa;                                           % bilek - kalça (z)
        e  = -18*d2r*sin(pi*min(max((gl-0.5)/0.2,0),1)) + 8*d2r*sin(pi*min(max((u-0.2)/0.6,0),1));  % ayak eğimi
        [h,k,a] = ik2(dx,dz,e);
    end

    function [h,k,a] = ik2(dx,dz,e)
        % İki parçalı bacak için ters kinematik.
        % Girdi: bileğin kalçaya göre konumu (dx,dz), ayağın yerle açısı e (rad).
        % Çıktı: kalça, diz, bilek açıları (derece).
        L1 = D.Lth;  L2 = D.Lsh;  Lmax = L1 + L2;
        d  = min(sqrt(dx.^2 + dz.^2), 0.999*Lmax);
        c1 = (L1^2 + L2^2 - d.^2)/(2*L1*L2);
        kk = pi - acos(min(max(c1,-1),1));                      % diz bükülmesi
        c2 = (L1^2 + d.^2 - L2^2)./(2*L1*d);
        al = acos(min(max(c2,-1),1));
        hh = atan2(dx,-dz) + al;                                % uyluğun dikeyden öne açısı
        ths = hh - kk;                                          % baldırın mutlak açısı
        h = hh/d2r;  k = kk/d2r;  a = (e - ths)/d2r;
    end

    function [h,k,a,trunk] = legAngles(g,leg)
        % Seçili moda göre bir bacağın açılarını verir. g vektör olabilir.
        % leg: 1 = sağ, 2 = sol. Yürüme/merdivende sol bacak yarım çevrim geridedir.
        gl = g;
        if leg == 2 && mode <= 3, gl = mod(g+0.5,1); end
        switch mode
            case 1                                              % YÜRÜME
                [h,k,a] = gaitAngles(gl);
                trunk = HP.walkTrunk + 0*gl;
            case {2,3}                                          % MERDİVEN ÇIK / İN
                [h,k,a] = stairAngles(gl);
                if mode == 2, trunk = HP.stairTrunkUp + 0*gl; else, trunk = HP.stairTrunkDown + 0*gl; end
            case 4                                              % ÇÖMELME
                sd  = 0.5*(1-cos(2*pi*gl))*HP.amp;              % 0 (ayakta) -> 1 (en aşağı) -> 0
                psi = HP.squatTilt*sd;  k = HP.squatKnee*sd;
                h = k - psi;  a = psi;                          % ayak yerde düz kalır
                trunk = HP.squatTrunk*sd;
            otherwise                                           % ÖNE EĞİLME
                sd  = 0.5*(1-cos(2*pi*gl))*HP.amp;
                psi = HP.bendTilt*sd;  k = HP.bendKnee*sd;
                h = k - psi;  a = psi;
                trunk = HP.bendTrunk*sd;
        end
    end

    function K = legGeom(hd,kd,ad,side)
        % Açılardan eklem konumlarını (kalçaya göre) hesaplar: kalça, diz, bilek, taban.
        h = hd*d2r;  k = kd*d2r;  a = ad*d2r;
        hip  = [0 side*D.hipHalf 0];
        knee = hip + D.Lth*[sin(h) 0 -cos(h)];
        ths  = h - k;
        ank  = knee + D.Lsh*[sin(ths) 0 -cos(ths)];
        e    = ths + a;                                         % ayağın yere göre eğimi
        f = [cos(e) 0 sin(e)];  n = [sin(e) 0 -cos(e)];        % ayak ekseni ve taban yönü
        off = D.hAnk + 0.008*D.H;
        heelS = ank - 0.25*D.Lft*f + off*n;
        toeS  = ank + 0.75*D.Lft*f + off*n;
        K = struct('hip',hip,'knee',knee,'ank',ank,'f',f,'n',n,'hd',hd, ...
                   'zlow',min(heelS(3),toeS(3)));
    end


%% ########################################################################
%  BÖLÜM 9 - HER KAREDE MODELİ GÜNCELLEME (ANİMASYON)
%  Kısa bilgi: Timer her çalıştığında faz ilerler; açılar hesaplanır; insan ve
%  exo parçaları yeni konumlarına taşınır.
%  ########################################################################

    function updateFrame()
        if ~isfield(G,'mkH') || ~isvalid(ax), return; end
        gR = phase;
        if mode <= 3, gL = mod(phase+0.5,1); else, gL = phase; end

        % 9.1 Açılar -> eklem konumları
        [hR,kR,aR,trunk] = legAngles(phase,1);   % sağ bacak
        [hL,kL,aL]       = legAngles(phase,2);   % sol bacak (yürüme/merdivende yarım çevrim geride)
        KR = legGeom(hR,kR,aR,-1);
        KL = legGeom(hL,kL,aL, 1);
        trunkNow = trunk;

        % 9.2 Modelin dünyadaki konumu
        switch mode
            case 1                                              % yürüme: ayaklar yere basacak şekilde yüksekliği ayarla
                px = 0;  pz = -min(KR.zlow,KL.zlow);
            case {2,3}                                          % merdiven: kalça ileri ve yukarı/aşağı ilerler
                sp = stairParams();
                px = 2*sp.Tt*phase;
                pz = sp.off + sp.P0 + 2*sp.Rs*phase + 0.012*(D.H/1.75)*cos(4*pi*phase);
            otherwise                                           % çömelme/eğilme: bilek x=0'da sabit kalır
                px = -KR.ank(1);  pz = -min(KR.zlow,KL.zlow);
        end
        tf.Matrix  = makehgtform('translate',[px 0 pz]);
        tfT.Matrix = makehgtform('yrotate',trunk*d2r);          % gövde kalça ekseninde öne eğilir

        % 9.3 Bacaklar
        drawLeg(G.R,KR,-1,gR);
        drawLeg(G.L,KL, 1,gL);

        % 9.4 Kol açıları (dünyaya göre, derece)
        sdp = 0.5*(1-cos(2*pi*phase))*HP.amp;
        switch mode
            case 1,     awR = 0.55*(KL.hd-10);  awL = 0.55*(KR.hd-10);
            case {2,3}, awR = 0.25*(KL.hd-40);  awL = 0.25*(KR.hd-40);
            case 4,     awR = HP.squatArm*sdp;  awL = awR;
            otherwise,  awR = 5 + 10*sdp;       awL = awR;
        end
        drawArm(G.AR,-1,awR);
        drawArm(G.AL, 1,awL);

        % 9.5 Zemin çizgileri / kamera takibi
        if isfield(G,'stripes')
            if mode == 1, ph = phase; else, ph = 0; end
            for i = 1:G.nS
                x = -G.Lx + mod((i-1)*G.spacing - 0.8*D.H*ph, G.nS*G.spacing);
                set(G.stripes(i),'XData',[x x]);
            end
        end
        if mode == 2 || mode == 3                               % merdivende kamera kişiyi takip eder
            ax.XLim = px + [-0.7 0.7]*D.H;
            ax.ZLim = pz + [-0.62 0.48]*D.H;
        end

        % 9.6 Tork grafiğindeki işaretçiler
        idx = floor(gR*200) + 1;
        set(G.mkH,'XData',gR*100,'YData',tq.hip(idx));
        set(G.mkK,'XData',gR*100,'YData',tq.knee(idx));
    end

    function drawLeg(L,K,side,g)
        % Bir bacağı (insan + exo) güncel eklem konumlarına yerleştirir.
        H = D.H;  s = H/1.75;

        % --- İnsan bacağı ---
        tt = linspace(0,1,5)';
        rt = rTh(D,tt);  rs = rSh(D,tt);
        setTube(L.thigh,K.hip,K.knee,rt,0.95*rt);
        setTube(L.shank,K.knee,K.ank,rs,0.90*rs);
        setSph(L.sHip,K.hip,rTh(D,0)*1.02,rTh(D,0)*1.02,rTh(D,0)*1.02);
        setSph(L.sKnee,K.knee,rTh(D,1)*1.05,rTh(D,1)*1.05,rTh(D,1)*1.05);
        c = K.ank + (D.hAnk - 0.018*H)*K.n;
        setTube(L.foot,c-0.25*D.Lft*K.f,c+0.75*D.Lft*K.f,[0.022 0.029 0.017]*H,[0.016 0.018 0.011]*H);

        if ~showExo, return; end

        % --- Exo bacağı: vücudun dış yanında, boşluk (clr) kadar uzakta ---
        ye = @(r) side*(D.hipHalf + r + D.clr + 0.012*s);       % yanal konum
        yH = ye(rTh(D,0));                                       % kalça hizası
        yS = ye(max(rSh(D,linspace(0,1,21))));                   % diz/baldır hizası (baldır şişkinliğinden dışarıda)
        pH = [K.hip(1)  yH K.hip(3)];
        pK = [K.knee(1) yS K.knee(3)];
        pA = [K.ank(1)  yS K.ank(3)];
        rl = 0.0065*H;  ri = 0.0045*H;

        % kalça aktüatörü + bel kemerine bağlayan braket (kemer gövdeyle birlikte eğilir)
        cyl(L.hipAct,pH,0.030*H,0.060*H);
        th = trunkNow*d2r;
        pB = [0.0575*H*sin(th) side*G.aB 0.0575*H*cos(th)];
        setT2(L.hipBr,pB,pH,0.008*H);

        % uyluk teleskopik kolu + manşeti
        setT2(L.thOut,pH,pH+0.60*(pK-pH),rl);
        setT2(L.thIn, pH+0.45*(pK-pH),pK,ri);
        tc = 0.55;  cen = K.hip + tc*(K.knee-K.hip);
        dd = (K.knee-K.hip)/D.Lth;  rc = rTh(D,tc) + 0.008*s;
        setTube(L.thCuff,cen-0.025*H*dd,cen+0.025*H*dd,[rc rc],[0.95*rTh(D,tc)+0.008*s 0.95*rTh(D,tc)+0.008*s]);
        yl = yH + tc*(yS-yH);
        setT2(L.thCon,[cen(1) yl cen(3)],[cen(1) side*(D.hipHalf+rc) cen(3)],0.005*H);

        % diz aktüatörü
        cyl(L.knAct,pK,0.026*H,0.055*H);

        % baldır teleskopik kolu + manşeti
        setT2(L.shOut,pK,pK+0.60*(pA-pK),rl);
        setT2(L.shIn, pK+0.45*(pA-pK),pA,ri);
        cen = K.knee + 0.5*(K.ank-K.knee);
        dd = (K.ank-K.knee)/D.Lsh;  rc = rSh(D,0.5) + 0.008*s;
        setTube(L.shCuff,cen-0.025*H*dd,cen+0.025*H*dd,[rc rc],[0.9*rSh(D,0.5)+0.008*s 0.9*rSh(D,0.5)+0.008*s]);
        setT2(L.shCon,[cen(1) yS cen(3)],[cen(1) side*(D.hipHalf+rc) cen(3)],0.005*H);

        % bilek mafsalı + ayak plakası
        cyl(L.ankJ,pA,0.014*H,0.030*H);
        q = K.ank + (D.hAnk + 0.004*H)*K.n;
        setT2(L.ankBr,pA,q+[0 side*0.03*H 0],0.008*H);
        setTube(L.plate,q-0.25*D.Lft*K.f,q+0.75*D.Lft*K.f,[0.024 0.034 0.030]*H,[0.004 0.004 0.004]*H);

        % aktüatör rengi: anlık torka göre yeşil (düşük) -> kırmızı (yüksek)
        idx = floor(g*200) + 1;
        rH = min(1,abs(tq.hip(idx))/tq.maxH);  rK = min(1,abs(tq.knee(idx))/tq.maxK);
        L.hipAct.FaceColor = (1-rH)*[0.2 0.7 0.3] + rH*[0.9 0.15 0.1];
        L.knAct.FaceColor  = (1-rK)*[0.2 0.7 0.3] + rK*[0.9 0.15 0.1];
    end

    function drawArm(A,side,awDeg)
        % Kol çizimi. awDeg: kolun DÜNYAYA göre öne açısı. Gövde eğikse kol buna göre düzeltilir.
        H = D.H;  gs = D.g;  ab = 10*d2r;                       % ab: kolların hafif dışa açıklığı
        al = (awDeg + trunkNow)*d2r;                            % gövdeye göre açı
        el = (15 + min(0.8*max(0,awDeg),25))*d2r;               % dirsek bükülmesi
        dirv = @(ang) [sin(ang)*cos(ab) side*sin(ab) -cos(ang)*cos(ab)];
        sh = [0 side*D.aC*0.93 0.268*H];
        pe = sh + 0.186*H*dirv(al);
        be = al + el;
        pw = pe + 0.146*H*dirv(be);
        setSph(A.sh,sh,0.036*H*gs,0.036*H*gs,0.036*H*gs);
        setTube(A.up,sh,pe,0.030*H*gs*[1 0.85],0.030*H*gs*[1 0.85]);
        setSph(A.el,pe,0.025*H*gs,0.025*H*gs,0.025*H*gs);
        setTube(A.fo,pe,pw,0.024*H*gs*[1 0.75],0.024*H*gs*[1 0.75]);
        setSph(A.hand,pw+0.04*H*dirv(be),0.022*H,0.016*H,0.032*H);
    end


%% ########################################################################
%  BÖLÜM 10 - TORK VE ENERJİ HESABI
%  Kısa bilgi: Bir çevrim boyunca kalça ve diz eklemlerinin taşıması gereken
%  tork hesaplanır (bacak parçalarının ağırlığı + eylemsizliği + yerden gelen
%  tepki kuvveti). Exo bunun "yardım oranı" kadarını karşılar. Sonra motor
%  enerjisi tahmin edilir.
%  ÖNEMLİ: Bu basitleştirilmiş bir modeldir (yer tepkisi sadece dikey, gövde
%  kütlesi statik alınır). Proje ilerleyince tam modelle değiştirilmelidir.
%  ########################################################################

    function [w,u] = loadProfile(g)
        % w: bu bacağın taşıdığı vücut ağırlığı oranı, u: basınç merkezinin topuktan ayak ucuna ilerlemesi
        if mode <= 3
            sf = HP.stance;
            w = min(1,g/0.1).*min(1,(sf-g)/0.1);                % basmaya geçiş ve ayrılış
            w(g > sf) = 0;  w = max(w,0);                       % havadayken yük yok
            u = min(max(g/sf,0),1);
        else
            w = 0.5 + 0*g;                                      % iki ayak yerde: ağırlık yarı yarıya
            u = 0.35 + 0*g;
        end
    end

    function computeTorques()
        n = 200;  g = (0:n-1)'/n;  dt = T/n;
        [hd,kd,ad] = legAngles(g,1);
        h = hd*d2r;  k = kd*d2r;  a = ad*d2r;
        ths = h - k;  e = ths + a;

        % eklem ve segment kütle merkezi konumları (kalça orijin)
        Hip = zeros(n,2);
        Kn = D.Lth*[sin(h) -cos(h)];
        An = Kn + D.Lsh*[sin(ths) -cos(ths)];
        f  = [cos(e) sin(e)];  nn = [sin(e) -cos(e)];
        cT = Hip + 0.433*(Kn-Hip);
        cS = Kn  + 0.433*(An-Kn);
        cF = An  + 0.25*D.Lft*f + 0.5*D.hAnk*nn;

        % segment kütleleri ve eylemsizlikleri (Winter oranları)
        mT = 0.100*D.M;  mS = 0.0465*D.M;  mF = 0.0145*D.M;
        IT = mT*(0.323*D.Lth)^2;  IS = mS*(0.302*D.Lsh)^2;  IF = mF*(0.475*D.Lft)^2;

        % açısal hız / ivme / konum ivmesi (periyodik türev)
        dif = @(x) (circshift(x,-1,1) - circshift(x,1,1))/(2*dt);
        wT = dif(h - pi/2);  wS = dif(ths - pi/2);  wF = dif(e);
        aT = dif(wT);  aS = dif(wS);  aF = dif(wF);
        acT = dif(dif(cT));  acS = dif(dif(cS));  acF = dif(dif(cF));

        % bir eklem etrafındaki moment: eylemsizlik + ağırlık etkisi
        mom = @(m,I,al,c,J,ac) I.*al + (c(:,1)-J(:,1)).*m.*(ac(:,2)+9.81) - (c(:,2)-J(:,2)).*m.*ac(:,1);
        Mk = mom(mS,IS,aS,cS,Kn,acS) + mom(mF,IF,aF,cF,Kn,acF);
        Mh = mom(mT,IT,aT,cT,Hip,acT) + mom(mS,IS,aS,cS,Hip,acS) + mom(mF,IF,aF,cF,Hip,acF);

        % yerden gelen dikey tepki kuvvetinin momenti (vücut ağırlığını taşıma)
        [w,u] = loadProfile(g);
        Fz = w*D.M*9.81;
        copx = An(:,1) + ((-0.15 + 0.7*u)*D.Lft).*f(:,1);
        Mk = Mk - (copx - Kn(:,1)).*Fz;
        Mh = Mh - (copx - Hip(:,1)).*Fz;

        % exo yardımı ve güç
        tauH = assist*Mh;  tauK = assist*Mk;
        PmH = tauH.*wT;  PmK = tauK.*(wS-wT);                   % mekanik güç
        Kt = 0.25;  Rm = 0.35;  eta = 0.8;                      % motor sabitleri (VARSAYIM - kendi motorunuzla değiştirin)
        PelH = max(PmH,0)/eta + (tauH/Kt).^2*Rm;                % elektriksel güç = mekanik/verim + bakır kaybı
        PelK = max(PmK,0)/eta + (tauK/Kt).^2*Rm;
        Etot = 2*(sum(PelH)+sum(PelK))*dt;                      % iki bacak, bir çevrim (J)

        tq = struct('g',g,'hip',tauH,'knee',tauK, ...
            'maxH',max(abs(tauH))+eps,'maxK',max(abs(tauK))+eps, ...
            'rmsH',sqrt(mean(tauH.^2)),'rmsK',sqrt(mean(tauK.^2)), ...
            'Wpos',2*(sum(max(PmH,0))+sum(max(PmK,0)))*dt,'Etot',Etot,'Pavg',Etot/T);
    end


%% ########################################################################
%  BÖLÜM 11 - GRAFİK, TABLO VE YAZI ALANLARI
%  Kısa bilgi: Hesap sonuçlarını ekranda gösteren kısım.
%  ########################################################################

    function drawTorquePlot()
        cla(axT);  hold(axT,'on');  grid(axT,'on');
        p1 = plot(axT,tq.g*100,tq.hip,'LineWidth',1.6,'Color',[0.85 0.33 0.10]);
        p2 = plot(axT,tq.g*100,tq.knee,'LineWidth',1.6,'Color',[0 0.45 0.74]);
        G.mkH = plot(axT,0,tq.hip(1),'o','MarkerFaceColor',[0.85 0.33 0.10],'MarkerEdgeColor','none');
        G.mkK = plot(axT,0,tq.knee(1),'o','MarkerFaceColor',[0 0.45 0.74],'MarkerEdgeColor','none');
        xlabel(axT,'Hareket çevrimi (%)');  ylabel(axT,'Aktüatör torku (N·m)');
        title(axT,['Yardım torku (tek bacak) - ' modeNames{mode}]);
        legend(axT,[p1 p2],{'Kalça','Diz'},'Location','best');
        axT.XLim = [0 100];
    end

    function updateMetrics()
        txt.Value = { ...
            sprintf('Mod: %s',modeNames{mode}); ...
            sprintf('Boy %.0f cm | Kilo %.0f kg | VKİ %.1f',D.H*100,D.M,D.M/D.H^2); ...
            sprintf('Çevrim süresi: %.2f s | Yardım: %%%.0f',T,assist*100); ...
            sprintf('Tepe tork: kalça %.1f / diz %.1f N·m',tq.maxH,tq.maxK); ...
            sprintf('RMS tork: kalça %.1f / diz %.1f N·m',tq.rmsH,tq.rmsK); ...
            sprintf('Mekanik iş (2 bacak): %.1f J/çevrim',tq.Wpos); ...
            sprintf('Elektriksel enerji: %.1f J/çevrim',tq.Etot); ...
            sprintf('Ortalama güç: %.1f W',tq.Pavg); ...
            sprintf('100 Wh bataryada ≈ %.1f saat',100/max(tq.Pavg,1e-6)); ...
            ''; ...
            'Not: Tork modeli basitleştirilmiştir;'; ...
            'HIL aşamasında tam modelle değişmeli.'};
    end

    function updateTable()
        s = D.H/1.75;
        yH = D.hipHalf + rTh(D,0) + D.clr + 0.012*s;
        rcT = rTh(D,0.55) + 0.008*s;  rcS = rSh(D,0.5) + 0.008*s;
        f1 = @(x) sprintf('%.1f',x*100);
        tbl.Data = { ...
            'Boy',                    f1(D.H),          '-'; ...
            'Uyluk / uyluk kolu',     f1(D.Lth),        f1(D.Lth); ...
            'Baldır / baldır kolu',   f1(D.Lsh),        f1(D.Lsh); ...
            'Ayak / taban plakası',   f1(D.Lft),        f1(D.Lft); ...
            'Kalça eklem aralığı',    f1(2*D.hipHalf),  f1(2*yH); ...
            'Bel genişliği / kemer',  f1(2*D.aP),       f1(2*G.aB); ...
            'Uyluk çapı / manşet',    f1(2*rTh(D,0.55)),f1(2*rcT); ...
            'Baldır çapı / manşet',   f1(2*rSh(D,0.5)), f1(2*rcS)};
    end

end   % ---- ana fonksiyon sonu ----


%% ########################################################################
%  BÖLÜM 12 - YEREL FONKSİYONLAR
%  ########################################################################

% ------------------------------------------------------------------------
%  12.1  VÜCUT PARAMETRELERİ
%  Kısa bilgi: Boydan segment uzunlukları, kilo/cinsiyetten kalınlıklar
%  hesaplanır. Exo ölçüleri bu değerlere göre otomatik oluşur.
% ------------------------------------------------------------------------
function D = anthro(H,M,sex)
% Winter (2009) segment oranları. H: boy (m), M: kilo (kg), sex: 1 erkek, 2 kadın
D.H = H;  D.M = M;  D.sex = sex;
D.Lth = 0.245*H;                         % uyluk (kalça-diz) uzunluğu
D.Lsh = 0.246*H;                         % baldır (diz-bilek) uzunluğu
D.Lft = 0.152*H;                         % ayak uzunluğu
D.hAnk = 0.039*H;                        % bilek yüksekliği (yerden)
D.hipHalf = 0.052*H*(1 + 0.04*(sex==2)); % kalça eklemi ile orta hat arası mesafe
end

function D = derived(D)
% Kilo (VKİ) ve cinsiyete bağlı kalınlıklar. Segment uzunluklarına dokunmaz.
H = D.H;
bmi = D.M/H^2;
g = min(max(sqrt(bmi/22),0.78),1.5);     % kalınlık çarpanı (kilolu = kalın)
if D.sex == 1, shF = 1.00; hpF = 1.00; else, shF = 0.92; hpF = 1.06; end
D.g = g;
D.rThTop = 0.050*H*g*(1+0.05*(D.sex==2));   % uyluk üst yarıçapı
D.rKn    = 0.031*H*g;                       % diz yarıçapı
D.rAnk   = 0.019*H*sqrt(g);                 % bilek yarıçapı
D.aP = 0.088*H*hpF*g;   D.bP = 0.060*H*g;   % bel/kalça yarı genişlik, yarı derinlik
D.aC = 0.125*H*shF*(0.85+0.15*g);           % omuz/göğüs yarı genişliği
D.bC = 0.072*H*g;                           % göğüs yarı derinliği
end

function r = rTh(D,t)
% Uyluk yarıçapı (t=0 kalça, t=1 diz)
r = D.rThTop + (D.rKn - D.rThTop).*t;
end

function r = rSh(D,t)
% Baldır yarıçapı (t=0 diz, t=1 bilek), ortada baldır şişkinliği var
r = D.rKn + (D.rAnk - D.rKn).*t + 0.012*D.H*D.g*sin(pi*t);
end

% ------------------------------------------------------------------------
%  12.2  YÜRÜYÜŞ EĞRİLERİ
%  Kısa bilgi: Normal yürüyüşün kalça/diz/bilek açıları, faza (0..1) bağlı
%  basit eğrilerle (Gauss tepeleri) taklit edilir. g=0 topuk vuruşudur.
% ------------------------------------------------------------------------
function [h,k,a] = gaitAngles(g)
wr = @(c) mod(g-c+0.5,1) - 0.5;          % faz farkı (çevrimsel)
h = 10 + 20*cos(2*pi*g);                                                        % kalça fleksiyonu
k = 4 + 14*exp(-(wr(0.13)/0.07).^2) + 56*exp(-(wr(0.72)/0.09).^2);              % diz fleksiyonu
a = 1 - 7*exp(-(wr(0.08)/0.05).^2) + 8*exp(-(wr(0.38)/0.14).^2) ...
      - 17*exp(-(wr(0.64)/0.06).^2);                                            % bilek dorsifleksiyonu
end

% ------------------------------------------------------------------------
%  12.3  ARAYÜZ ARAÇLARI
%  Kısa bilgi: Sol paneldeki etiket ve giriş kutularını kısaca oluşturur.
% ------------------------------------------------------------------------
function addHeader(parent,row,str)
l = uilabel(parent,'Text',str,'FontWeight','bold');
l.Layout.Row = row;  l.Layout.Column = [1 2];
end

function addLabel(parent,row,str)
l = uilabel(parent,'Text',str);
l.Layout.Row = row;  l.Layout.Column = 1;
end

function f = addField(parent,row,str,val,lim,cb)
addLabel(parent,row,str);
f = uieditfield(parent,'numeric','Value',val,'Limits',lim,'ValueChangedFcn',cb);
f.Layout.Row = row;  f.Layout.Column = 2;
end

function s = onoff(tf)
if tf, s = 'on'; else, s = 'off'; end
end
