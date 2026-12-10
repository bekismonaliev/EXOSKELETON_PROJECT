function [segNames, segOf] = Human_Mesh_Segments(jn, par)
%HUMAN_MESH_SEGMENTS  MakeHuman "Default no toes" eklemlerini simülasyon segmentlerine eşler (10.12.2026).
%   Eşleme (kullanıcı planı):
%     root, pelvis_L/R, spine05               -> pelvis
%     spine04, spine03                         -> gövde alt (gövde eğiminin yarısı)
%     spine02, spine01, breast, clavicle, shoulder01, neck, head ve tüm yüz kemikleri
%                                              -> gövde üst (yüz kemikleri bind pose'da sabit)
%     upperleg01/02 -> uyluk (kalça eklemi), lowerleg01/02 -> baldır (diz), foot, toe -> ayak (bilek)
%     upperarm01/02 -> üst kol, lowerarm01/02, wrist, el/parmak -> ön kol   (kollar yalnız görsel)
%   Kurala uymayan eklem ebeveyninin segmentini alır.
segNames = {'pelvis','spineLow','spineUp','thigh_R','shank_R','foot_R','thigh_L','shank_L','foot_L', ...
            'upperarm_R','forearm_R','upperarm_L','forearm_L'};
rules = { ...
    '^(root|pelvis_[LR]|spine05)$',                 'pelvis'
    '^(spine04|spine03)$',                          'spineLow'
    '^(spine02|spine01|breast_.|clavicle_.|shoulder01_.|neck0\d|head)$', 'spineUp'
    '^upperleg0[12]_R$', 'thigh_R'
    '^upperleg0[12]_L$', 'thigh_L'
    '^lowerleg0[12]_R$', 'shank_R'
    '^lowerleg0[12]_L$', 'shank_L'
    '^(foot|toe.*)_R$',  'foot_R'
    '^(foot|toe.*)_L$',  'foot_L'
    '^upperarm0[12]_R$', 'upperarm_R'
    '^upperarm0[12]_L$', 'upperarm_L'
    '^(lowerarm0[12]|wrist|metacarpal\d|finger.*)_R$', 'forearm_R'
    '^(lowerarm0[12]|wrist|metacarpal\d|finger.*)_L$', 'forearm_L'};
segOf = zeros(numel(jn),1);
for j = 1:numel(jn)                       % hiyerarşi sırası: ebeveyn önce gelir
    for r = 1:size(rules,1)
        if ~isempty(regexp(jn{j}, rules{r,1}, 'once'))
            segOf(j) = find(strcmp(segNames, rules{r,2}));  break
        end
    end
    if segOf(j) == 0
        assert(par(j) > 0 && par(j) < j, 'Human_Mesh_Segments: eşlenmemiş kök eklem %s', jn{j});
        segOf(j) = segOf(par(j));
    end
end
end
