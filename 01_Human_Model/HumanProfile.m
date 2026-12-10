function save_human_profile(D,file)
if nargin<2,file='HumanProfile.mat';end
profile=D; save(file,'profile');
end
