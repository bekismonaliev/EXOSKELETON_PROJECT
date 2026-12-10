function C = validateConfig(C)
% VALIDATECONFIG Check inputs and keep the geometric model in a useful range.
numericPositive = {'height','mass','pelvisWidth','thighLength', ...
    'shankLength','footLength'};
for k = 1:numel(numericPositive)
    name = numericPositive{k};
    v = C.(name);
    validateattributes(v, {'numeric'}, {'scalar','real','finite','positive'}, ...
        mfilename, name);
end
validateattributes(C.exoClearance, {'numeric'}, ...
    {'scalar','real','finite','nonnegative','<=',0.06}, mfilename, 'exoClearance');
angleNames = {'hipAngleR','kneeAngleR','ankleAngleR', ...
    'hipAngleL','kneeAngleL','ankleAngleL'};
for k = 1:numel(angleNames)
    validateattributes(C.(angleNames{k}), {'numeric'}, ...
        {'scalar','real','finite','>=',-120,'<=',120}, mfilename, angleNames{k});
end
if C.height < 1.2 || C.height > 2.2
    error('Boy değeri 1.20–2.20 m aralığında olmalıdır.');
end
if C.mass < 30 || C.mass > 200
    error('Kütle değeri 30–200 kg aralığında olmalıdır.');
end
end
