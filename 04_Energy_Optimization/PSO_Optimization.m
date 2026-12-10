function out=PSO_Optimization(objective,lb,ub,nPop,nIter)
% Toolbox-free particle swarm optimization.
if nargin<4,nPop=24;end;if nargin<5,nIter=40;end
lb=lb(:)';ub=ub(:)';d=numel(lb);X=lb+rand(nPop,d).*(ub-lb);V=zeros(size(X));
P=X;fp=inf(nPop,1);G=X(1,:)';fg=inf;
for k=1:nIter
 for i=1:nPop
  f=objective(X(i,:)');if f<fp(i),fp(i)=f;P(i,:)=X(i,:);end
  if f<fg,fg=f;G=X(i,:)';end
 end
 V=.68*V+1.45*rand(size(X)).*(P-X)+1.45*rand(size(X)).*(G'-X);
 X=min(max(X+V,lb),ub);
end
out=struct('BestParameters',G,'BestCost',fg,'Method','PSO');
end
