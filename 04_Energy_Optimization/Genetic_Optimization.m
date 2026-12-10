function out=Genetic_Optimization(objective,lb,ub,nPop,nGen)
% Toolbox-free real-coded evolutionary search (GA-like; not Global Opt Toolbox).
if nargin<4,nPop=24;end;if nargin<5,nGen=35;end
d=numel(lb);X=lb(:)'+rand(nPop,d).*(ub(:)'-lb(:)'); f=zeros(nPop,1);
for g=1:nGen
 for i=1:nPop,f(i)=objective(X(i,:)');end
 [f,ix]=sort(f);X=X(ix,:);elite=X(1:2,:);
 new=elite;
 while size(new,1)<nPop
  a=X(randi(max(2,ceil(nPop/2))),:);b=X(randi(max(2,ceil(nPop/2))),:);
  c=.5*(a+b)+.12*randn(1,d).*(ub(:)'-lb(:)');
  c=min(max(c,lb(:)'),ub(:)');new(end+1,:)=c;
 end
 X=new;
end
for i=1:nPop,f(i)=objective(X(i,:)');end
[v,k]=min(f);out=struct('BestParameters',X(k,:)','BestCost',v,'Method','GA-like evolutionary search');
end
