function f=nn_query(B,W,s,alpha,v,layer)
% Frozen candidate_force_index trilinear contract. B.force indexes Fz/s/alpha/material/component.
f=nan(2,3);
if ~all(isfinite([W,s,alpha,v])) || W<=0,return,end
query=s;sgn=1;
if layer==1
    if s>0
        if s>=1,return,end
        query=s/(1-s);
    end
    if alpha<0,sgn=-1;end
    alpha_deg=abs(rad2deg(alpha));
else
    alpha_deg=rad2deg(alpha);
end
[ai,aw]=bracket(B.load,W);[bi,bw]=bracket(B.slip,query);[ci,cw]=bracket(B.alpha_deg,alpha_deg);
if isempty(ai) || isempty(bi) || isempty(ci),return,end
acc=zeros(2,3);
for i=1:numel(ai)
    for j=1:numel(bi)
        for k=1:numel(ci)
            force=reshape(B.force(ai(i),bi(j),ci(k),:,:),2,3);
            if any(~isfinite(force),'all'),return,end
            acc=acc+aw(i)*bw(j)*cw(k)*force;
        end
    end
end
if layer==1
    acc(:,2)=sgn*acc(:,2);
    acc(:,3)=acc(:,3)+.00003*3.6*W*(v-4*cos(alpha));
end
f=acc;
end

function [i,w]=bracket(axis,x)
axis=axis(:);
if x<axis(1)-1e-12 || x>axis(end)+1e-12,i=[];w=[];return,end
j=find(axis>=x-1e-12,1);
if abs(axis(j)-x)<=1e-12,i=j;w=1;return,end
z=(x-axis(j-1))/(axis(j)-axis(j-1));i=[j-1 j];w=[1-z z];
end
