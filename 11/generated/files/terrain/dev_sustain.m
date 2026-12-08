function [r,state]=dev_sustain(W,a,s,Qobs,FyReq,v,cap,p,state)
% Causal soft-domain inference from completed filtered state, not a terrain label.
% Cumulative residual scores use the original SROC observation scale and tau.
r=struct('ok',false,'s',nan,'Q',nan,'F',nan,'reserve',nan,'w',zeros(1,4));
if isempty(state),state=zeros(1,4);end
if ~all(isfinite([W,a,s,Qobs,FyReq,v]))||v<=p.sroc.vx_min||s<0||s>.5||Qobs<=.02*W,return,end
b=dev_bank(); raw=dev_query(b,W,a,s); q=reshape(raw(:,1,:)+raw(:,3,:),1,4); ok=isfinite(q);
if nnz(ok)<2,return,end
z=min(((q(ok)-Qobs)/(p.sroc.eps_Q*W)).^2,100);
k=p.sroc.refresh_steps*p.dt/(p.sroc.nm_tau+p.sroc.refresh_steps*p.dt);
state(ok)=(1-k)*state(ok)+k*z;state(~ok)=(1-k)*state(~ok);
w=exp(-.5*(state(ok)-min(state(ok))));w=w/sum(w);r.w(ok)=w;
% One material blend for the ENTIRE candidate slip prefix. Never switch a
% material inside a prospective curve just where the fit would look better.
su=unique([0:.005:cap cap]); F=dev_query(b,W,a,su); F=F(:,:,ok); good=squeeze(all(all(isfinite(F),2),3));
% Segment distance and constraints are evaluated with paired (Fx,Fy,R).
rpm=[0 128.04 256.08 384.12 512.16 640.2 768.25 896.29 1024.3 1152.4 1536.5];
tq=[297.76 297.76 282.55 187.63 140.45 112.18 93.376 79.972 70.011 63.197 46.567];
lim=min(p.Tmax,max(0,interp1(rpm,tq,(v./(p.r*(1-su))+p.align.guard_horizon_s*p.align.motor_peak_Nm/p.J)*60/(2*pi),'linear','extrap')))/p.r;
Y=sum(F.*reshape(w,1,1,[]),3); X=Y(:,1);Ylat=abs(Y(:,2));R=Y(:,3);Q=X+R;
valid=find(good(1:end-1)&good(2:end));
[~,nearest]=min(abs(su-s)); if ~good(nearest),return,end
% Limit to the contiguous component nearest the observed slip (or nearest
% boundary when outside the admitted work zone), not a disjoint island.
lo=nearest;while lo>1&&good(lo-1),lo=lo-1;end
hi=nearest;while hi<numel(su)&&good(hi+1),hi=hi+1;end
valid=valid(valid>=lo & valid<hi);best=-inf;
for j=reshape(valid,1,[])
 [l,h,ok2]=half(0,1,Ylat(j)-abs(FyReq),Ylat(j+1)-abs(FyReq));
 if ok2,[l,h,ok2]=half(l,h,lim(j)-Q(j),lim(j+1)-Q(j+1));end
 if ~ok2,continue,end
 u=l;if X(j+1)>X(j),u=h;end
 net=X(j)+u*(X(j+1)-X(j));
 if net>best
    best=net;r.ok=true;r.s=su(j)+u*(su(j+1)-su(j));r.Q=Q(j)+u*(Q(j+1)-Q(j));r.F=net;
    Robs=sum(reshape(raw(:,3,ok),1,[]).*w);r.reserve=max(net-max(Qobs-Robs,0),0);
 end
end
end
function [l,h,ok]=half(l,h,y,z)
d=z-y;
if d>0,l=max(l,-y/d);elseif d<0,h=min(h,-y/d);elseif y<0,h=-inf;end
ok=l<=h;
end
