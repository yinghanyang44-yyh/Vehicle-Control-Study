function out=nn_sustain(W,alpha,s,FyReq,v,swz,p,wH)
% Same connected slip branch, joint lateral demand and motor envelope as dev_sustain.
out=struct('ok',false,'F',NaN,'s',NaN);
if ~all(isfinite([W,alpha,s,FyReq,v,swz,wH])) || v<=p.sroc.vx_min || s<0 || s>.5 || swz<=0 || swz>.5
    return
end
grid=unique([0:.005:swz swz])';
F=nan(numel(grid),3,2);
for n=1:numel(grid)
    f=nn_query(p.neural.bank,W,grid(n),deg2rad(alpha),v,0);
    F(n,:,:)=f.';
end
good=all(isfinite(F),[2 3]);
[~,near]=min(abs(grid-s));
if ~good(near),return,end
left=near;
while left>1 && good(left-1),left=left-1;end
right=near;
while right<numel(grid) && good(right+1),right=right+1;end
if right==left,return,end
grid=grid(left:right);
joint=F(left:right,:,1)*(1-wH)+F(left:right,:,2)*wH;
X=joint(:,1);Y=abs(joint(:,2));Q=X+joint(:,3);
rpm=[0 128.04 256.08 384.12 512.16 640.2 768.25 896.29 1024.3 1152.4 1536.5];
torque=[297.76 297.76 282.55 187.63 140.45 112.18 93.376 79.972 70.011 63.197 46.567];
look=(v./(p.r*(1-grid))+p.align.guard_horizon_s*p.align.motor_peak_Nm/p.J)*60/(2*pi);
ceiling=min(p.Tmax,max(0,interp1(rpm,torque,look,'linear','extrap')))/p.r;
best=-inf;
for j=1:numel(grid)-1
    [lo,hi]=half(0,1,Y(j)-abs(FyReq),Y(j+1)-abs(FyReq));
    [lo,hi]=half(lo,hi,ceiling(j)-Q(j),ceiling(j+1)-Q(j));
    if hi<lo,continue,end
    fraction=lo;
    if X(j+1)>X(j),fraction=hi;end
    force=X(j)+fraction*(X(j+1)-X(j));
    if force>best
        best=force;
        out=struct('ok',true,'F',force,'s',grid(j)+fraction*(grid(j+1)-grid(j)));
    end
end
end

function [lo,hi]=half(lo,hi,a,b)
d=b-a;
if d>0,lo=max(lo,-a/d);
elseif d<0,hi=min(hi,-a/d);
elseif a<0,hi=-inf;
end
end
