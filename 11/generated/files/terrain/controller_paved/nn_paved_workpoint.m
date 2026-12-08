function [r,memory,loss]=nn_paved_workpoint(W,alpha,s,Qobs,FyReq,v,p,memory,raw_s,weights)
% Native table authority from estimated reaction, load, slip and side slip.
% Friction candidates are common to all corners and are weighted by the
% causal reaction residual. Camber is a bounded nuisance, without a sensor.
persistent B FX FY source
if isempty(source) || ~strcmp(source,p.sroc.builtin_bank)
    source=p.sroc.builtin_bank;
    B=load(source);
    B.lateral_W=double(B.lateral_W);B.camber_x=double(B.camber_x);
    B.gamma_limit=double(B.gamma_limit);
    FX=griddedInterpolant({double(B.W(:)),double(B.A(:)),double(B.K(:)),double(B.M(:))},B.FX,'linear','none');
    FY=griddedInterpolant({double(B.W(:)),double(B.A(:)),double(B.K(:)),double(B.M(:))},B.FY,'linear','none');
end
m=B.M(:)';
loss=struct('slope',[nan nan],'source',0,'support',[nan nan], ...
    'paired',[nan nan],'rolling',W*(.0041+.00003*3.6*max(v,0)), ...
    'reason','WORKPOINT_UNQUALIFIED');
if isempty(memory),memory=zeros(size(m));end
r=struct('ok',false,'s',NaN,'Q',NaN,'F',NaN,'reserve',NaN,'w',zeros(size(m)),...
    'status','OUTSIDE_NATIVE_DOMAIN','sz',NaN,'Qz',NaN);
if ~all(isfinite([W,alpha,s,Qobs,FyReq,v])) || W<B.W(1) || W>B.W(end) || v<B.v_min || v>B.v_max
    return
end
alpha=rad2deg(alpha);
stiff=interp1(B.lateral_W,B.lateral_slope,W);
d=B.gamma_limit*abs(interp1(B.camber_x,B.camber_y,W,'spline'))/stiff;
if abs(alpha)+d>B.A(end) || s<0 || s>B.K(end)/(1+B.K(end)),return,end
if Qobs<=.02*W
    r.status='INSUFFICIENT_REACTION';
    return
end
gamma_angles=unique(abs([alpha-d,alpha,alpha+d,max(abs(alpha)-d,0)]));
rr=W*(.0041+.00003*3.6*v);
[xc,~]=query(FX,FY,W,gamma_angles,s/(1-s),m);
Qmin=min(xc,[],2)+rr;
Qmax=max(xc,[],2)+rr;
resid=max(max(Qmin-Qobs,Qobs-Qmax),0);
delta=p.sroc.refresh_steps*p.dt;
k=delta/(p.sroc.nm_tau+delta);
memory=(1-k)*memory+k*min((resid'/(p.sroc.eps_Q*W)).^2,100);
w=zeros(size(m));
endpoints=(abs(m-.5)<1e-12) | (abs(m-1)<1e-12);
assert(nnz(endpoints)==2 && all(diff(m(endpoints))>0));
w(endpoints)=weights;
r.w=w;
if min(resid)>.065*W
    r.status='REACTION_MISMATCH';
    return
end
grid=unique([0:.0025:p.sroc.kappa_lim,p.sroc.kappa_lim]);
[X,Y]=query(FX,FY,W,gamma_angles,grid,m);
x=reshape(min(X,[],2),numel(grid),numel(m))*w(:);
y=reshape(min(Y,[],2),numel(grid),numel(m))*w(:);
work_slip=grid./(1+grid);
rpm=[0 128.04 256.08 384.12 512.16 640.2 768.25 896.29 1024.3 1152.4 1536.5];
tq=[297.76 297.76 282.55 187.63 140.45 112.18 93.376 79.972 70.011 63.197 46.567];
look=(v./(p.r*(1-work_slip))+p.align.guard_horizon_s*p.align.motor_peak_Nm/p.J)*60/(2*pi);
lim=min(p.Tmax,max(0,interp1(rpm,tq,look,'linear','extrap')))'/p.r;
q=x+rr;
eligible=q<=lim;
if ~any(eligible),r.status='MOTOR_CURVE_UNREACHABLE';return,end
[~,iz]=max(x.*eligible-(~eligible));
lateral=eligible & y>=abs(FyReq);
if ~any(lateral),r.status='LATERAL_DEMAND_UNSUPPORTED';return,end
[~,i]=max(x.*lateral-(~lateral));
r.ok=true;r.status='BUILTIN_ACTIVE';
r.s=work_slip(i);r.Q=q(i);r.F=x(i);r.reserve=max(x(i)-max(Qobs-rr,0),0);
r.sz=work_slip(iz);r.Qz=q(iz);
if nargout>=3
    loss=paved_loss_response(loss,FX,FY,B,W,alpha,d,w,raw_s,p.sroc.kappa_lim);
end
end

function [x,y]=query(FX,FY,W,a,k,m)
[K,A,M]=ndgrid(k,a,m);
shape=[numel(k)*numel(m),numel(a)];
f=FX(W+zeros(size(K)),A,K,M);
g=FY(W+zeros(size(K)),A,K,M);
x=reshape(permute(f,[1,3,2]),shape);
y=reshape(permute(g,[1,3,2]),shape);
end

