function [model,st]=yaw_effectiveness(obs,r_filtered,rdot_est,st,p)
% Filter-aligned measured-input local effectiveness. No native force truth.
dt=p.dt;
if isempty(st)
 st=struct('T1',obs.T_raw,'T2',obs.T_raw,'ay1',obs.ay,'ay2',obs.ay,'r2',r_filtered,'rdot',rdot_est,...
  'v1',obs.vx,'v2',obs.vx,'d1',obs.steer_sw_deg,'d2',obs.steer_sw_deg,'hp',zeros(6,1),...
  'S',zeros(5),'b',zeros(5,1),'yy',0,'ticks',0,'g',p.yaw.g_prior,'valid',false,'pe',0,'relative_error',1);
end
st.T1=st.T1+dt/(.01+dt)*(obs.T_raw-st.T1);st.T2=st.T2+dt/(.05+dt)*(st.T1-st.T2);
st.ay1=st.ay1+dt/(.01+dt)*(obs.ay-st.ay1);st.ay2=st.ay2+dt/(.05+dt)*(st.ay1-st.ay2);
st.r2=st.r2+dt/(.05+dt)*(r_filtered-st.r2);st.rdot=st.rdot+dt/(.05+dt)*(rdot_est-st.rdot);
st.v1=st.v1+dt/(.01+dt)*(obs.vx-st.v1);st.v2=st.v2+dt/(.05+dt)*(st.v1-st.v2);
st.d1=st.d1+dt/(.01+dt)*(obs.steer_sw_deg-st.d1);st.d2=st.d2+dt/(.05+dt)*(st.d1-st.d2);
phi=[(st.T2(2)-st.T2(1))/2;(st.T2(4)-st.T2(3))/2;st.r2;st.ay2;st.v2*st.d2*p.align.steer_gain_rad_per_sw_deg];
z=[phi;st.rdot];st.hp=st.hp+dt/(.25+dt)*(z-st.hp);z=z-st.hp;
st.ticks=st.ticks+1;
if mod(st.ticks,20)==0
 scale=[20;20;.1;1;.5];x=z(1:5)./scale;y=z(6);lam=.01/.8;
 st.S=(1-lam)*st.S+lam*(x*x');st.b=(1-lam)*st.b+lam*x*y;st.yy=(1-lam)*st.yy+lam*y*y;
 ev=eig(st.S);st.pe=min(ev);beta=(st.S+1e-6*eye(5))\st.b;g=beta(1:2)./scale(1:2);
 err=max(st.yy-2*beta'*st.b+beta'*st.S*beta,0);st.relative_error=sqrt(err/max(st.yy,1e-8));
 st.valid=st.ticks*dt>1 && st.pe>5e-4 && st.relative_error<.5 && all(g>.2*p.yaw.g_prior)&all(g<3*p.yaw.g_prior);
 if st.valid,st.g=st.g+.01/(1+.01)*(g-st.g);end
end
slip=zeros(4,1);if isfield(obs,'kappa'),slip=obs.kappa./(1+max(obs.kappa,0));end
model=struct('slip_drive',slip,'g',st.g,'row',[-st.g(1);st.g(1);-st.g(2);st.g(2)]/2,...
 'T_baseline',st.T2,'acceleration',st.rdot,'desired',obs.rdot_des+(obs.r_des-r_filtered)/p.yaw.rate_tau,...
 'valid',double(st.valid),'pe',st.pe,'relative_error',st.relative_error);
end
