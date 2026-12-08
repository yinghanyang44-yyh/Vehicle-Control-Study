function z=lossqp_terms(a,x0,rc,p,ql,qu)
% P_loss ~= P0 + g*(x-x0) + c*(x-x0)^2 per wheel, x in net command N.
% Sensor Q is a reaction, not a delivered Fx or a command. A local frozen
% resistance prior anchors the force; response slopes only predict increments.
v=a.wheel_v(:); rw=p.r*a.omega(:); dv=rw-v; fc=a.Qhat(:)-rc(:);
if isfield(p.lossqp,'r2') && isfield(a,'r2')
    fc=a.Qhat(:)-a.r2.rolling(:); % only the loss/propulsion proxy; keep QP torque offset Rc
end
active=isfinite(v)&isfinite(rw)&isfinite(fc)&v>p.sroc.vx_min&rw>0&fc>0&dv>=0;
% Existing motor response time and allocation horizon; incremental response
% to a command step, relative to holding the previous command. Wheel-centre
% velocity is held over this local prediction; no future measurement is used.
h=p.yaw.motor_horizon; tau=.05;
base=p.r^2/p.J*(h+tau*expm1(-h/tau));
ds=zeros(4,1); ds(active)=v(active)./rw(active).^2;
sl=a.slope; src=a.source(:); raw_s=nan(4,1);
raw_s(active)=1-v(active)./rw(active);
use=all(isfinite(sl),2)&src>0 & raw_s>=a.support(:,1) & raw_s<=a.support(:,2);
if nargin==6
    % The R2 objective uses one affine response over the entire reachable box.
    % Test that response before zeroing any slopes; the budget uses anchor-only terms.
    gain_s=ds.*(base./(1+base*ds.*max(sl(:,2),0)));
    use=use & raw_s+gain_s.*(ql-x0)>=a.support(:,1) & raw_s+gain_s.*(qu-x0)<=a.support(:,2);
end
sl(~use,:)=0; src(~use)=0;
% Local implicit restoring term on the positive-slope part of Q(s).
% Post-peak signed Fx slope is retained in the marginal loss (not in feedback).
gv=base./(1+base*ds.*max(sl(:,2),0)); gf=sl(:,1).*ds.*gv;
g=zeros(4,1); c=g; pw=g;
g(active)=fc(active).*gv(active)+dv(active).*gf(active);
c(active)=max(gf(active).*gv(active),0); % convex quadratic in x
pw(active)=fc(active).*dv(active);
z=struct('active',active,'source',src,'raw_slip',raw_s,'cached_support',a.support,...
 'reference_x_N',x0(:),'power_observed_proxy_W',pw,...
 'Fx_observed_proxy_N',fc,'slip_velocity_m_s',dv,'gain_Fx_per_Fcmd',gf,...
 'gain_slip_velocity_per_Fcmd',gv,'gain_slip_per_Fcmd',ds.*gv,...
 'dP_dFcmd_W_per_N',g,'curvature_W_per_N2',c);
end
