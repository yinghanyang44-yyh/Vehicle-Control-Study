function [st,out]=sroc_capability(st,s_raw,Q,W,active,vx,alpha,a_w,p,overridden)
% R2 anti-windup: 'overridden' (4x1, optional) marks wheels whose previous applied
% force exceeded the soft cap through priced QP slack. Excess slip there is caused by
% the override, not evidence that C_Q<c, so the integral contraction is frozen (the
% set-membership bound hi still applies). R1 integrated against the slack and the
% estimate wound up to ~0 (dev H3 error .59-1.0, development_history.md).
% SROC R1 (revision of the 032 candidate; original kept as sroc_capability_v0.m).
% Two physically distinct quantities per wheel (4x1, Newton in Q-space):
%   C_Q    := Q(s_ref), Q=(T-J*domega)/r = Fx - MyRR/r  (ground reaction at s_ref)
%   T_hold := torque that HOLDS s=s_ref in a moving vehicle. With s=1-v_w/(r*omega):
%             omega_dot = v_w_dot/(r(1-s)) + v_w*s_dot/(r(1-s)^2), so at s_dot=0
%             T_hold = r*Q(s_ref) + J*v_w_dot/(r*(1-s_ref)).
% The integral state c estimates C_Q (unbiased when the acceleration feed-forward
% a_w equals v_w_dot); the authorized torque is
%   T_auth = r*(c - k_p*W*(s1-s_ref)^+) + J*a_w/(r*(1-s_ref)),
% where the one-sided proportional term adds damping. Linearized closed loop with
% motor lag tau_m (states ds, dc, dT):
%   l^3+(b r Q'+1/tau)l^2+(b r (Q'+k_p W)/tau)l + b k W r/tau,  b=(1-s)^2 r/(J v)
% Routh: k*W < (b r Q'+1/tau)(Q'+k_p W). Without k_p the H2 material (Q'~.26W)
% violates it for k=10; with k_p=1 the bound holds even at Q'=0 (k<k_p/tau=20).
% Inputs: s_raw native-definition slip, Q filtered torque-equivalent force,
% W nominal causal load, active (cap binding), vx [m/s], alpha [rad],
% a_w [m/s^2] estimated wheel-frame longitudinal acceleration. No truth input.
c=p.sroc;dt=p.dt;n=numel(Q);
if isempty(st) || ~isfield(st,'init')
    st=struct('init',true,'s1',s_raw,'s2',s_raw,'lo',zeros(n,1),'hi',c.C_ceiling*ones(n,1),...
        'c',c.C_ceiling*ones(n,1),'resets',zeros(n,1),'excited',zeros(n,1));
end
ao=p.obs.tau_om/(p.obs.tau_om+dt);bf=p.obs.tau_F/(p.obs.tau_F+dt);
st.s1=ao*st.s1+(1-ao)*s_raw;st.s2=bf*st.s2+(1-bf)*st.s1;sf=st.s2; % s2 matches Q timing
valid=vx>c.vx_min & abs(alpha(:))<=c.alpha_max & sf>=c.s_valid(1) & sf<=c.s_valid(2) & isfinite(Q);
ds=sf-c.s_ref;e=c.eps_Q*W;
lo_new=Q-c.k_max*W.*max(ds,0)+c.k_min*W.*max(-ds,0)-e;
hi_new=Q-c.k_min*W.*max(ds,0)+c.k_max*W.*max(-ds,0)+e;
lo=st.lo-c.rho_drift*W*dt;hi=st.hi+c.rho_drift*W*dt;
lo(valid)=max(lo(valid),lo_new(valid));hi(valid)=min(hi(valid),hi_new(valid));
bad=valid & lo>hi;lo(bad)=lo_new(bad);hi(bad)=hi_new(bad);st.resets=st.resets+bad;
lo=max(lo,0);
% Right censoring: above the Q-space motor ceiling C_Q is neither observable nor
% needed. 'censored' marks hi==ceiling, meaning only C_Q>=lo is asserted.
censored=hi>=c.C_ceiling;hi=min(max(hi,lo),c.C_ceiling);lo=min(lo,hi);
if nargin<10 || isempty(overridden),overridden=false(n,1);end
x=st.c;up=valid & ds>c.s_band & ~overridden(:);dn=valid & ds<-c.s_band & active(:);
x(up)=x(up)-c.k_contract*W(up).*ds(up)*dt;
x(dn)=x(dn)+c.k_authorize*W(dn).*(-ds(dn))*dt;
x=min(max(x,lo),hi);
st.lo=lo;st.hi=hi;st.c=x;st.excited=st.excited+double(valid & (active(:) | ds>c.s_band));
ff=p.J*a_w(:)/(p.r^2*(1-c.s_ref));            % Q-space inertia feed-forward
damp=c.k_p*W.*max(st.s1-c.s_ref,0).*valid;    % one-sided damping (withdrawal only)
hold=max(x-damp+ff,0);
width=(hi-lo)./max(W,1);
out=struct('c',x,'hold',hold,'ff',ff,'damp',damp,'lo',lo,'hi',hi,'s_f',sf,'valid',valid,'width',width,...
    'known',width<=0.10 & ~censored,'censored',censored,'overridden',overridden(:),'contract',up,'authorize',dn,'reset',bad);
end
