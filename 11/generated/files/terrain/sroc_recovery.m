function [rs,out]=sroc_recovery(rs,s1,c,hold,W,vx,ff,Fq_prev,p,ref)
% SROC-SLIP-RECOVERY-001 (R3). Per-wheel slip-recovery ACTUATION authorisation
% B_auth [N, Q-space], deliberately separate from the capability estimate:
%   c (C_Q estimate, sroc_capability) = what the ground can deliver at s_ref;
%   B_auth (this file)               = how much drive force the wheel MAY receive
%                                      while it is recovering from excess slip.
% This function never writes c, lo or hi. It is a traction-control slip regulator
% (enable on threshold, PI on slip error around s_ref, release once the SROC hold is
% the tighter limit again), expressed as an authorisation that sroc_allocate enforces
% as a HARD bound (no priced slack).
%
% Per wheel, ds = s1 - s_ref (s1: the estimator's 20 ms filtered native-definition slip).
%  engage   : vx > vx_min and s1 >= s_lim = kappa_lim/(1+kappa_lim). No upper slip
%             validity gate (the estimator integral is gated at s <= .45; this is not).
%             B := max(min(c, Fq_prev), 0): the increase stops at the current command,
%             the PI below withdraws in proportion to the excess. (Initialising at the
%             30 ms-filtered Q was tried in development: during a torque ramp it lags and
%             cut all four H2 wheels to zero torque for 0.2 s - DEVELOPMENT.md.)
%  withdraw : ds > s_band:  dB/dt = -k_contract*W*ds  (same gain as the c-loop), only
%             while the previous command has reached the authorisation (conditional
%             integration = anti-windup against the 50 ms slew/motor lag).
%  hold     : |ds| <= s_band.
%  re-auth  : ds < -s_band for >= t_dwell: dB/dt = +k_authorize*W*|ds| (5x slower).
%  release  : during re-authorisation, B >= c (SROC hold is the tighter limit again).
%  output   : B_auth = min(max(B - k_p*W*ds^+ + ff, 0), hold)   (inf when released)
%  sroc_budget freezes the c integral while 'engaged' (anti-windup extension); 'binding'
%  (B_auth < hold - active_tol) is reported for diagnostics only.
% B >= 0: only POSITIVE drive is withdrawn; no reverse braking torque is introduced.
% SROC-2D-NET-MOBILITY-001: optional 'ref' (per wheel) replaces the fixed constants by the
% verified dynamic working point of capability_2d: ref.s_tgt (regulated slip, replaces s_ref),
% ref.s_trig (engagement, replaces s_lim), ref.cap (Q at the working point, replaces c) and
% ref.release_unbound: also release a wheel whose command has stayed below B_auth (QP no longer
% asks for it) with slip below target for t_dwell (fixes R3 long engagement). Without 'ref'
% the frozen A1 behaviour is reproduced exactly.
q=p.sroc;dt=p.dt;n=numel(s1);s1=s1(:);c=c(:);W=W(:);hold=hold(:);
if nargin<10 || isempty(ref),ref=struct('s_tgt',q.s_ref*ones(n,1),'s_trig',q.s_lim*ones(n,1),'cap',c,'release_unbound',false);end
c=ref.cap(:);sref=ref.s_tgt(:);slim=ref.s_trig(:);
if isempty(rs)
    rs=struct('B',inf(n,1),'engaged',false(n,1),'binding',false(n,1),'dwell',zeros(n,1),'auth_prev',inf(n,1),'events',zeros(n,1),'idle',zeros(n,1));
end
ds=s1-sref;moving=vx>q.vx_min;
trig=~rs.engaged & moving & s1>=slim;
Fq_prev=Fq_prev(:);rs.B(trig)=max(min(c(trig),Fq_prev(trig)),0);rs.engaged(trig)=true;rs.dwell(trig)=0;rs.events=rs.events+trig;
e=rs.engaged & moving & ~trig;
realised=Fq_prev(:)<=rs.auth_prev+q.active_tol;
dn=e & ds>q.s_band;w=dn & realised;
rs.B(w)=rs.B(w)-q.k_contract*W(w).*ds(w)*dt;rs.dwell(dn)=0;
low=e & ds<-q.s_band;rs.dwell(low)=rs.dwell(low)+dt;
up=low & rs.dwell>=q.t_dwell;
rs.B(up)=rs.B(up)+q.k_authorize*W(up).*(-ds(up))*dt;
rel=up & rs.B>=c;
if ref.release_unbound
    idle=e & Fq_prev<rs.auth_prev-q.active_tol & ds<-q.s_band;
    rs.idle(idle)=rs.idle(idle)+dt;rs.idle(~idle)=0;rel=rel | rs.idle>=q.t_dwell;rs.idle(rel)=0;
end
rs.engaged(rel)=false;rs.B(rel)=inf;rs.dwell(rel)=0;
k=rs.engaged;rs.B(k)=min(max(rs.B(k),0),max(c(k),0));
damp=q.k_p*W.*max(ds,0);
auth=inf(n,1);auth(k)=min(max(rs.B(k)-damp(k)+ff(k),0),hold(k));
rs.binding=k & auth<hold-q.active_tol;rs.auth_prev=auth;
out=struct('B',rs.B,'engaged',rs.engaged,'binding',rs.binding,'auth',auth,'trig',trig,'release',rel,...
    'withdraw',dn,'reauth',up,'events',rs.events);
end
