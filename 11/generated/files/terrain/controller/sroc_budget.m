function [soft_q,cs,d]=sroc_budget(obs,cs,p,Fy,arm,rc)
% R1 per-wheel Q-space soft authorization for the SROC arms.
%  CAP     : T_auth/r from the observable slip-referenced capability only
%  CAP-ELL : + matched-intercept ellipse of the state-conditioned prediction set
%  CAP-2D  : + 2D slice of the SAME state-conditioned prediction set
% CAP-ELL vs CAP-2D share capability, lambda, load, slip/alpha state, Fy estimate,
% uncertainty bands and intercepts: their difference is pure geometry.
c=p.sroc;n=4;
if nargin<6,rc=zeros(n,1);end
use_sustain=isfield(c,'sustain_2d') && c.sustain_2d && strcmp(c.nm_mode,'2D');
if ~isfield(cs,'sroc') || isempty(cs.sroc)
    cs.sroc=struct('cap',[],'soft_net',inf(n,1),'geo_q',inf(n,1),'lam',[zeros(n,1),ones(n,1)],...
        'tick',0,'feasible',ones(n,1),'reach',ones(n,1),'vw',[],'vw_prev',[],'aw',zeros(n,1));
end
s_raw=obs.kappa./max(1+max(obs.kappa,0),.05);
% wheel-frame longitudinal speed from encoder and slip definition, filtered derivative
vw=p.r*obs.om_raw(:)./max(1+obs.kappa(:),.05);
if isempty(cs.sroc.vw),cs.sroc.vw=vw;cs.sroc.vw_prev=vw;end
z=p.dt/(0.05+p.dt);cs.sroc.vw=cs.sroc.vw+z*(vw-cs.sroc.vw);
araw=(cs.sroc.vw-cs.sroc.vw_prev)/p.dt;cs.sroc.vw_prev=cs.sroc.vw;
cs.sroc.aw=cs.sroc.aw+z*(araw-cs.sroc.aw);
active=cs.Fxc_prev>=cs.sroc.soft_net-c.active_tol;
W=cs.load_cache(:);
overridden=cs.Fxc_prev>cs.sroc.soft_net+c.active_tol; % R2 anti-windup: QP slack was used
rec_on=isfield(c,'recovery') && c.recovery; % SLIP-RECOVERY-001 (R3)
if ~isfield(cs.sroc,'rec'),cs.sroc.rec=[];cs.sroc.rc_prev=zeros(n,1);end
if rec_on && ~isempty(cs.sroc.rec)
    % R3 anti-windup extension: while the recovery layer is ENGAGED on a wheel, the
    % applied force is governed by B_auth (not the SROC hold), so slip error there is
    % not an error of the c-loop; the c integral is frozen exactly as under QP override.
    % (Freezing only while B_auth<hold-tol was tried in development: on the low-slope
    % H2 surrogate c then wound down to ~0 - see slip_recovery/DEVELOPMENT.md.) The set-membership
    % bounds lo/hi keep updating from (Q,s), so c remains an honest C_Q estimate.
    overridden=overridden|cs.sroc.rec.engaged;
end
% SROC-2D-NET-MOBILITY-001 (A2 '2D' / A2-ELL 'ELL'): working point from capability_2d
nm_on=rec_on && isfield(c,'nm_mode') && ~strcmp(c.nm_mode,'off');
if nm_on
    if ~isfield(cs.sroc,'nm') || isempty(cs.sroc.nm)
        cs.sroc.nm=struct('a',nan(n,2),'b',ones(n,1),'s_hi',c.s_ref*ones(n,1),'s_wz',c.s_ref*ones(n,1),...
            's_lat',c.s_ref*ones(n,1),'Q_tgt',inf(n,1),'Q_wz',inf(n,1),'feasible',ones(n,1),...
            'Q_wz_perm',inf(n,1),'reach_binds',false(n,1),'unresolved',true(n,1),'Fy_req',zeros(n,1));
    end
    % c stays the C_Q(s_ref) estimate: slip inside the verified working zone is the commanded
    % operating point, not evidence that C_Q is below the hold -> c integral frozen there too.
    if ~isempty(cs.sroc.cap),overridden=overridden|(cs.sroc.cap.s1(:)<=cs.sroc.nm.s_wz+c.nm_margin);end
end
[cs.sroc.cap,ce]=sroc_capability(cs.sroc.cap,s_raw,obs.Fx_f,W,active,obs.vx,obs.alp_external,cs.sroc.aw,p,overridden);
if nm_on
    cs=nm_update(cs,ce,obs,W,Fy,p,use_sustain,rc);
end
if ~strcmp(arm,'CAP') && mod(cs.sroc.tick,c.refresh_steps)==0
    lam=sroc_family(ce.lo,ce.hi,ce.censored,W,obs.alp_external,p);cs.sroc.lam=lam;
    mode='2D';if strcmp(arm,'CAP-ELL'),mode='ELLIPSE';end
    for i=1:n
        [b,info]=sroc_slice(W(i),c.load_rel(i),Fy(i),lam(i,2),obs.alp_external(i),ce.s_f(i),obs.vx,obs.T_raw(i),mode,p);
        R=(1-lam(i,2))*max(c.R_prior.H(1)*W(i)+c.R_prior.H(2),0)+lam(i,2)*max(c.R_prior.S(1)*W(i)+c.R_prior.S(2),0);
        cs.sroc.geo_q(i)=b+R;cs.sroc.feasible(i)=info.feasible;cs.sroc.reach(i)=info.reach;
    end
end
cs.sroc.tick=cs.sroc.tick+1;
% R3 slip-recovery actuation authorisation (hard, enforced by sroc_allocate)
nmh=ce.hold;
if nm_on
    % soft authorisation at the working point (replaces the s_ref hold): Q_tgt with the same
    % one-sided damping k_p*W*(s1-s_tgt)^+ and inertia feed-forward as the SROC hold
    % soft (priced) authorisation at the lateral-coordinated working point s_hi=min(s_wz,s_lat);
    % HARD authorisation at the traction working zone s_wz (no slack can buy useless spin);
    % R3 PI regulates at s_wz if slip still exceeds s_wz+margin (model error / transients).
    m=cs.sroc.nm;s1=cs.sroc.cap.s1(:);qt=m.Q_tgt;qt(~isfinite(qt))=c.C_ceiling;qw=m.Q_wz;
    if isfield(c,'nm_closure') && c.nm_closure
        % A3 (c01 C): while the family is unresolved the conservative force cap held the wheel below s_ref,
        % where no evidence resolving lambda is produced (identification deadlock). The force cap then uses
        % the most permissive hypothesis consistent with the observation; slip safety stays with R3.
        u=m.unresolved(:);qw(u)=m.Q_wz_perm(u);
    end
    if isfield(c,'tp_perm') && c.tp_perm && ~(isfield(c,'nm_closure') && c.nm_closure)
        % SROC-TRACTION-PRIORITY-001: same permissive hypothesis-consistent force cap as A3 (c01 C) while the family is
        % unresolved, without A3's lateral changes. s_wz and the R3 slip regulation at s_wz+margin stay hard.
        u=m.unresolved(:);qw(u)=m.Q_wz_perm(u);
    end
    qwf=isfinite(qw);qw(~qwf)=c.C_ceiling;
    nmh=max(qt-c.k_p*W.*max(s1-m.s_hi,0)+ce.ff,0);
    nmw=max(qw-c.k_p*W.*max(s1-m.s_wz,0)+ce.ff,0);nmw(~qwf)=inf;
    b_nm=nan(n,1);
    if isfield(c,'nm_closure') && c.nm_closure
        % A3 (c02 S2): a model predicting LESS force at s_hi than the wheel demonstrably delivers at a slip
        % inside s_hi is contradicted by the observation -> it may not cap below that force.
        inside=s1<=m.s_hi(:);Qo=max(obs.Fx_f(:),0);nmh(inside)=max(nmh(inside),Qo(inside));
        % A3 (c02 J): lateral-coupled per-wheel drive budget from the SAME state-conditioned set (2D curve or
        % matched ellipse) replaces the legacy friction-circle reservation shared by every arm;
        % unidentified amplitude -> legacy budget kept (NaN).
        b_nm=min(m.Q_tgt(:),qw);b_nm(inside)=max(b_nm(inside),Qo(inside));b_nm(~isfinite(m.Q_tgt(:)))=nan;
        % only where the lateral coupling model is validated (S family, n03c held-out S3); H/uncertain wheels keep
        % the legacy budget: on M2 dev run c3dev1 the unvalidated H lateral model starved the H wheels (yaw 3.5x)
        b_nm(cs.sroc.lam(:,1)<0.5)=nan;
    end
    ref=struct('s_tgt',m.s_wz,'s_trig',m.s_wz+c.nm_margin,'cap',qw,'release_unbound',true);
end
if rec_on
    if nm_on
        [cs.sroc.rec,ro]=sroc_recovery(cs.sroc.rec,cs.sroc.cap.s1,ce.c,min(nmw,c.C_ceiling),W,obs.vx,ce.ff,cs.Fxc_prev+cs.sroc.rc_prev,p,ref);
    else
        [cs.sroc.rec,ro]=sroc_recovery(cs.sroc.rec,cs.sroc.cap.s1,ce.c,ce.hold,W,obs.vx,ce.ff,cs.Fxc_prev+cs.sroc.rc_prev,p);
    end
    hard_q=ro.auth;B=ro.B;engaged=ro.engaged;
    if nm_on,hard_q=min(hard_q,nmw);end
else
    hard_q=inf(n,1);B=inf(n,1);engaged=false(n,1);
end
geo=cs.sroc.geo_q;if strcmp(arm,'CAP'),geo=inf(n,1);end
soft_q=min(nmh,geo);
old_soft_q=soft_q;
if nm_on && use_sustain
    su=m.sustain; take=[su.ok]'; qs=[su.Q]'; ss=[su.s]';
    % Same soft authorization and gains; hard working zone and recovery unchanged.
    soft_q(take)=min(max(qs(take)-c.k_p*W(take).*max(s1(take)-ss(take),0)+ce.ff(take),0),geo(take));
    blend=m.dev_blend(:); x=m.dev;
    select=blend>0 & [x.ok]'; xq=[x.F]'+rc(:); xs=[x.s]';
    native_soft=max(xq(select)-c.k_p*W(select).*max(s1(select)-xs(select),0)+ce.ff(select),0);
    soft_q(select)=min((1-blend(select)).*soft_q(select)+blend(select).*native_soft,geo(select));
end
d=struct('c',ce.c,'lo',ce.lo,'hi',ce.hi,'s_f',ce.s_f,'lam_lo',cs.sroc.lam(:,1),'lam_hi',cs.sroc.lam(:,2),...
    'geo_q',min(geo,1e6),'soft_q',soft_q,'active',double(active),'known',double(ce.known),'slack',zeros(n,1),...
    'hold',ce.hold,'censored',double(ce.censored),'feasible',double(cs.sroc.feasible),'ff',ce.ff,...
    'B',B,'engaged',double(engaged),'hard_q',hard_q,'reach',zeros(n,1),...
    'nm_s_hi',nan(n,1),'nm_s_wz',nan(n,1),'nm_s_lat',nan(n,1),'nm_Q_tgt',nan(n,1),'nm_amp',nan(n,1),...
    'nm_Fy_req',nan(n,1),'nm_b',nan(n,1));
if nm_on
    m=cs.sroc.nm;d.nm_s_hi=m.s_hi;d.nm_s_wz=m.s_wz;d.nm_s_lat=m.s_lat;d.nm_Q_tgt=min(m.Q_tgt,1e6);d.nm_amp=mean(m.a,2);
    d.lam_lo=cs.sroc.lam(:,1);d.lam_hi=cs.sroc.lam(:,2);d.feasible=m.feasible;
    d.nm_Fy_req=m.Fy_req(:);d.nm_b=b_nm;
end
if nm_on && use_sustain
    d.sustain=m.sustain;d.old_soft_q=old_soft_q;d.load_W=W;d.alpha_rad=obs.alp_external(:);d.roll_N=rc(:);d.Qhat_N=obs.Fx_f(:);
    d.dev=m.dev;d.dev_blend=m.dev_blend;
    if isfield(m,'nn')
        d.nn=struct('weights',m.nn.w,'joint_N',m.nn.joint,'source_tick',m.nn.tick+2000, ...
            'valid',m.nn.live,'proposed',soft_q);
        selected=[m.nn.slice.ok]' & select & m.nn.live;
        d.nn.curve_ok=selected;
        alt=max([m.nn.slice.F]'+rc(:)-c.k_p*W.*max(s1-[m.nn.slice.s]',0)+ce.ff,0);
        base_for_blend=old_soft_q;
        base_for_blend(take)=min(max(qs(take)-c.k_p*W(take).*max(s1(take)-ss(take),0)+ce.ff(take),0),geo(take));
        d.nn.proposed(selected)=min((1-blend(selected)).*base_for_blend(selected)+blend(selected).*alt(selected),geo(selected));
    end
end
if isfield(p,'lossqp')
    d.loss_slope=m.loss_slope;d.loss_source=m.loss_source;d.loss_support=m.loss_support;
    if isfield(p.lossqp,'r2'),d.loss_rolling=m.loss_rolling;d.loss_Fy_slope=m.loss_paired(:,1);d.loss_Fy_floor=m.loss_paired(:,2);end
end
end

function cs=nm_update(cs,ce,obs,W,Fy,p,use_sustain,rc)
% Online low-dimensional update of the 2-D capability (per wheel): amplitude a (traction,
% interval over the lambda family interval) from the OBSERVED Q at the current slip, lateral
% anchor b from the observed axle lateral force, family lambda (sroc_family, Q-s evidence),
% then the working point from capability_2d every refresh_steps.
c=p.sroc;n=4;m=cs.sroc.nm;z=p.dt/(c.nm_tau+p.dt);s=ce.s_f(:);Q=obs.Fx_f(:);lam=cs.sroc.lam;
cl=isfield(c,'nm_closure') && c.nm_closure;
ok=obs.vx>c.vx_min & s>=c.nm_s_excite & s<=c.nm_s_obs_max & Q>0.02*W;
for j=1:2
    ao=Q./max(nm_shape(s,lam(:,j)),1e-3);
    if cl  % A3: identify where THIS hypothesis' shape is well conditioned (S already at low slip)
        ok=obs.vx>c.vx_min & s>=0 & s<=c.nm_s_obs_max & Q>0.02*W & nm_shape(s,lam(:,j))>=c.nm_g_excite;
    end
    new=ok & ~isfinite(m.a(:,j));m.a(new,j)=ao(new);
    u=ok & isfinite(m.a(:,j));m.a(u,j)=m.a(u,j)+z*(ao(u)-m.a(u,j));
end
al=obs.alp_external(:);
if use_sustain && isfield(p,'neural')
    if ~isfield(m,'nn'),m.nn=[];end
    m.nn=nn_state(m.nn,cs.sroc.tick,W,al,s,Q,obs.lossqp_wheel_v,obs.nn_brake,p.neural);
end
if mod(cs.sroc.tick,c.refresh_steps)==0
    lam=sroc_family(ce.lo,ce.hi,ce.censored,W,al,p);cs.sroc.lam=lam;
    if use_sustain && ~isfield(m,'dev_memory'),m.dev_memory=cell(4,1);end
    if cl  % A3 (c03): split each axle's lateral force by modelled per-wheel lateral capacity, not equally
        Fy=nm_lat_split(Fy,W,s,al,lam);
    end
    m.Fy_req=Fy;
    for i=1:n
        w=min(max(W(i),2000),4250);a0=min(abs(rad2deg(al(i))),12);
        PS=contact_v4('S',w,min(max(s(i),0),.7),a0);
        fym=(1-mean(lam(i,:)))*W(i)*nm_lat_H(s(i),a0)+mean(lam(i,:))*abs(W(i)/w*PS(2));
        if abs(rad2deg(al(i)))>1 && abs(Fy(i))>0.05*W(i)
            bo=abs(Fy(i))/max(fym,1e-6);
            if bo>=1/3 && bo<=3          % lateral model explains the observed lateral force
                if ~isfinite(m.b(i)),m.b(i)=1;end
                m.b(i)=m.b(i)+min(c.refresh_steps*z,1)*(bo-m.b(i));
            else                         % falsified for this wheel/state (e.g. bank H lateral): no restriction
                m.b(i)=nan;
            end
        end
        st=struct('s',s(i),'W',W(i),'alpha',al(i),'lam',lam(i,:),'a',m.a(i,:),'b',m.b(i),'vx',obs.vx,'T',obs.T_raw(i),'aw',cs.sroc.aw(i));
        dm=struct('Fy_req',Fy(i));if cl,dm.infeasible_policy='zero';end
        o=capability_2d(st,struct('alpha_band',c.alpha_band,'load_rel',c.load_rel(i)),dm,c.nm_mode,p);
        if use_sustain
            % Retain the existing lateral model and nominal data coverage;
            % evaluate the motor curve at the SAME slip and wheel speed.
            v=cs.sroc.vw(i);
            supported=obs.vx>c.vx_min && v>0 && W(i)>=2000 && W(i)<=4250 && abs(al(i))<=c.alpha_max && isfinite(m.b(i));
            Q=o.Q_cons; if ~supported,Q(:)=nan;end
            rpm=[0 128.04 256.08 384.12 512.16 640.2 768.25 896.29 1024.3 1152.4 1536.5];
            tq=[297.76 297.76 282.55 187.63 140.45 112.18 93.376 79.972 70.011 63.197 46.567];
            mcap=min(p.Tmax,max(0,interp1(rpm,tq,(v./(p.r*(1-o.s))+p.align.guard_horizon_s*p.align.motor_peak_Nm/p.J)*60/(2*pi),'linear','extrap')))/p.r;
            m.sustain(i)=sustain_slice(o.s,Q,o.Fy_cap,Fy(i),o.s_wz,mcap,rc(i),obs.Fx_f(i));
            [m.dev(i),m.dev_memory{i}]=dev_sustain(W(i),rad2deg(al(i)),s(i),Qhat(obs,i),Fy(i),v,o.s_wz,p,m.dev_memory{i});
            m.dev_blend(i)=mean(lam(i,:))*double(m.dev(i).ok);
            if isfield(m,'nn') && m.nn.live(i) && m.dev_blend(i)>0
                m.nn.slice(i)=nn_sustain(W(i),rad2deg(al(i)),s(i),Fy(i),v,o.s_wz,p,m.nn.w(i,2));
            end
            if isfield(p,'lossqp')
                smax=(1-lam(i,:))*p.lossqp.family_s_max(1)+lam(i,:)*p.lossqp.family_s_max(2);
                sv=nan; rw=p.r*obs.om_raw(i);
                if rw>0,sv=1-obs.lossqp_wheel_v(i)/rw;end
                [m.loss_slope(i,:),m.loss_source(i,1),m.loss_support(i,:),paired]=lossqp_response( ...
                    o,m.dev(i),m.dev_blend(i),W(i),rad2deg(al(i)),sv,min(smax));
                if isfield(p.lossqp,'r2')
                    hs=mean(lam(i,:)); rh=max(c.R_prior.H(1)*W(i)+c.R_prior.H(2),0);
                    rs=max(c.R_prior.S(1)*W(i)+c.R_prior.S(2),0); rr=(1-hs)*rh+hs*rs;
                    m.loss_rolling(i,1)=rr; m.loss_paired(i,:)=paired;
                end
            end
        end
        m.s_hi(i)=o.s_hi;m.s_wz(i)=o.s_wz;m.s_lat(i)=o.s_lat;m.Q_tgt(i)=o.Q_tgt;m.Q_wz(i)=o.Q_wz;m.feasible(i)=o.feasible;
        m.Q_wz_perm(i)=o.Q_wz_perm;m.reach_binds(i)=o.reach_binds;if cl || (isfield(c,'tp_perm') && c.tp_perm),m.unresolved(i)=diff(lam(i,:))>=c.nm_unresolved;end
    end
end
cs.sroc.nm=m;
end

function y=Qhat(obs,i), y=obs.Fx_f(i); end
