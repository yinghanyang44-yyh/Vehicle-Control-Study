function [Fx,ok,cap,gross,d,st]=sroc_allocate(Fd,model,b,negative,soft,p,rc,omega,st,hard,eng)
% SROC-SLIP-RECOVERY-001 (R3): optional 10th input 'hard' = net-force slip-recovery
% authorisation (B_auth - rc). It tightens the per-wheel motor bound 'cap' BEFORE the
% traction floor, yaw extremes and corridor are formed, so (i) it cannot be bought
% back by priced slack, traction or yaw demand, and (ii) floor and corridor are
% recomputed on the reduced box and stay feasible (traction/yaw requests are relaxed
% instead of the slipping wheel being re-authorised). A recovery-limited wheel is also
% confined to non-negative gross torque (its lower bound is raised to -rc): drive is
% withdrawn, never replaced by reverse braking torque (found necessary in development:
% with a relaxed floor the yaw term otherwise braked a slipping wheel). If the 50 ms command slew prevents reaching it this tick, the slew
% wins and the excess is reported as d.reach_err (transient reachability error, N).
% While any wheel is recovery-limited, the 95% traction floor protects only the
% YAW-NEUTRAL available force, sum over axles of 2*min(safe_L,safe_R): a hard floor on
% the full sum would force the non-slipping side to compensate and impose a left/right
% drive imbalance the yaw corridor must accept (found in dev run dev_M2_CAP_01, yaw RMS
% +351%). Traction above that level is still requested through the Fd objective term.
% Option p.sroc.rec_yaw_priority (A1-Y): during recovery the Fd objective target is
% also capped at that yaw-neutral available force.
% hard=+inf (or omitted) reproduces the frozen finalfix allocator exactly.
% FINALFIX (OFFROAD2D-SROC-FINALIZATION-001): reduced-dimension QP, numerically
% identical problem to the frozen R2 sroc_allocate (kept as sroc_allocate_r2.m).
% Root cause of the S2/CAP failures (t=2.0850/2.2015/2.2020 s): all four soft caps
% exceeded the hard feasible upper bound qu, so every slack was boxed to
% [0,1e-6] kN and interior-point quadprog hit its iteration limit (exitflag 0).
% Changes (exact up to the stated tolerance, proofs in report 034):
%  (1) slack sigma_i and its row are ELIMINATED when the gap g_i=qu_i-soft_i < delta
%      (delta=1 N): for g_i<=0 every hard-feasible Fx_i satisfies the soft cap, so
%      sigma_i*=0 exactly; for 0<g_i<delta the soft cap can be exceeded by at most
%      g_i<1 N without price (bounded deviation, far below the 5 N activity tolerance);
%  (2) kept slacks use the EXACT box [0,g_i] (width >= 1 N); the frozen +1e-6 kN pad is
%      removed. An unbounded slack was tried in development and made interior-point
%      fail on H2 (2/320 states) - documented in report 034;
%  (3) if interior-point still returns exitflag<=0, the SAME QP is re-solved with the
%      active-set method before the frozen anchor fallback; d.solver records which.
% Objective, weights, price, hard bounds, slew, floor and yaw corridor unchanged.
% PR25 closure_allocate extended by ONE element: a soft slip-referenced
% capability Fx_i <= soft_i + sigma_i, sigma_i>=0, priced price*(sigma/1000)^2.
% Everything else (motor envelope, command slew, yaw corridor and priority,
% null-space continuity preference, objective scales) is copied unchanged.
% The 95% traction floor now protects only SLIP-SAFE available force, so it can
% no longer force wheels past their observed capability.
% soft: net-force soft cap [N] (= r^-1*torque capability - rc). Units SI.
rpm=[0 128.04 256.08 384.12 512.16 640.2 768.25 896.29 1024.3 1152.4 1536.5];
curve=[297.76 297.76 282.55 187.63 140.45 112.18 93.376 79.972 70.011 63.197 46.567];
guard=abs(omega(:))+p.align.guard_horizon_s*p.align.motor_peak_Nm/p.J;
Tlim=min(p.Tmax,max(0,interp1(rpm,curve,guard*60/(2*pi),'linear','extrap')));
if isempty(st),st=struct('T',zeros(4,1),'moment',0);end
loss_on=isfield(p,'lossqp') && isfield(model,'lossqp');
r2_on=loss_on && isfield(p.lossqp,'r2') && isfield(model.lossqp,'r2');
window_r2=r2_on && isfield(model.lossqp.r2,'window_r2') && model.lossqp.r2.window_r2;
traction_on=r2_on && ~window_r2;
prior_T=st.T;
anchor=min(max(prior_T,-Tlim),Tlim);
if r2_on
    l=lossqp_terms(model.lossqp,anchor/p.r-rc,rc,p);
    credit=lossqp_r2_budget(model.lossqp.r2,l,b,Fd);
end
cap=max(min(b,Tlim/p.r-rc),0);lo=-max(min(negative,Tlim/p.r+rc),0);
if nargin<10 || isempty(hard),hard=inf(4,1);end
nm=isfield(p.sroc,'nm_mode') && ~strcmp(p.sroc.nm_mode,'off');
if nargin<11 || isempty(eng),eng=isfinite(hard(:));end,eng=logical(eng(:)); % A1: engaged == hard-limited
if nm
    % NET-MOBILITY (A2): every wheel carries a hard working-zone cap, but only R3-engaged wheels are
    % confined to non-negative torque; their lower bound is opened down to exactly zero torque so the
    % hard bound is reachable even when the 'negative' budget is below rc (dev run nmdev2_H2 finding).
    held=eng | hard(:)<cap-1;     % wheels held by a hard capability bound (working-zone cap or R3)
    lo(held)=-rc(held);cap=max(min(cap,hard(:)),lo);  % held wheels: gross torque in [0,cap], never braking
else
    cap=max(min(cap,hard(:)),lo);   % R3 hard slip-recovery authorisation (identity for hard=inf)
    lo(eng)=min(max(lo(eng),-rc(eng)),cap(eng)); % R3: a recovering wheel gets gross torque in [0,B_auth*r], never braking
    held=eng;
end
base_cap=cap;
if r2_on
    % Expand only the positive cap, after legacy held/brake classification.
    credited=max(min(b(:)+credit,Tlim/p.r-rc),0);
    cap=max(base_cap,min(credited,hard(:)));
    credit=cap-base_cap;
end
tl=(lo+rc)*p.r;tu=(cap+rc)*p.r;step=p.v4.torque_rate_Nm_s*p.dt;
forced=any(abs(anchor-st.T)>step+1e-7);
rl=max(-Tlim,anchor-step);ru=min(Tlim,anchor+step);
tlq=max(tl,rl);tuq=min(tu,ru);
below=tu<rl;above=tl>ru;tlq(below)=rl(below);tuq(below)=rl(below);
tlq(above)=ru(above);tuq(above)=ru(above);
ql=tlq/p.r-rc;qu=tuq/p.r-rc;
soft=soft(:);safe=min(base_cap,max(soft,lo));
if any(held),safe=[1;1;1;1].*[min(safe(1:2));min(safe(1:2));min(safe(3:4));min(safe(3:4))];end % R3 yaw-neutral floor
available=min(max(Fd,0),sum(safe));global_floor=max(sum(lo),(1-p.yaw.traction_allowance)*available);
floor_qu=qu;
if r2_on
    % Preserve the old slew-reachable floor even if credit raises qu.
    floor_qu=min(ru,max(rl,(base_cap+rc)*p.r))/p.r-rc;
end
floor=max(sum(ql),min(global_floor,sum(floor_qu)));
alpha=1-exp(-p.yaw.motor_horizon/.05);row=alpha*model.row(:)*p.r;
raw=model.desired-model.acceleration+alpha*model.row'*(model.T_baseline-rc*p.r);
[mn,~]=linear_extreme(row,lo,cap,global_floor);[negmx,~]=linear_extreme(-row,lo,cap,global_floor);mx=-negmx;
[rate_min,~]=linear_extreme(row,ql,qu,floor);[rate_negmax,~]=linear_extreme(-row,ql,qu,floor);
target=min(max(raw,mn),mx);reg=sqrt(p.yaw.regularization);
admitted=min(max(target,rate_min),-rate_negmax);
slip=zeros(4,1);if isfield(model,'slip_drive'),slip=max(model.slip_drive,0);end
contrast=abs(mean(slip([1 3]))-mean(slip([2 4])));
priority=min(contrast/.15,1);
corridor=(1-.95*priority)*max(-rate_negmax-rate_min,0)+1e-8;
lower_yaw=max(rate_min,admitted-corridor);upper_yaw=min(-rate_negmax,admitted+corridor);
if isfield(p.sroc,'tp_e_yaw') && p.sroc.tp_e_yaw>0 % SROC-TRACTION-PRIORITY-001 (epsilon-constraint; off = A2 bit-identical)
    % Yaw-rate tolerance e_yaw maps to an acceleration band target +- e_yaw/rate_tau (target already holds the
    % (r_des-r)/rate_tau feedback, so the band keeps |r-r_des| within about e_yaw). The heterogeneous-ground 5% corridor
    % may be widened to this band, never narrowed; the band is absolute around target, clipped to the slew-reachable range.
    eb=p.sroc.tp_e_yaw/p.yaw.rate_tau;
    lower_yaw=min(lower_yaw,max(rate_min,min(target-eb,-rate_negmax)));upper_yaw=max(upper_yaw,min(-rate_negmax,max(target+eb,rate_min)));
    if isfield(p.sroc,'tp_yaw_w') && p.sroc.tp_yaw_w<1 % traction-first inside the band: the band becomes the only hard yaw limit in every scene
        lower_yaw=max(rate_min,min(target-eb,-rate_negmax));upper_yaw=min(-rate_negmax,max(target+eb,rate_min));
    end
end
if r2_on
    e=abs(model.lossqp.r2.yaw_error); c2=p.lossqp.r2;
    mix=min(max((e-c2.deadzone_rad_s)/(c2.release_rad_s-c2.deadzone_rad_s),0),1);
    old_yaw=[lower_yaw,upper_yaw]; relax=(1-mix)*c2.release_rad_s/p.yaw.rate_tau;
    lower_yaw=max(rate_min,lower_yaw-relax);upper_yaw=min(-rate_negmax,upper_yaw+relax);
end
A=[ones(1,4);model.row'];N=eye(4)-A'*((A*A')\A);
excess=min(max((slip-.12)/(.30-.12),0),1);
preferred=st.T-N*(Tlim.*excess);
if loss_on,preferred=st.T;end % remove the replaced 12%-only preference, keep continuity
preference_shift=preferred-st.T;
% decision z=[Fx/1000; sigma_J/1000], J = wheels whose soft cap can bind
delta_elim=1;                          % [N] elimination tolerance (< 5 N active_tol)
gap=qu-soft;J=find(gap>=delta_elim);m=numel(J);E=zeros(4,m);E(sub2ind([4 m],J(:)',1:m))=1;
ws=sqrt(p.sroc.price);
yw=1;if isfield(p.sroc,'tp_yaw_w') && isfield(p.sroc,'tp_e_yaw') && p.sroc.tp_e_yaw>0,yw=sqrt(p.sroc.tp_yaw_w);end % SROC-TRACTION-PRIORITY-001 (1 = A2)
if loss_on,yw=yw*sqrt(p.lossqp.yaw_weight);end % cost only; the yaw rows above are unchanged
if r2_on,yw=yw*mix;end
B=[ones(1,4),zeros(1,m);yw*row'*1000/p.yaw.accel_scale,zeros(1,m);reg*1000*p.r/297.76*eye(4),zeros(4,m);zeros(m,4),ws*eye(m)];
Fd_obj=Fd;if any(held) && isfield(p.sroc,'rec_yaw_priority') && p.sroc.rec_yaw_priority,Fd_obj=available;end
targetB=[Fd_obj/1000;yw*target/p.yaw.accel_scale;reg*(preferred-rc*p.r)/297.76;zeros(m,1)];
Ain=[-ones(1,4),zeros(1,m);1000*row'/p.yaw.accel_scale,zeros(1,m);-1000*row'/p.yaw.accel_scale,zeros(1,m);E',-eye(m)];
bin=[-floor/1000;upper_yaw/p.yaw.accel_scale;-lower_yaw/p.yaw.accel_scale;soft(J)/1000];
lb=[ql/1000;zeros(m,1)];ub=[qu/1000;gap(J)/1000];
opts=optimoptions('quadprog','Display','off','Algorithm','interior-point-convex');
H=2*(B'*B);H=(H+H')/2;
f=-2*B'*targetB;
loss=struct('yaw_interval',[lower_yaw,upper_yaw],'lower',ql,'upper',qu);
if loss_on
    if r2_on
        l=lossqp_terms(model.lossqp,l.reference_x_N,rc,p,ql,qu);
    else
        l=lossqp_terms(model.lossqp,anchor/p.r-rc,rc,p);
    end
    g=l.dP_dFcmd_W_per_N; c=l.curvature_W_per_N2; x0=l.reference_x_N;
    H(1:4,1:4)=H(1:4,1:4)+diag(2e6*c/p.lossqp.power_scale_W);
    f(1:4)=f(1:4)+1000*(g-2*c.*x0)/p.lossqp.power_scale_W;
    if r2_on
        o2=lossqp_r2_objective(model.lossqp.r2,l,Fd,p);
        if window_r2
            % Original R2 cost, with its sparse contact term and no total equality.
            f(1:4)=f(1:4)-1000*o2.traction_weight*o2.gain_X_per_Fcmd/p.lossqp.r2.force_scale_N;
        else
            % The sparse response is diagnostic. The priority is total net command.
            [target_force,seed,tf]=traction_target(Fd,ql,qu,floor,row,lower_yaw,upper_yaw);
            Eeq=[ones(1,4),zeros(1,m)]; beq=target_force/1000;
            seed=[seed;max(seed(J)-soft(J),0)]/1000;
            assert(verified_target(seed,Eeq,beq,Ain,bin,lb,ub),'TRACTION_FIRST_INVALID_WITNESS');
        end
        o2.yaw_cost_multiplier=yw^2;o2.yaw_interval_before_release=old_yaw;o2.budget_credit_N=credit;
        o2.rolling_proxy_N=model.lossqp.r2.rolling;l.r2=o2;
    end
    l.yaw_interval=loss.yaw_interval;l.lower=ql;l.upper=qu;loss=l;
end
if ~traction_on, Eeq=[];beq=[];seed=[];end
[z,~,flag,out]=quadprog(H,f,Ain,bin,Eeq,beq,lb,ub,[],opts);solver='interior-point';
ok=flag>0 && (~traction_on || verified_target(z,Eeq,beq,Ain,bin,lb,ub));
if ~ok % Use the selected QP again with the original seed for the selected route.
    if ~traction_on
        x=min(max(anchor/p.r-rc,ql),qu);
        seed=[x;min(max(x(J)-soft(J),0),gap(J))]/1000;
    end
    oas=optimoptions('quadprog','Display','off','Algorithm','active-set','MaxIterations',1000);
    [z,~,flag,out]=quadprog(H,f,Ain,bin,Eeq,beq,lb,ub,seed,oas);solver='active-set';
    ok=flag>0 && (~traction_on || verified_target(z,Eeq,beq,Ain,bin,lb,ub));
end
if traction_on && ~ok
    z=seed;solver='traction-witness'; % Certified same box, yaw, floor and total.
end
if traction_on || ok,Fx=1000*z(1:4);else,Fx=anchor/p.r-rc;solver='anchor-fallback';end
Fx=min(max(Fx,ql),qu);sigma=max(Fx-soft,0);st.T=(Fx+rc)*p.r;st.moment=p.Iz*(row'*Fx);gross=cap+rc;
model_overrun=max([Fx-cap,lo-Fx,zeros(4,1)],[],2);
pred=model.acceleration+alpha*model.row'*(st.T-model.T_baseline);
viol=max([0;Fx-qu;ql-Fx;floor-sum(Fx);(row'*Fx-upper_yaw)*1000;(lower_yaw-row'*Fx)*1000]);
d=struct('raw',p.Iz*raw,'target',p.Iz*target,'lo',p.Iz*mn,'hi',p.Iz*mx,'force_feasible',min(max(Fd,sum(lo)),sum(cap)),...
 'torque_limit',max(Tlim),'perwheel_torque_limit',Tlim,'lower',lo,'exitflag',flag,'iterations',out.iterations,...
 'active',sum(abs(Fx-cap)<1|abs(Fx-lo)<1),'max_violation',viol,...
 'moment',st.moment,'yaw_deficit',p.Iz*(raw-row'*Fx),'rate_relaxed',double(forced),...
 'achieved_yaw',p.geom.mz'*Fx,'accel_predicted',pred,'accel_desired',model.desired,'accel_measured',model.acceleration,...
 'accel_lower',model.acceleration+mn-alpha*model.row'*(model.T_baseline-rc*p.r),...
 'accel_upper',model.acceleration+mx-alpha*model.row'*(model.T_baseline-rc*p.r),'force_floor',floor,'row',row,...
 'preference_shift',preference_shift,'model_overrun',model_overrun,'rate_accel_lower',model.acceleration+rate_min-alpha*model.row'*(model.T_baseline-rc*p.r),...
 'rate_accel_upper',model.acceleration-rate_negmax-alpha*model.row'*(model.T_baseline-rc*p.r),...
 'slack',sigma,'soft',soft,'safe_available',available,'slack_vars',m,'eliminated',4-m,'solver',solver,...
 'reach_err',max(Fx-max(hard(:),lo),0),'hard',hard(:));
d.lossqp=loss;
if loss_on
    dx=Fx-loss.reference_x_N;
    d.lossqp.predicted_change_W=sum(loss.dP_dFcmd_W_per_N.*dx+loss.curvature_W_per_N2.*dx.^2);
    if r2_on
        d.lossqp.r2.predicted_body_force_change_N=loss.r2.gain_X_per_Fcmd'*dx;
        if traction_on
            mode='traction_first';
            tf.secondary_ok=ok;
            d.lossqp.traction_first=tf;
        else
            mode='r2';
        end
        d.lossqp.traction_window=struct('route',mode,'achieved_N',sum(Fx),'floor_N',floor, ...
            'yaw_value',row'*Fx,'yaw_row',row,'max_violation',viol,'qp_ok',ok, ...
            'prior_T_Nm',prior_T,'anchor_T_Nm',anchor,'step_Nm',step, ...
            'recovery_unreachable_N',d.reach_err,'work_upper_N',cap, ...
            'rate_lower_N',rl/p.r-rc,'rate_upper_N',ru/p.r-rc,'soft_N',soft);
    end
end
end
function [v,x]=linear_extreme(c,lo,hi,floor)
x=lo;x(c<0)=hi(c<0);need=max(floor-sum(x),0);[~,order]=sort(c);
for j=order'
 inc=min(need,hi(j)-x(j));x(j)=x(j)+inc;need=need-inc;
end
v=c'*x;
end


function [goal,x,d]=traction_target(Fd,lo,hi,floor,row,ylo,yhi)
% With the yaw interval only, projection onto sum(x) is [sum(a),sum(b)].
% Starting at either box corner, satisfy the violated yaw side with the
% fewest newtons. Greedy ordering is exact for a single linear inequality.
a=yaw_corner(lo,hi-lo,row,ylo,yhi);
b=yaw_corner(hi,lo-hi,row,ylo,yhi);
left=sum(a);right=sum(b);
effective_min=max(left,floor);
tol=1e-6; % N, roundoff check only.
assert(all(isfinite([left;right;effective_min;Fd])) && effective_min<=right+tol, ...
    'TRACTION_FIRST_INCONSISTENT_DOMAIN');
goal=min(right,max(effective_min,Fd));
x=b;
if right-left>tol
    x=a+(b-a)*((goal-left)/(right-left));
end
d=struct('demand_N',Fd,'minimum_N',effective_min,'maximum_N',right, ...
    'target_N',goal,'box_maximum_N',sum(hi),'floor_N',floor);
end

function x=yaw_corner(x,delta,row,ylo,yhi)
v=row'*x;
if v>=ylo && v<=yhi,return;end
direction=1;
need=ylo-v;
if v>yhi,direction=-1;need=v-yhi;end
unit=sign(delta);
gain=direction*row.*unit;
[~,order]=sort(gain,'descend');
for j=order'
    if need<=0 || gain(j)<=0,break;end
    step=min(abs(delta(j)),need/gain(j));
    x(j)=x(j)+unit(j)*step;
    need=need-gain(j)*step;
end
end

function yes=verified_target(z,Eeq,beq,Ain,bin,lb,ub)
% Check the returned force after the same bound clipping used for emission.
yes=numel(z)==numel(lb) && all(isfinite(z));
if ~yes,return;end
tol=1e-7; % kN for force rows, normalized units for yaw rows.
yes=all([lb-z;z-ub]<=tol);
z=min(max(z,lb),ub);
yes=yes && all(Ain*z-bin<=tol) && abs(Eeq*z-beq)<=tol;
end
