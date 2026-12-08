function [q,goal,d,s]=dctg_control(Y,e,s,held,c,entry,W,inTransit,prevWheel,traded)
% One allocation chain. All cuts/permits are recomputed, only WREB intent latches.
f=Y.front;r=Y.rear;k=Y.tick;m=r.phys_actual;
if nargin<8,inTransit=false;end
if nargin<9,prevWheel=nan(1,4);end
if nargin<10,traded=false;end
keep=[0 0];retained=0;path='NO_WRITE';
first=isempty(s);q=held;
if first
    s=struct('total',max(0,f.actual_Nm+sum(r.halfshaft_Nm)), ...
        'load',[],'event_key',[],'action',0,'J',nan(3,2),'timing',nan(3,2),'expl',nan(3,2),'loss',nan(3,2),'explore',false);
    s.flight=[];s.history=cell(4,4);s.scope=[];s.axle=[];
end
frontMap=NaN;
if f.valid && f.cap_valid,frontMap=min(1800,(f.engine_cap_Nm+f.p2_cap_Nm)*f.gain);end
frontGround=openCap(e.upper_Nm(1:2));frontLb=2*min(e.lower_Nm(1:2));
srcLo=frontMap;
if e.quadrant(1)==0,srcLo=min(1800,f.p2_cap_Nm*f.gain);end
frontLo=min(frontLb,srcLo);frontHi=strictMin(frontGround,frontMap);
if ~isfinite(frontLo) || e.unverified(1),frontLo=0;end
if e.unverified(1),frontHi=NaN;end
R=nan(4,2);Rlb=2*min(e.lower_Nm(3:4));Rhi=openCap(e.upper_Nm(3:4));
for mode=1:4
    lo=Rlb;hi=Rhi;
    if mode==4
        lo=sum(e.lower_Nm(3:4));delta=r.dT_max_Nm(4);
        if isfinite(delta),lo=min(lo,Rlb+delta);end
        hi=sum(e.upper_Nm(3:4));if isfinite(delta),hi=min(hi,Rhi+delta,'omitnan');end
    end
    R(mode,:)=[min(lo,r.TR_max_Nm(mode)),strictMin(hi,r.TR_max_Nm(mode))];
    if ~isfinite(r.TR_max_Nm(mode)),R(mode,1)=0;end
    if e.unverified(2),R(mode,:)=[0 NaN];end
end
key=[e.quadrant e.unverified double(r.ack) r.phase r.fault r.timeout r.ready f.valid Y.hv.valid ...
    r.phys_actual f.gear_actual f.shift_active f.engine_cap_Nm f.p2_cap_Nm ...
    r.TR_max_Nm r.dT_max_Nm Y.hv.P_batt_drive_avail_W r.drive_allocated_W];
event=first || e.support_event || any(e.class==3) || ~isequaln(s.event_key,key);
s.event_key=key;
% Prior ordinary write -> current delivered halfshafts and reactions. A transit
% or admission clears prevWheel at the sole publisher, even if hardware is in HOLD.
load=struct('k',k,'mode',m,'domain',Y.ground.domain_code(3:4), ...
    'issued',prevWheel(3:4),'actual',r.halfshaft_Nm,'Q',Y.ground.reaction_q_N(3:4), ...
    'cut',e.upper_Nm(3:4),'class',e.class(3:4),'valid',false);
load.valid=all(W(1:2)) && any(load.issued>0) && any(load.actual>0) && ...
    all(isfinite([load.issued load.actual load.Q load.domain])) && ...
    all(Y.ground.supported(3:4)==1) && all(Y.omega_radps(3:4)>=0) && ~any(e.unverified);
prior=s.load;s.load=load;
comparable=load.valid && ~isempty(prior) && prior.valid && prior.k==k-1 && ...
    prior.mode==m && isequal(load.domain,prior.domain);
newLoad=comparable && (~isequal(load.actual,prior.actual) || ~isequal(load.Q,prior.Q) || ...
    ~isequaln(load.cut,prior.cut));
exhausted=false;
if comparable && ismember(m,[2 4]) && isfinite(e.demand_N(1)) && isfinite(R(m,2))
    pin=isfinite(load.cut) & load.cut<=prior.cut & prior.class==3 & load.class==3;
    tested=load.issued>0 & load.actual>=load.issued & load.issued>=prior.cut & ...
        load.actual>=prior.actual & load.Q<=prior.Q;
    exhausted=any(pin & tested) && sum(load.issued)>=R(m,2) && ...
        frontMap+R(m,2)<Y.radius_m*e.demand_N(1);
end
scope=[Y.ground.domain_code,Y.ground.supported,f.gear_actual,Y.intent_N,sign(Y.motion.speed_mps)];
if ~isequal(scope,s.scope) || r.fault || r.timeout || ~Y.hv.valid
    s.flight=[];s.history=cell(4,4);
end
s.scope=scope;
[s.flight,s.history]=dctg_trade_data(Y,s.flight,s.history,0,comparable);
trade=struct('advantage_Ns',nan(1,4),'loss_Ns',nan(1,4));
if traded && newLoad,event=true;end
if event && ismember(m,1:4)
    horizon=min(10,max(0,(entry+10000-k)*.001));
    if Y.motion.speed_mps>0 && Y.motion.response_mps2<0
        horizon=min(horizon,-Y.motion.speed_mps/Y.motion.response_mps2);
    end
    if traded && comparable && all(isfinite([frontHi e.demand_N])) && ismember(m,1:4)
        for next=[2 4]
            cost=s.history{m,next};
            if isempty(cost) || cost.last>=k || ~isequal(cost.domain,Y.ground.domain_code) || ...
                    cost.gear~=f.gear_actual || cost.intent~=Y.intent_N || ...
                    cost.speed_sign~=sign(Y.motion.speed_mps) || ~isfinite(R(m,2)),continue,end
            gross=min(cost.loaded_F_eq_N,(frontLo+R(next,1))/Y.radius_m);
            holdUpper=(frontHi+R(m,2))/Y.radius_m;
            trade.loss_Ns(next)=cost.loss_Ns;
            trade.advantage_Ns(next)=horizon*(gross-e.demand_N(2)-holdUpper+e.demand_N(1))-cost.loss_Ns;
        end
    end
    [s.action,s.J,s.timing,s.expl,s.loss,s.explore]=wreb(m,R,[frontLo frontHi],e.demand_N,Y.radius_m, ...
        horizon,c,r.ready && r.ack && ~r.busy && r.phase==0,any(e.unverified),Rhi,traded,exhausted,trade);
end
goal=s.action;
if traded && ~(comparable && event),goal=0;end
if ~ismember(m,1:4)
    capRear=0;actualR=[0 NaN];
else
    capRear=r.TR_max_Nm(m);actualR=R(m,:);
    if isfinite(actualR(2)),capRear=min(capRear,actualR(2));end
end
capFront=frontMap;
if isfinite(frontHi),capFront=min(capFront,frontHi);end
if ~W(1),capFront=max(0,f.actual_Nm);end
if ~W(2),capRear=max(0,sum(r.halfshaft_Nm));end
if W(2),capRear=min(capRear,r.restored_cap_Nm);end
if ~isfinite(capFront),capFront=0;end
if ~isfinite(capRear),capRear=0;end
actual=[f.actual_Nm sum(r.halfshaft_Nm)];
switching=inTransit || (W(3) && ismember(goal,[2 4]) && goal~=m);
[order,s.axle]=dctg_axle_order(Y,W,~switching && ~any(e.unverified),actual,s.axle);
if any(W(1:2))
    rise=abs(Y.motion.speed_mps)<=.05 || Y.motion.response_mps2<c.accel_target_mps2;
    s.total=min(max(0,s.total),capFront+capRear);
    if rise
        % Release the observed traction deficit in one request. The owner's
        % existing positive driving request supplies the fallback when the
        % receiver has no matched estimate; hardware headroom is not demand.
        target_N=Y.intent_N;
        if isfinite(e.demand_N(1)),target_N=e.demand_N(1)+Y.mass_kg*c.accel_target_mps2;end
        s.total=min(capFront+capRear,max(s.total,Y.radius_m*max(0,target_N)));
    end
    cap=[capFront capRear]; dt=0;
    if all(W(1:2)) && ~switching
        [tf,tr,keep,path]=dctg_axle_split(s.total,cap,actual,e.class,order);
    else
        % MSS or TCU owns a port. Preserve the existing transaction write path.
        tf=min(s.total,capFront);tr=min(max(0,s.total-tf),capRear);path='TRANSACTION';
    end
    if W(1)
        shaft=max(0,tf)/f.gain;p2=f.p2_cap_Nm;
        speed=abs(mean(Y.omega_radps(1:2))*f.ratio_blend);
        if speed>=1
            if isfinite(f.p2_dc_remaining_W)
                p2=min(p2,max(0,f.p2_dc_remaining_W)*c.p2_eff/speed);
            else,p2=0;end
        end
        q(2)=min(shaft,p2);q(1)=min(f.engine_cap_Nm,max(0,shaft-q(2)));
    end
    if W(2) && ismember(m,[1 2 4])
        u=e.upper_Nm(3:4);
        if m==4
            if all(isfinite(u)),tr=min(tr,sum(u));end
            left=u(1);rightCap=u(2);
            if isnan(left),left=Inf;end
            if isnan(rightCap),rightCap=Inf;end
            right=min(max(tr/2,tr-left),rightCap);
            dt=2*right-tr;
            if isfinite(r.dT_max_Nm(4)),dt=sign(dt)*min(abs(dt),r.dT_max_Nm(4));end
            tr=min(tr,min(2*[left rightCap]+[dt,-dt]));
        end
        if isfield(r,'rows_A')
            used=r.rows_A*[tr;dt];pos=used>r.rows_b & used>0;
            if any(pos)
                scale=max(0,min(r.rows_b(pos)./used(pos)));tr=tr*scale;dt=dt*scale;
            end
        end
        [gm,ga,gd]=dctg_gains(Y,m,tr,-dt);
        aux=0;if m==4,aux=dt/gd;end
        q(3:4)=[(tr-ga*aux)/gm,aux];
        if m==2,retained=min(keep(2),tr);end
    end
end
label='UNKNOWN';
if any(e.class==3),label='GROUND';
elseif any(e.source==1),label='UNSUPPORTED';
elseif any(e.unverified),label='QUADRANT_UNVERIFIED';
elseif r.busy || r.phase~=0,label='TIME';
elseif isfinite(frontHi) && frontHi==frontGround,label='GROUND';
elseif isfinite(actualR(2)) && actualR(2)==Rhi,label='COUPLING';
elseif isfinite(frontHi) && f.shift_active,label='GEAR';
elseif isfinite(frontHi) && frontHi==frontMap,label='SOURCE';end
d=struct('event',event,'class',e.class,'quadrant',e.quadrant,'q_a_default',m==4 && (~isfield(r,'aux_relative_radps') || ~isfinite(r.aux_relative_radps)),'model_zero',e.model_zero, ...
    'front_source_bound',isfinite(frontMap) && frontMap<1800 && s.total>=frontMap && ...
    ~e.unverified(1) && (~isfinite(frontGround) || frontGround>frontMap), ...
    'source',e.source,'bottleneck',label,'front_interval_Nm',[frontLo frontHi], ...
    'rear_intervals_Nm',R,'ground_interval_Nm',[e.lower_Nm;e.upper_Nm], ...
    'action',goal,'prior_transaction',traded,'comparable_load',comparable, ...
    'observed_route_loss_Ns',trade.loss_Ns,'conditional_net_advantage_Ns',trade.advantage_Ns, ...
    'tested_current_cut_inadequate',exhausted,'explore_only',s.explore,'J_guar_Ns',s.J,'J_expl_Ns',s.expl, ...
    'lg_retained_Nm',retained,'axle_keep_Nm',keep,'axle_order',order,'axle_split_path',path,'J_loss_Ns',s.loss,'edge_s',s.timing,'total_Nm',s.total, ...
    'demand_N',e.demand_N,'F_eq_N',e.F_act_N);
end

function u=openCap(v)
u=2*min(v,[],'omitnan');
end

function z=strictMin(a,b)
if isnan(a) || isnan(b),z=NaN;else,z=min(a,b);end
end

function [goal,J,times,expl,loss,explore]=wreb(m,R,F,D,r,W,c,engaged,unverified,rearGround,traded,exhausted,trade)
goal=0;J=nan(3,2);times=nan(3,2);expl=J;loss=J;explore=false;modes=[m 2 4];
demandKnown=isfinite(D(1));
hiD=D(2);if isnan(hiD),hiD=D(1);end
old=R(m,:);if ~engaged,old(1)=0;end
allowed=[true,ismember(m,[1 3 4]),m==2 && isfinite(rearGround) && rearGround<=R(2,2)];
basis=nan(3,1);
cur=(F(1)+old(1))/r;
for i=1:3
    if ~allowed(i),continue,end
    dest=modes(i);cost=[0 0];
    if m~=dest
        cost=reshape(c.edges_s(m,dest,:),1,2);
        if ismember(m,[2 4]) && ismember(dest,[2 4])
            cost=reshape(c.edges_s(m,1,:),1,2)+reshape(c.edges_s(1,dest,:),1,2);
        end
    end
    times(i,:)=cost;
    if ~all(isfinite(cost)),continue,end
    if dest==m
        basis(i)=max(0,cur-hiD)*W;loss(i,:)=[0 0];
    else
        rate=4*300;if dest==2,rate=rate*(1+3.6*.96*.98);end
        rest=R(dest,1)/rate;
        for j=1:2
            ta=min(W,cost(j));tr=min(max(0,W-ta),rest);
            slope=rate/r;v0=F(1)/r-hiD;
            start=min(tr,max(0,-v0/slope));
            ramp=max(0,v0+slope*start)*(tr-start)+.5*slope*(tr-start)^2;
            v1=(F(1)+R(dest,1))/r-hiD;
            impulse=max(0,v0)*ta+ramp+max(0,v1)*max(0,W-ta-tr);
            deficit=max(0,cur-F(1)/r);until=min(tr,deficit/slope);
            loss(i,j)=deficit*ta+deficit*until-.5*slope*until^2;
            if j==2,basis(i)=impulse;end
        end
    end
end
if ~demandKnown,basis(:)=NaN;end
if all(isfinite(D)) && ~unverified,J(:,1)=basis;else,expl(:,1)=basis;end
if traded
    % Re-trade only on measured route cost and fresh comparable load, or
    % an independently tested inadequate path. Nominal restore rate is advisory.
    for i=find(allowed(2:3))+1
        if modes(i)==m,continue,end
        if isfinite(trade.advantage_Ns(modes(i))) && trade.advantage_Ns(modes(i))>c.switch_margin_Ns
            goal=modes(i);return
        end
        if exhausted && isfinite(R(modes(i),2)) && R(modes(i),2)>old(2)
            goal=modes(i);explore=true;return
        end
    end
    return
end
[best,i]=max(basis,[],'omitnan');
if isfinite(best) && best>basis(1)+c.switch_margin_Ns
    goal=modes(i);explore=~isfinite(J(i,1));
elseif isfinite(basis(1)) && cur<=hiD
    i=find(allowed & isnan(times(:,1))' & (isnan(R(modes,2))' | R(modes,2)'>old(1)),1);
    if ~isempty(i),goal=modes(i);explore=true;end
end
end
