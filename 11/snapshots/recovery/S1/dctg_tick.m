function [frame,state]=dctg_tick(Y,state,cfg)
% Single DCTG owner, numeric policy and release frame. One SID168 publication.
k=Y.tick;f=Y.front;r=Y.rear;d=Y.driver;
if isempty(state)
    assert(k==0,'DCTG:InitialClock')
    state=struct('tick',-1,'owner',0,'entry',-Inf,'returned',-Inf,'edge',false, ...
        'success',false,'good_since',NaN,'lost_since',NaN,'release_tick',NaN, ...
        'fresh_tick',-Inf,'traded',false,'leg_tick',-Inf,'leg_from',0,'endpoint',0,'q',zeros(1,4),'gear',8,'goal',0,'wheel',nan(1,4), ...
        'evidence',[],'logic',[],'pending','','release_front',NaN,'release_rear',NaN);
end
s=state;assert(k==s.tick+1,'DCTG:Clock')
s.tick=k;prev=s.owner;reason='normal';admit=false;
fresh=isstruct(d) && all(isfield(d,{'driver_tick','Recovery_Enable','automatic_source', ...
    'hmi_off_veto','gear_dir','Fx_req_N','auto_success'})) && d.driver_tick==k && ...
    ismember(d.Recovery_Enable,[0 1]) && ismember(d.automatic_source,[0 1]) && ...
    ismember(d.hmi_off_veto,[0 1]) && ismember(d.gear_dir,[-1 0 1]) && isfinite(d.Fx_req_N);
% Explicit source emitted by the unchanged driver state machine.
hmiSource='UNKNOWN';
if fresh && isfield(d,'hmi_source'),hmiSource=d.hmi_source;end
manual=fresh && d.automatic_source==0 && strcmp(hmiSource,'MANUAL');
eligibleSource=fresh && (d.automatic_source==1 || manual);
rising=eligibleSource && ~s.edge && d.Recovery_Enable==1;
if fresh,s.fresh_tick=k;s.edge=logical(d.Recovery_Enable);end
brake=Y.brake_request_Nm;
veto=~all(isfinite(brake)) || any(brake>1) || ~isfinite(Y.intent_N) || Y.intent_N<=0 || ...
    (fresh && (d.hmi_off_veto || d.gear_dir~=1 || d.Fx_req_N<=0));
healthy=f.valid && f.cap_valid && Y.hv.valid && ~r.fault && ~r.timeout && ...
    all(isfinite([f.source_actual_Nm r.source_actual_Nm f.gain])) && f.gain>0;
if ~isempty(s.pending)
    s.owner=0;s.returned=k;reason=s.pending;s.pending='';
elseif prev==0 && rising && k-s.returned>=3000 && healthy && ~veto && all(brake==0)
    s.owner=1;s.entry=k;s.q=[f.source_actual_Nm r.source_actual_Nm];s.gear=f.gear_actual;
    s.success=false;s.good_since=NaN;s.lost_since=NaN;s.goal=0;s.endpoint=0;s.traded=false;s.leg_tick=-Inf;s.logic=[];
end
[e,s.evidence]=dctg_evidence(Y,s.evidence,s.wheel);
hold=k-s.entry<100;
if s.owner~=0
    reason='active';if hold,reason='takeover';end
    s.success=s.success || (fresh && d.auto_success==1);
    if ~healthy,s.pending='DEGRADED_HW';
    elseif veto || (fresh && d.Recovery_Enable && ~eligibleSource),s.pending='CANCEL_DRIVER';
    elseif fresh && ~d.Recovery_Enable && ~s.success,s.pending='DRIVER_GAVE_UP';
    elseif ~s.success && k-s.entry>=10000,s.pending='DRIVER_GAVE_UP';
    end
    immediate='';
    if s.success
        if Y.h1 && fresh,s.lost_since=NaN;elseif isnan(s.lost_since),s.lost_since=k;end
    end
    if k-s.fresh_tick>100,immediate='CANCEL_STALE';
    elseif s.success && k-s.entry>=30000,immediate='LATCH_HARD_CAP';
    elseif isfinite(s.lost_since) && k-s.lost_since>=1000,immediate='EXHAUSTED_LATCH';end
    if ~isempty(s.pending),reason=s.pending;
    elseif ~isempty(immediate),s.owner=0;s.returned=k;reason=immediate;
    elseif ~fresh,reason='DRIVER_STALE_HOLD';
    end
end
eligible=s.owner==1 && fresh && isempty(s.pending) && ~veto && ~hold;
W=[eligible && f.valid && f.cap_valid && Y.hv.valid && ~f.shift_active, ...
    eligible && r.phase==0 && r.ready && r.ack && ~r.busy && ~r.accepted && r.protection_valid && r.source_valid, ...
    eligible && r.phase==0 && r.ready && r.can_request && ~r.busy && ~r.accepted];
diag=struct('event',false,'class',e.class,'quadrant',e.quadrant,'source',e.source);
if s.owner==1 && isempty(s.pending)
    inTransit=s.endpoint~=0 && r.phys_actual==1 && s.endpoint~=r.phys_actual;
    [q,goal,diag,s.logic]=dctg_control(Y,e,s.logic,s.q,cfg,s.entry,W,inTransit,s.wheel,s.traded);
    if W(1),s.q(1:2)=q(1:2);
        % Leave ordinary scheduling free unless the actual front source cut binds.
        % A request can only limit the local target and never changes Y(3).
        s.gear=8;
        if isfield(diag,'front_source_bound') && diag.front_source_bound
            if isfield(f,'local_schedule') && ismember(f.local_schedule,1:8)
                s.gear=min(f.gear_actual,f.local_schedule);
            end
        end
    end
    if W(2),s.q(3:4)=q(3:4);end
    % Preserve the chosen endpoint across the intermediate HG transaction.
    % An observed HG is a transit state; the ACK and MSS own both edge changes.
    % The previous admission was consumed by hardware at k-1. A ready
    % unchanged source with no accepted/busy transaction is a rejected leg.
    if k==s.leg_tick+1 && Y.hardware_sample_1ms==s.leg_tick && r.phase==0 && ...
            r.phys_actual==s.leg_from && r.ready && ~r.busy && ~r.accepted
        s.endpoint=0;goal=0;s.logic.flight=[];
    end
    if s.endpoint~=0 && r.phys_actual==s.endpoint && W(2)
        s.endpoint=0;
    end
    if s.endpoint~=0 && r.phys_actual==1 && r.ack && r.phase==0
        cap=diag.rear_intervals_Nm(s.endpoint,2);
        if isfinite(cap) && cap<=0,s.endpoint=0;end
    end
    if s.endpoint~=0,goal=s.endpoint;end
    continuing=s.endpoint~=0 && s.endpoint==goal && r.phys_actual==1;
    if W(3) && ismember(goal,[2 4]) && goal~=r.phys_actual
        if r.phys_actual~=1
            s.endpoint=goal;s.goal=1;admit=true;
        elseif s.endpoint==0 || r.ack
            s.endpoint=goal;s.goal=goal;admit=true;
        end
    end
    if admit
        if ~continuing
            [s.logic.flight,s.logic.history]=dctg_trade_data(Y,s.logic.flight,s.logic.history, ...
                goal,W(2) && all(isfinite(s.wheel(3:4))) && any(s.wheel(3:4)>0));
        end
        s.leg_tick=k;s.leg_from=r.phys_actual;s.traded=true;
    end
    if s.success && fresh && all([Y.h1 Y.h2 Y.h3])
        if isnan(s.good_since),s.good_since=k;end
        if k-s.good_since>=500
            s.owner=2;s.release_tick=k;s.q=[f.source_actual_Nm,r.source_actual_Nm];
            s.release_front=f.actual_Nm;s.release_rear=sum(r.halfshaft_Nm);admit=false;
        end
    else,s.good_since=NaN;end
end
mode=r.phys_actual;if ~ismember(mode,1:4),mode=1;end
if admit,mode=s.goal;end
if s.owner==2 && fresh && isempty(s.pending)
    reason='HB_STABLE_PROPULSION';
    if r.ready && ~r.busy && ~r.accepted && r.phase==0
        if ~f.shift_active,s.q(2)=s.release_front/f.gain-s.q(1);end
        if mode==4
            step=.260;if s.q(4)<0,step=.200;end
            s.q(4)=sign(s.q(4))*max(0,abs(s.q(4))-step);
        elseif mode~=3,s.q(4)=0;end
        [gm,ga,~]=dctg_gains(Y,mode,s.q(3),s.q(4));
        s.q(3)=(s.release_rear-ga*s.q(4))/gm;
        if prev==2 && ~f.shift_active && (mode~=4 || abs(s.q(4))<1e-9) && abs(diff(r.halfshaft_Nm))<=1
            s.owner=0;s.returned=k;
        end
    end
    if k-s.release_tick>1000,s.owner=0;s.returned=k;reason='HB_RELEASE_TIMEOUT';end
end
q=s.q;gear=s.gear;
if s.owner==0,q=zeros(1,4);gear=8;s.logic=[];s.endpoint=0;end
[gm,ga,gd]=dctg_gains(Y,r.phys_actual,q(3),q(4));
wheel=[sum(q(1:2))*f.gain gm*q(3)+ga*q(4) gd*q(4)];
if s.owner==0,wheel(:)=0;end
frame=struct('tick',k,'owner',s.owner,'reason',reason,'handback',prev~=0 && s.owner==0, ...
    'phase','NORMAL','shaft',q(:),'engine_request_Nm',q(1),'p2_request_Nm',q(2), ...
    'main_request_Nm',q(3),'aux_request_Nm',q(4),'gear_ceiling',gear,'mode',mode, ...
    'mode_request_PHYS',mode*double(admit),'admit',double(admit),'wheel',wheel(:), ...
    'published_front_wheel_Nm',wheel(1),'published_rear_wheel_Nm',wheel(2), ...
    'published_dT_Nm',wheel(3),'success_latch',s.success,'intent_capped',false, ...
    'endpoint_PHYS',s.endpoint,'W_front',W(1),'W_rear',W(2),'W_mode',W(3),'dctg',diag,'cg8',[],'grade_gap',[]);
% Consent to zero at the MSS RESTORE boundary, even while MSS owns the motors.
frame.restore_zero_valid=eligible && healthy && r.phase==5 && r.accepted && r.ack && ...
    r.source_valid && r.protection_valid && all(q(3:4)==0);
frame.diagnostic='S1_MANUAL_HMI';frame.driver_source=hmiSource;
if s.owner==1,frame.phase='ACTIVE';if hold,frame.phase='TAKEOVER';end
elseif s.owner==2,frame.phase='RELEASE';end
s.wheel=[wheel(1)/2 wheel(1)/2 (wheel(2)-wheel(3))/2 (wheel(2)+wheel(3))/2];
if s.owner==0,s.wheel=nan(1,4);end
% Only an ordinary issued drive request can explain next tick's rear delivery.
if s.owner~=1 || ~W(2) || admit,s.wheel(3:4)=NaN;end
if ~isempty(s.logic) && isfield(s.logic,'axle')
    s.logic.axle.issued=s.owner==1 && all(W(1:2)) && ~admit;
end
state=s;
end
