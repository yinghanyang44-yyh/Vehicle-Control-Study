function [O,S] = mcqp_a41_native_step(U,S,P,mode,avail)
% MCQP-C native binding. MSS alone owns physical mode/ACK; no replay supervisor.
% QP 10 ms, candidate scoring 100 ms, held requests at the native 1 ms grid.
wall=tic; tick=round(U.time_s/P.Ts);
if isempty(S)
 S=struct('last_qp_tick',-10,'last_score_tick',-100,'desired',mode, ...
  'u_prev',zeros(3,1),'eta_prev',zeros(4,1),'cap_sum_prev',NaN, ...
  'cap_prev',nan(4,1),'last_mode',mode,'held',[], 'n_qp',0);
end
if ~isfield(S,'force_state'),S.force_state=[];end
if ~isfield(S,'front_reachable_state'),S.front_reachable_state=[];end
[frontReach,S.front_reachable_state]=mcqp_front_reachable_state(U,S.front_reachable_state,P,mode);
U.front.kappa_reachable=frontReach.kappa_endpoint;
if isfield(frontReach,'valid')&&frontReach.valid,U.front.command_cap_Nm=frontReach.command_cap_Nm;end
[force,S.force_state]=mcqp_force_state(U,S.force_state,P,mode,mod(tick,10)==0);
if isfield(U.wheels,'use_sc2dtyc')&&any([U.wheels(3:4).use_sc2dtyc])
 force.active=false; % original MF affine prediction is not a soil response model
end
domainGate=mcqp_domain_partition(U.wheels,P,U.time_s);
currentValid=domainGate.operational&&all([U.wheels.time_s]<=U.time_s+1e-10)&& ...
 all(U.time_s-[U.wheels.time_s]<=P.Ts+1e-9);
if ~currentValid&&any(isfinite(S.cap_prev)),S.cap_prev=zeros(4,1);end
tForce=toc(wall);
recovery=isfield(U,'recovery');
override=recovery && U.recovery.override;
if recovery && U.recovery.handback && isfield(S,'tv_cf')
 S=rmfield(S,'tv_cf');
 if isfield(S.held,'tv_cf'),S.held=rmfield(S.held,'tv_cf');end
end
if recovery && (override || U.recovery.handback)
 S.desired=mode;S.goal_desired=mode;
 if isfield(S,'route_pending')
  S.route_pending=false;S.route_goal=mode;S.route_deadline_s=0;S.route_completed=false;S.route_cancelled=false;
 end
 if override
  goal=U.recovery.goal_ctrl;
  [route,ok]=m1_mode_route(mode,goal,avail);
  if ok && numel(route)>1,S.desired=route(2);end
  S.goal_desired=goal;
 end
 if ~isempty(S.held)
  S.held.desired=S.desired;S.held.goal_desired=S.goal_desired;S.held.route_transaction=routeStatus(S);
  S.held.n_mode_qp=0;S.held.score_time_s=0;
 end
end
if tick-S.last_qp_tick<10
 O=S.held;O.force=force;O.domain_valid=domainGate.all_valid&&currentValid;
 O.domain_operational=currentValid;O.domain_usable_axes=domainGate.usable_axes;
 O.front_reachability=frontReach;O.updated=false;O.score_updated=false;O.allocator_wall_s=toc(wall);return
end
persistent baseParams
if isempty(baseParams),baseParams=mcqp_params();end
Qp=baseParams;Qp.R=P.radius_m;Qp.veh.track=P.rear_track_m;
Qp.native_net_absolute=isfield(P,'S1_NET_FEASIBLE')&&P.S1_NET_FEASIBLE;
Qp.rear.allow_unverified=false;
tvRegistered=isfield(P.M4,'tv_native_verified')&&P.M4.tv_native_verified;
% Owner-authorized D1 source registration is separate from native proof.
if isfield(P,'D1'),tvRegistered=P.M4.d1_experimental_candidate;end
tvTask=s1_tv_candidate_gate(U,P);
if tvRegistered,Qp.rear.verified(3)=true;end
Qp.power.hv_drive_W=max(0,U.hv.drive_power_W);
Qp.power.engine_W=max(0,U.front.engine_available_power_W);
valid=domainGate.operational;
raw=zeros(4,1);C=repmat(struct('Fx_slice_N',0,'Fx_raw_N',0,'Rc_N',0,'eta_lat',0,'conf',1, ...
 'net_coordinate',false,'force_basis','NET','force_offset_N',0,'radius_m',P.radius_m, ...
 'signed_reference_qualified',false),1,4);
for i=1:4
 z=U.wheels(i);
 valid=valid&&z.time_s<=U.time_s+1e-10&&U.time_s-z.time_s<=P.Ts+1e-9;
 if z.valid
  assert(z.Fz_N>0&&isfinite(z.Fy_query_N)&&isfinite(z.Fx_max_N)&&z.Fx_max_N>=0,'MCQP:Capability');
  raw(i)=z.Fx_max_N;
  if isfield(z,'support_points')&&~isempty(z.support_points)
   C(i).eta_lat=min(1,abs(z.Fy_query_N)/max(1,max(abs(z.support_points(:,2)))));
  end
 end
 C(i).Fx_raw_N=raw(i);
 if isfield(z,'force_basis'),assert(strcmp(z.force_basis,'NET'),'MCQP:ForceBasis');end
 if isfield(z,'use_sc2dtyc')&&z.use_sc2dtyc
  C(i).net_coordinate=true;C(i).Rc_N=z.Rc_N;
  C(i).force_offset_N=z.qp_force_offset_N;C(i).radius_m=z.qp_radius_m;
  if isfield(z,'signed_reference_qualified'),C(i).signed_reference_qualified=z.signed_reference_qualified;end
  if isfinite(z.lateral_capacity_N),C(i).eta_lat=min(1,abs(z.Fy_query_N)/max(1,z.lateral_capacity_N));end
 end
end
if ~valid,raw(:)=0;end
Qp.native_net_absolute=Qp.native_net_absolute&&valid;
Qp.native_envelope=isfield(P,'S1_TMRW_NATIVE_ENVELOPE')&&P.S1_TMRW_NATIVE_ENVELOPE;
if Qp.native_envelope
 % Candidate M3 interface: native TMRW per-wheel steady shaft-torque band (default off).
 Eq=tmrw_native_envelope([U.wheels.Fn_terrain_N]',[U.wheels.v_tangent_mps]',P);
 for i=1:4
  C(i).T_env=[NaN NaN];
  if Eq.valid(i)&&C(i).net_coordinate,C(i).T_env=[Eq.T_brake_peak_Nm(i) Eq.T_drive_peak_Nm(i)];end
 end
end
% Fx_max is already the actual MF slice at Fy_query: never apply a second ellipse.
if all(isnan(S.cap_prev))&&valid,cap=raw;
else,cap=min(raw,S.cap_prev+Qp.cap.release_rate*Qp.Ts);cap(~isfinite(cap))=0;end
% Exactly one D1 release limiter per wheel: soft soil was limited at 1 ms by
% the adapter. The original MCQP release law still owns the legacy MF path.
for i=1:4
 if isfield(U.wheels,'rise_limit_owner')&&strcmp(U.wheels(i).rise_limit_owner,'SC2D_TYC_ADAPTER')
  cap(i)=raw(i);
 end
end
for i=1:4,C(i).Fx_slice_N=cap(i);end
if valid,S.cap_prev=cap;
elseif any(isfinite(S.cap_prev)),S.cap_prev=zeros(4,1);end
physical=U.rear.authority==2&&U.rear.physical_confirmed&& ...
 U.rear.ready_to_apply&&~U.rear.transition_busy&&avail(mode+1);
[frontCap,rearCap]=nativeCaps(U,P,mode,physical);
if isfield(P,'S1C1_FRONT_ONLY_BASELINE')&&P.S1C1_FRONT_ONLY_BASELINE
 % S1-C1 comparison baseline (declared before running): rear axle not driven, mode not re-selected.
 % The rear stays mechanically engaged as at start; front source, soil and driver request unchanged.
 rearCap=0;
end
if ~valid,frontCap=0;rearCap=0;
else,frontCap=frontCap*domainGate.usable_axes(1);rearCap=rearCap*domainGate.usable_axes(2);end
% During an MSS-owned transaction the old mechanical path may still drive.
% Credit measured exogenous rear delivery; never claim controllable rear authority.
externalRear=0;if ~physical,externalRear=max(0,U.rear.actual_wheel_Nm);end
if isfield(P,'R3')&&~physical
 % Observed net contact force, NOT shaft torque accelerating slipping wheels.
 externalRear=P.radius_m*max(0,sum(U.vehicle(14:15)));
end
externalYaw=0;netExternalRear=~physical&&any([C(3:4).net_coordinate]);
if netExternalRear
 % MSS delivery is already measured NET, including its rolling/inertia loss.
 % Reserve it once outside the controllable QP; do not subtract Rc again on
 % rear rows whose controllable torque is fixed to zero.
 externalRear=P.radius_m*sum(U.vehicle(14:15));
 externalYaw=P.rear_track_m*(U.vehicle(15)-U.vehicle(14))/2;
end
if mode~=S.last_mode||(physical&&isfield(S.held,'rear_authority')&&~S.held.rear_authority)
 actualDelta=0;if mode==2&&isfield(U.rear,'actual_delta_Nm'),actualDelta=U.rear.actual_delta_Nm;end
 S.u_prev=[max(0,U.front.actual_Nm);max(0,U.rear.actual_wheel_Nm);actualDelta];
end
D=struct('Fx_req_N',max(0,U.Fx_req_N-externalRear/P.radius_m),'Mz_req_Nm',U.Mz_req_Nm-externalYaw, ...
 'v_mps',max(0,abs(U.vehicle(1))),'TF_avail_Nm',frontCap,'rear_cap_scale',1, ...
 'u_prev',S.u_prev,'steady',false,'yaw_risk',0,'p_soft_est',zeros(1,4));
wt=mcqp_weights('adaptive',C,D,S,Qp);opt=struct('cap','2D','useRc',true);tPrep=toc(wall);
scoreFiltered=false; % Score every source-bound reachable candidate, including TV exits.
scoreUpdated=tick-S.last_score_tick>=100&&~U.rear.transition_busy&&valid&&~scoreFiltered;
if isfield(P,'S1C1_FRONT_ONLY_BASELINE')&&P.S1C1_FRONT_ONLY_BASELINE,scoreUpdated=false;end
candidateCaps=nan(1,4);scores=nan(1,4);steadyScores=nan(1,4);transactionLoss=nan(1,4);nScore=0;scoreTime=0;
if ~isempty(S.held)
 candidateCaps=S.held.candidate_conditioned_cap_Nm;scores=S.held.scores;steadyScores=S.held.steady_scores;transactionLoss=S.held.transaction_loss;
end
if override
 scoreUpdated=false;
 % Advance the ordinary score clock across RECOVERY without executing an
 % election. Handback waits for a genuinely due MCQP score tick.
 if tick-S.last_score_tick>=100,S.last_score_tick=tick;end
 if mod(tick,100)==0 && U.recovery.request_tv_counterfactual && tvRegistered && valid && ~U.rear.transition_busy
  probe=modeMap(2,U,P);
  S.tv_cf=struct('tick',tick,'solved',false,'gain',NaN,'time_s',0);
  if probe.source_kinematic_valid && probe.continuation_feasible && U.hv.valid
   [~,limit]=nativeCaps(U,P,2,true,true);
   probe.TR_max=m1_score_reachable_cap(limit,2,U,P);
   Ds=D;Ds.steady=true;Ds.Fx_req_N=U.Fx_req_N;Ds.Mz_req_Nm=U.recovery.Mz_prospective_Nm;
   b=s1_tv_differential_benefit(probe,C,Ds,wt,Qp,opt,S.u_prev);
   S.tv_cf=struct('tick',tick,'solved',b.solved,'gain',b.gain,'time_s',b.time_s);
  end
 end
end
if scoreUpdated
 scores(:)=NaN;steadyScores(:)=NaN;transactionLoss(:)=NaN;Ds=D;Ds.steady=true;Ds.Fx_req_N=U.Fx_req_N;Ds.Mz_req_Nm=U.Mz_req_Nm;
 candidates=[0 1 3];
 if tvRegistered&&(~tvTask.active||tvTask.state_need||mode==2),candidates=0:3;end
 % A one-second benefit window cannot amortize a multi-second LG path.
 % Use one common horizon covering a conservative out-and-back plus dwell.
 maxDuration=0;
 for candidate=candidates
  [~,reachable]=m1_mode_route(mode,candidate,avail);
  if reachable&&candidate~=mode
   pathProfile=m1_transition_profile(mode,candidate,U,P);
   maxDuration=max(maxDuration,sum(pathProfile.duration_s));
  end
 end
 Qp.qp.switch_horizon_s=max([Qp.qp.switch_horizon_s,2*maxDuration+P.minimum_dwell_s,m1_mode_horizon(U)]);
 S.score_horizon_s=Qp.qp.switch_horizon_s;
 preview=struct('valid',false);
 if isfield(P,'R3')&&P.R3.preview
  % Include service after engagement. The deferral comparison below keeps
  % the option of staying in the current mode until a change becomes timely.
  U.preview_front_Nm=frontCap;
  U.preview_rear_Nm=rearCap;
  preview=r3_road_preview(U,P,2*maxDuration+P.minimum_dwell_s);
  if isfield(U,'s3_task'),preview=s3_reference_preview(preview,U,P.S3_TASK);end
  U.mode_preview=preview;S.score_horizon_s=preview.horizon_s;
 end
 if isfield(preview,'wall_service') && preview.wall_service.active && ismember(mode,candidates)
  candidates=[mode candidates(candidates~=mode)]; % Verify service in the current mode before deferring a change.
 end
 stages=cell(1,4);
 for m=candidates
  if ~avail(m+1),continue,end
  % Only source-bound reachable paths participate; new durations remain declared bounds.
  [route,routeOK]=m1_mode_route(mode,m,avail);if ~routeOK,continue,end
  if m==3&&mode==1&&~tvTask.active&&isfield(P.M4,'prune_static_dominated')&&P.M4.prune_static_dominated
   [~,rhg]=nativeCaps(U,P,1,true);[~,rtc]=nativeCaps(U,P,3,true);
   % Same symmetric wheel map/cost; positive switch cost cannot improve a subset.
   if rtc<=rhg+1e-9,scores(m+1)=Inf;continue,end
  end
  Mm=modeMap(m,U,P);if ~Mm.source_kinematic_valid||~Mm.continuation_feasible,continue,end
  [~,rc]=nativeCaps(U,P,m,true,true);Mm.TR_max=m1_score_reachable_cap(rc,m,U,P);candidateCaps(m+1)=Mm.TR_max;
  if m==2&&tvTask.active&&tvTask.state_need
   benefit=s1_tv_differential_benefit(Mm,C,Ds,wt,Qp,opt,S.u_prev);
   nScore=nScore+benefit.n_qp;scoreTime=scoreTime+benefit.time_s;
   tvTask.benefit_counterfactual_solved=benefit.solved;tvTask.differential_benefit=benefit.gain;
   tvTask.electable=benefit.passed;
   if benefit.passed,tvTask.reason='STATE_NEED_AND_SAME_POLICY_DIFFERENTIAL_BENEFIT';
   else,tvTask.reason='NO_PROVED_DIFFERENTIAL_BENEFIT';end
  end
  if preview.valid && isfield(preview,'wall_service') && preview.wall_service.active && ...
     m~=mode && physical && rearCap>0 && isfinite(scores(mode+1)) && candidateCaps(mode+1)>0 && ...
     U.Fx_req_N>0 && ~tvTask.state_need
   % Decline an elective loss of controllable rear drive if the target can only
   % deliver after this wall event. The MSS still owns every admitted transaction.
   arrival=r3_arrival_time(mode,m,U,P);
   if arrival>preview.wall_service.service_deadline_s
    scores(m+1)=Inf;
    stages{m+1}=struct('delay',arrival,'deferral_gain',NaN,'reason','TARGET_SERVICE_AFTER_WALL_DEADLINE', ...
     'service_deadline_s',preview.wall_service.service_deadline_s,'protected_target_cap_Nm',candidateCaps(m+1));
    continue
   end
  end
  if preview.valid
   [J,js,loss,ns,ts,stages{m+1}]=previewScore(m,mode,U,P,C,Ds,wt,Qp,opt,preview,S.u_prev);
   scores(m+1)=J;steadyScores(m+1)=js;transactionLoss(m+1)=loss;nScore=nScore+ns;scoreTime=scoreTime+ts;
   continue
  end
  Qm=mcqp_host_qp(Mm,C,Ds,wt,Qp,opt);[um,im]=mcqp_r2_solve(Qm,S.u_prev,Qp);
  nScore=nScore+1;scoreTime=scoreTime+im.time_s;
  if ~im.ok,continue,end
  J=cost(Qm,um,wt,Ds,Qp);
  steadyScores(m+1)=J;transactionLoss(m+1)=0;
  if m~=mode
   % Measured forward profiles and declared bounds for new paths.
   profile=m1_transition_profile(mode,m,U,P);
   loss=0;warm=S.u_prev;
   for k=1:numel(profile.duration_s)
    Db=Ds;
    if mode==1&&m==2
     % A measured hardware-delivery template, not certified future traction.
     % Normalize by measured entry torque, then condition on current delivery.
     predicted=profile.wheel_fraction(k,:)*max(0,U.rear.actual_wheel_Nm);
     road=P.radius_m*[C(3:4).Fx_slice_N];credited=max(-road,min(road,predicted));
     creditedRear=sum(credited);
     Db.Mz_req_Nm=Ds.Mz_req_Nm-P.rear_track_m*(credited(2)-credited(1))/(2*P.radius_m);
     if any([C(3:4).net_coordinate])
      net=rearNetCredit(predicted,C,P);
      creditedRear=P.radius_m*sum(net);
      Db.Mz_req_Nm=Ds.Mz_req_Nm-P.rear_track_m*(net(2)-net(1))/2;
     end
    else
     creditedRear=min(profile.mean_rear_Nm(k),2*P.radius_m*min([C(3:4).Fx_slice_N]));
     if any([C(3:4).net_coordinate])
      net=rearNetCredit(repmat(profile.mean_rear_Nm(k)/2,1,2),C,P);
      creditedRear=P.radius_m*sum(net);
      Db.Mz_req_Nm=Ds.Mz_req_Nm-P.rear_track_m*(net(2)-net(1))/2;
     end
    end
    Db.Fx_req_N=max(0,Ds.Fx_req_N-creditedRear/P.radius_m);
    Mb=modeMap(mode,U,P);Mb.TR_max=0;
    Cb=C;
    if any([C(3:4).net_coordinate]),Cb=withoutRearOffset(Cb);end
    Qb=mcqp_host_qp(Mb,Cb,Db,wt,Qp,opt);[ub,ib]=mcqp_r2_solve(Qb,warm,Qp);warm=ub;
    nScore=nScore+1;scoreTime=scoreTime+ib.time_s;
    if ~ib.ok,loss=Inf;break,end
    loss=loss+profile.duration_s(k)*max(0,cost(Qb,ub,wt,Db,Qp)-J);
   end
   transactionLoss(m+1)=loss/Qp.qp.switch_horizon_s;
   J=J+Qp.qp.switch_cost+transactionLoss(m+1);
  end
  scores(m+1)=J;
 end
 selectable=scores;S.defer_gain=nan(1,4);
 if tvTask.active&&~tvTask.electable,selectable(3)=Inf;end
 if preview.valid && ~isempty(stages{mode+1}) && isfinite(scores(mode+1))
  for m=candidates
   if m==mode || ~isfinite(scores(m+1)),continue,end
   if isfield(P,'R31')&&P.R31.delivered_preview
    gain=stages{m+1}.deferral_gain;
   else
    gain=r3_deferral_gain(stages{m+1},stages{mode+1}.cost,preview.horizon_s,.1);
   end
   S.defer_gain(m+1)=gain;
   if gain<=Qp.qp.switch_hyst,selectable(m+1)=Inf;end
  end
 end
 desired=mode;[best,idx]=min(selectable);
 incumbentEligible=~(tvTask.active&&mode==2&&~tvTask.electable);
 if isfinite(best)&&idx-1~=mode&&(~incumbentEligible||~isfinite(scores(mode+1))||best<scores(mode+1)-Qp.qp.switch_hyst),desired=idx-1;end
 [desired,S]=m1_continue_mode_route(desired,mode,avail,U,P,S);
 S.goal_desired=desired;
 [route,routeOK]=m1_mode_route(mode,desired,avail);
 if routeOK&&numel(route)>1,desired=route(2);else,desired=mode;end
 S.desired=desired;S.last_score_tick=tick;
 if Qp.native_net_absolute||(isfield(P,'S1_SCORE_AUDIT')&&P.S1_SCORE_AUDIT)
  global P0_UNIFIED_EVIDENCE_DIR
  receipt=struct('time_s',U.time_s,'current_CTRL',mode,'desired_CTRL',desired, ...
   'goal_CTRL',S.goal_desired,'candidate_cap_Nm',candidateCaps,'scores',scores, ...
   'stages',{stages},'preview',preview,'TV_task_admission',tvTask,'MAIN_PROMOTION','NO');
  fid=fopen(fullfile(P0_UNIFIED_EVIDENCE_DIR,'S1_MODE_STAGE_100MS.jsonl'),'a','n','UTF-8');assert(fid>=0);
  fprintf(fid,'%s\n',jsonencode(receipt));fclose(fid);
 end
end
tScore=toc(wall);
M=modeMap(mode,U,P);M.TR_max=rearCap;
s3CurrentTV=(isfield(P,'S3_TASK')||override)&&mode==2;
if override,M.dT_max=min(M.dT_max,U.recovery.dT_envelope_Nm);end
if s3CurrentTV&&~s3_tv_ready(U),M.dT_max=0;end
Cact=C;if netExternalRear,Cact=withoutRearOffset(Cact);end
% The real parking brakes hold the car while the ordinary mode preview can plan ahead.
% An unpressed drive pedal cannot request wheel service during this interval.
if isfield(P,'D1') && strcmp(P.D1.scene,'S1C2')
 global M1_LAST_SCENE
 if isempty(M1_LAST_SCENE) || ~isfield(M1_LAST_SCENE,'c2_parked') || M1_LAST_SCENE.c2_parked
  M.TR_max=0;M.dT_max=0;D.TF_avail_Nm=0;
 end
end
if isfield(P,'S3_TASK')&&U.time_s<P.S3_TASK.release_s
 M.TR_max=0;M.dT_max=0;D.TF_avail_Nm=0;
end
Q=mcqp_host_qp(M,Cact,D,wt,Qp,opt,force);
forceFloor=0;forceFloorExcess=0;
if force.active
 actualTR=max(0,U.rear.actual_wheel_Nm);
 if isfield(P,'D1')
  ratio=P.M4.native_torque_gains.HG;up=P.D1.V.policy.Tm_rate_up_Nmps;down=1.3*up;
 else,ratio=80/35;up=320;down=420;end
 Q.ub(2)=min(Q.ub(2),actualTR+ratio*up*Qp.Ts);
 forceFloor=max(Q.lb(2),max(0,actualTR-ratio*down*Qp.Ts));
 % The nominal torque slope cannot defeat a tighter source motor bound.
 forceFloorExcess=max(0,forceFloor-Q.ub(2));
 Q.lb(2)=min(forceFloor,Q.ub(2));
end
if mode==2&&physical&&valid&&domainGate.usable_axes(2)&&(~s3CurrentTV||s3_tv_ready(U))
 % The prototype's drop-fast test used the weak wheel for both delta signs.
 % Bind the original 720 Nm/s law to the most recent 1ms issued differential.
 % Keep the exact wheel-force/power inequalities: never enlarge ground ability.
 previousDelta=S.u_prev(3);
 if isfield(U.rear,'command_delta_previous_Nm'),previousDelta=U.rear.command_delta_previous_Nm;end
 Q.lb(3)=max(-M.dT_max,previousDelta-P.modules.TV.deltaT_rate_limit_Nmps*Qp.Ts);
 Q.ub(3)=min(M.dT_max,previousDelta+P.modules.TV.deltaT_rate_limit_Nmps*Qp.Ts);
 assert(Q.lb(3)<=Q.ub(3),'TV:UnreachableQPDelta','No original differential-rate window within current motor/policy limits.');
end
torqueCaps=mcqp_wheel_torque_caps(U.wheels,P,cap);
roadCap=2*min(torqueCaps(3:4));
restoreExcess=0;
if isfield(P,'R31')&&physical&&U.rear.transaction_phase==5
 % Actual native ACK may precede MSS RESTORE completion. Bound the endpoint
 % by that real owner's rate until its observed phase changes.
 slope=mssRestoreRate(mode,P);
 target=max(0,U.rear.actual_wheel_Nm);
 upper=target+slope*Qp.Ts;lower=max(0,target-slope*Qp.Ts);
 Q.ub(2)=min(Q.ub(2),upper);
 restoreExcess=max([0,lower-Q.ub(2),Q.lb(2)-Q.ub(2)]);
 Q.lb(2)=min(Q.ub(2),max(Q.lb(2),lower));
end
E=mcqp_execution_window(min(rearCap,roadCap),mode,U,P,Qp.Ts);
dynamicFloor=0;dynamicExcess=0;
if E.valid&&physical&&valid&&domainGate.usable_axes(2)
 % The QP rear variable is the contact-feasible target at the 10 ms endpoint.
 % Unavoidable residual mechanical torque is disclosed, never made feasible by
 % enlarging the MF constraint. The 1 ms decoder preserves the frozen law.
 Q.ub(2)=min([Q.ub(2),roadCap,E.upper_Nm]);
 if isfield(P,'R31'),Q.lb(2)=min(max([Q.lb(2),0,E.lower_Nm]),Q.ub(2));
 else,Q.lb(2)=min(max(0,E.lower_Nm),Q.ub(2));end
 dynamicFloor=E.lower_Nm;dynamicExcess=max(0,E.lower_Nm-roadCap);
end
yawGuard=struct('active',false,'zero_reachable',false);
if force.active,[Q,yawGuard]=mcqp_yaw_direction_guard(Q,D.Mz_req_Nm);end
tBuild=toc(wall);
[u,info]=mcqp_r2_solve(Q,S.u_prev,Qp);
fixedAudit=[];
if isfield(U,'s3_task')&&s3CurrentTV&&s3_tv_ready(U)&&strcmp(P.S3_TASK.arm,'B')&&U.s3_task.assist
 assert(info.ok,'S3:FixedDifferenceQPFailed');
 [u,fixedAudit]=s3_condition_delta(Q,u,P.S3_TASK.fixed_delta_Nm);
 % An empty exact conditional interval cannot deliver a fixed request.
 % Fail closed instead of falling through to the unified differential.
 assert(fixedAudit.conditional_valid&&u(3)>=0,'S3:FixedDifferenceInfeasible');
 info.viol=max([0;Q.A*u-Q.b;Q.lb-u;u-Q.ub]);
end
tSolve=toc(wall);
wheelPlan=Q.G*u+Q.wheel_force_bias_N;etaPlan=wheelPlan./max(cap,1);
O=struct('force_slew_floor_Nm',forceFloor,'force_slew_unavoidable_excess_Nm',forceFloorExcess,'front_reachability',frontReach,'yaw_direction_guard',yawGuard,'self_only_score_filtered',scoreFiltered,'u',u,'force',force,'predicted_wheel_Fx_N',wheelPlan,'utilization_for_next_weights',etaPlan,'desired',S.desired,'updated',true,'score_updated',scoreUpdated, ...
 'route_transaction',routeStatus(S),'TV_task_admission',tvTask,'candidate_conditioned_cap_Nm',candidateCaps,'goal_desired',getGoal(S,mode),'score_horizon_s',getHorizon(S,Qp),'scores',scores,'steady_scores',steadyScores,'transaction_loss',transactionLoss, ...
 'execution_state_valid',E.valid,'execution_horizon_s',Qp.Ts, ...
 'mechanical_floor_endpoint_Nm',dynamicFloor,'unavoidable_endpoint_excess_Nm',dynamicExcess, ...
 'qp_ok',info.ok,'qp_exitflag',info.exitflag,'qp_viol',info.viol, ...
 'qp_implementation_retry',info.implementation_retry,'qp_fallback',info.fallback,'qp_retry',info.retry,'qp_time_s',info.time_s, ...
 'score_time_s',scoreTime,'n_mode_qp',nScore,'allocator_wall_s',toc(wall), ...
 'front_limit_at_update_Nm',min(frontCap,2*min(torqueCaps(1:2))), ...
 'cap_raw_N',raw,'cap_slice_N',cap,'domain_valid',domainGate.all_valid&&valid, ...
 'domain_operational',valid,'domain_usable_axes',domainGate.usable_axes,'rear_authority',physical, ...
 'external_rear_actual_Nm',externalRear,'Fx_request_N',U.Fx_req_N, ...
 'Fx_controllable_plan_N',Q.dF*u+Q.force_bias_N,'Fx_total_plan_N',Q.dF*u+Q.force_bias_N+externalRear/P.radius_m, ...
 'Fx_gap_N',U.Fx_req_N-Q.dF*u-Q.force_bias_N-externalRear/P.radius_m, ...
 'Mz_gap_Nm',U.Mz_req_Nm-Q.dM*u-Q.mz_bias_Nm-externalYaw,'weights',wt,'allow_unverified',false);
O.external_rear_actual_Mz_Nm=externalYaw;
if s3CurrentTV,O.S3_fixed_delta_projection=fixedAudit;end
O.timing_s=struct('force_and_preview',tForce,'capability_and_weights',tPrep-tForce,'mode_scoring',tScore-tPrep,'QP_build_and_guard',tBuild-tScore,'QP_solve',tSolve-tBuild);
O.MSS_restore_unavoidable_excess_Nm=restoreExcess;
if isfield(S,'defer_gain'),O.defer_gain=S.defer_gain;else,O.defer_gain=nan(1,4);end
O.allocator_wall_s=toc(wall);O.timing_s.output_diagnostics=O.allocator_wall_s-tSolve;
if isfield(S,'tv_cf'),O.tv_cf=S.tv_cf;end
S.u_prev=u;S.eta_prev=etaPlan;S.cap_sum_prev=sum(raw);
S.last_mode=mode;S.last_qp_tick=tick;S.n_qp=S.n_qp+1;S.held=O;
end

function [f,r]=nativeCaps(U,P,m,physical,prospective)
if nargin<5,prospective=false;end
f=max(0,U.front.available_Nm)*double(U.front.valid&&U.hv.valid);
M=modeMap(m,U,P);r=M.TR_max*double(physical&&U.hv.valid);
if ~prospective&&U.rear.torque_restoration_active,r=min(r,U.rear.restored_wheel_cap_Nm);end
pu=struct('T_req_Nm',U.Fx_req_N*P.radius_m,'T_F_available_Nm',f,'T_R_available_Nm',r, ...
 'shared_battery_capability_W',U.hv.drive_power_W,'gear_actual',U.front.gear_actual,'shift_active',U.front.shift_active, ...
 'm_actual',candidatePhysical(m,U,prospective),'v_x_mps',U.vehicle(1),'kappa_F',max(abs(U.vehicle(24:25))), ...
 'kappa_R',max(abs(U.vehicle(26:27))),'shared_hv_capability_valid',U.hv.valid, ...
 'front_capability_valid',U.front.valid,'rear_capability_valid',physical);
if isfield(U.front,'kappa_reachable'),pu.kappa_F=max(pu.kappa_F,U.front.kappa_reachable);end
if isfield(P,'S1_NET_FEASIBLE')&&P.S1_NET_FEASIBLE
 pu.kappa_F=mcqp_front_drive_slip(U,P);
end
c=p2_prepare_capabilities_v1(pu,P.allocator);f=c.T_F_usable_Nm;r=c.T_R_usable_Nm;
if isfield(U.front,'command_cap_Nm'),f=min(f,U.front.command_cap_Nm);end
end

function mode=candidatePhysical(m,U,prospective)
mode=U.rear.actual_PHYS;if prospective,mode=rear_mode_code_map_v1(m,'ctrl2phys');end
end
function M=modeMap(m,U,P)
if isfield(P,'D1')
 M=d1_vehicle_mode_map(m,U,P);
 if isfield(P,'S3_TASK') || (isfield(U,'recovery') && U.recovery.override)
  M.dT_max=min(M.dT_max,P.modules.TV.deltaT_cap_Nm);
 end
 return
end
g=P.M4.native_torque_gains;
M=struct('tv',false,'TR_max',0,'dT_max',0);
if m==0,M.TR_max=g.LG*max(0,U.rear.main_available_Nm);
elseif m==1,M.TR_max=g.HG*max(0,U.rear.main_available_Nm);
elseif m==3
 % Accepted executor uses equal Main/Aux shares, not arbitrary motor pooling.
 M.TR_max=2*min(g.TC_Main*max(0,U.rear.main_available_Nm),g.TC_Aux*max(0,U.rear.aux_available_Nm));
elseif m==2
 % TV is scoreable only after explicit registration from real native proof.
 % Requests still require the unchanged actual MSS/ACK and yaw gates.
 M.tv=true;M.TR_max=(80/35)*max(0,U.rear.main_available_Nm);
 [auxDrive,auxRegen]=tv_aux_target_capability(U);
 M.dT_max=min(P.modules.TV.deltaT_cap_Nm,3.2*min(auxDrive,auxRegen));
end
M=m1_condition_mode_map(M,m,U,P);
end
function goal=getGoal(S,mode)
if isfield(S,'goal_desired'),goal=S.goal_desired;else,goal=mode;end
end
function r=routeStatus(S)
r=struct('pending',false,'goal',-1,'deadline_s',0,'completed',false,'cancelled',false);
if isfield(S,'route_pending'),r.pending=S.route_pending;r.goal=S.route_goal;r.deadline_s=S.route_deadline_s;r.completed=S.route_completed;r.cancelled=S.route_cancelled;end
end

function h=getHorizon(S,P)
if isfield(S,'score_horizon_s'),h=S.score_horizon_s;else,h=P.qp.switch_horizon_s;end
end
function torque=capTorque(C,P)
torque=P.radius_m*[C.Fx_slice_N]';
for i=1:4
 if isfield(C,'T_env') && all(isfinite(C(i).T_env)) && numel(C(i).T_env)==2
  torque(i)=max(0,C(i).T_env(2));
 elseif C(i).net_coordinate
  torque(i)=max(0,C(i).Fx_slice_N-C(i).force_offset_N)*C(i).radius_m;
 end
end
end

function net=rearNetCredit(torque,C,P)
net=zeros(1,2);
for k=1:2
 i=k+2;r=P.radius_m;offset=0;
 if C(i).net_coordinate,r=C(i).radius_m;offset=C(i).force_offset_N;end
 net(k)=min(C(i).Fx_slice_N,torque(k)/r+offset);
 if ~C(i).net_coordinate,net(k)=max(0,net(k));end
end
end

function C=withoutRearOffset(C)
for i=3:4
 if C(i).net_coordinate,C(i).force_offset_N=0;end
end
end

function eta=wheelUtilisation(Q,u)
if isfield(Q,'util_map')
 eta=Q.util_map*u+Q.util_offset;
else
 eta=(Q.G*u+Q.wheel_force_bias_N)./max(Q.capU,50);
end
end

function J=cost(Q,u,w,D,P)
eta=wheelUtilisation(Q,u);
J=w.wF*((Q.dF*u+Q.force_bias_N-Q.tF)/P.qp.Fn)^2+w.wM*((Q.dM*u+Q.mz_bias_Nm-D.Mz_req_Nm)/P.qp.Mn)^2+sum(w.wU(:).*eta.^2);
end

function [total,steady,loss,nq,wall,stage]=previewScore(m,current,U,P,C,D,w,Qp,opt,A,warm)
% Eight future QPs per candidate at 100 ms only. Actual allocation still uses
% ONLY current measured domain and confirmed mechanical authority.
if isfield(P,'R31')&&P.R31.delivered_preview
 [total,steady,loss,nq,wall,stage]=deliveredScore(m,current,U,P,C,D,w,Qp,opt,A,warm);
 return
end
delay=0;
if m~=current,delay=r3_arrival_time(current,m,U,P);end
steady=0;loss=0;nq=0;wall=0;bin=A.horizon_s/numel(A.time_s);
stage=struct('delay',delay,'cost',nan(size(A.time_s)),'transition',nan(size(A.time_s)));
for i=1:numel(A.time_s)
 Cf=C;
 for j=1:4
  if ~C(j).net_coordinate,Cf(j).Fx_slice_N=C(j).Fx_slice_N*A.mu_ratio(j,i);end
 end
 Df=D;Df.Fx_req_N=A.Fx_N(i);Df.Mz_req_Nm=A.Mz_Nm(i);Df.v_mps=A.speed_mps(i);
 ct=capTorque(Cf,P);Df.TF_avail_Nm=min(max(0,U.front.available_Nm),2*min(ct(1:2)));
 Uf=U;ratio=A.speed_mps(i)/max(U.vehicle(1),.5);
 Uf.vehicle(1)=A.speed_mps(i);Uf.vehicle(10:11)=U.vehicle(10:11)*ratio;
 if isfield(Uf,'mode_preview'),Uf=rmfield(Uf,'mode_preview');end
 % Instantaneous motor speed gates are retained. Do not extrapolate current
 % acceleration a second time from an already previewed road state.
 Uf.vehicle(32)=0;Mf=modeMap(m,Uf,P);
 if ~Mf.source_kinematic_valid,total=Inf;steady=Inf;return,end
 [~,currentCap]=nativeCaps(U,P,m,true,true);
 currentCap=m1_score_reachable_cap(currentCap,m,Uf,P);Mf.TR_max=min(Mf.TR_max,currentCap);
 Q=mcqp_host_qp(Mf,Cf,Df,w,Qp,opt);[u,info]=mcqp_r2_solve(Q,warm,Qp);nq=nq+1;wall=wall+info.time_s;
 if ~info.ok,total=Inf;steady=Inf;return,end
 j=cost(Q,u,w,Df,Qp);steady=steady+j/numel(A.time_s);
 overlap=max(0,min(bin,delay-(i-1)*bin))/bin;
 jb=j;
 if delay>0 && (i-1)*bin<delay+.1
  Mf.TR_max=0;Mf.tv=false;Mf.dT_max=0;
  Qb=mcqp_host_qp(Mf,Cf,Df,w,Qp,opt);[ub,ib]=mcqp_r2_solve(Qb,zeros(3,1),Qp);nq=nq+1;wall=wall+ib.time_s;
  if ~ib.ok,total=Inf;return,end
  jb=cost(Qb,ub,w,Df,Qp);
 end
 stage.cost(i)=j;stage.transition(i)=jb;
 loss=loss+overlap*max(0,jb-j)/numel(A.time_s);
end
total=steady+loss+double(m~=current)*Qp.qp.switch_cost;
end

function [total,steady,loss,nq,wall,stage]=deliveredScore(m,current,U,P,C,D,w,Qp,opt,A,warm)
% Score commands only through a conservative, source-bound delivery window.
% Repeat exactly one 100 ms deferral of the SAME legal mechanical route.
delay=0;plan=[];
if m~=current,[delay,plan]=r3_arrival_time(current,m,U,P);end
costs=nan(1,2);nq=0;wall=0;stage=struct('delay',delay,'cost',[],'transition',[], ...
 'deferral_gain',NaN,'yaw_integral_cost',0,'rear_endpoint_Nm',0,'cost_components',zeros(1,4));
trials=1;if m~=current,trials=2;end
global M1_SCENE_PARAMETERS M1_LAST_SCENE
tau=M1_SCENE_PARAMETERS.lat.preview_time_s;
seed=warm;
for trial=1:trials
 warm=seed;
 defer=(trial-1)*.1;sumCost=0;headingLoss=0;yawLoss=0;crossLoss=0;headingCost=0;
 components=zeros(1,4);
 rear=max(0,U.rear.actual_wheel_Nm);front=max(0,U.front.actual_Nm);
 main=max(0,U.rear.main_actual_Nm);
 delta=U.rear.actual_delta_Nm;
 previousTime=0;curve=nan(size(A.time_s));
 path=M1_LAST_SCENE;
 state=[U.vehicle(4);U.vehicle(3)];steer=U.steering_rad;
 cross=path.cross;heading=atan2(sin(U.vehicle(7)-path.road_heading_rad), ...
  cos(U.vehicle(7)-path.road_heading_rad));
 for i=1:numel(A.time_s)
  t=A.time_s(i);width=A.edges_s(i+1)-A.edges_s(i);
  elapsed=t-previousTime;previousTime=t;
  Cf=C;
  for j=1:4
   if ~C(j).net_coordinate,Cf(j).Fx_slice_N=C(j).Fx_slice_N*A.mu_ratio(j,i);end
  end
  Df=D;Df.Fx_req_N=A.Fx_N(i);Df.Mz_req_Nm=A.Mz_Nm(i);Df.v_mps=A.speed_mps(i);
  model=A.predictor{i};
  if model.valid
   curvature=A.curvature_1pm(i);speed=max(Df.v_mps,M1_SCENE_PARAMETERS.p3.vx_control_min_mps);
   steeringTarget=atan(M1_SCENE_PARAMETERS.L*curvature)+ ...
    M1_SCENE_PARAMETERS.lat.understeer_gradient_rad_per_mps2*speed^2*curvature ...
    -.6*heading-atan2(.8*cross,max(3,speed));
   steeringTarget=max(-M1_SCENE_PARAMETERS.lat.max_steer_rad, ...
    min(M1_SCENE_PARAMETERS.lat.max_steer_rad,steeringTarget));
   rate=M1_SCENE_PARAMETERS.lat.max_steer_rate_rad_s;
   steer=steer+max(-rate*elapsed,min(rate*elapsed,steeringTarget-steer));
   reference=speed*curvature-2*(heading+state(1))/tau-cross/(speed*tau^2);
   passive=model.horizon_A*state+model.horizon_B(:,1)*steer;
   desired=(reference-passive(2))/model.horizon_B(2,2);
   bound=M1_SCENE_PARAMETERS.track/(2*P.radius_m)*P.modules.TV.deltaT_cap_Nm;
   Df.Mz_req_Nm=max(-bound,min(bound,desired));
   if i==1,Df.Mz_req_Nm=U.Mz_req_Nm;end
  end
  Uf=U;ratio=A.speed_mps(i)/max(U.vehicle(1),.5);
  Uf.vehicle(1)=A.speed_mps(i);Uf.vehicle(10:11)=U.vehicle(10:11)*ratio;Uf.vehicle(32)=0;
  if isfield(Uf,'mode_preview'),Uf=rmfield(Uf,'mode_preview');end
  [active,during,retained,grant]=forecastMode(t-defer,current,m,plan);
  service=min(elapsed,max(0,t-defer-grant));
  if ~during&&~isempty(plan)&&grant>t-defer-elapsed
   edge=find(plan.grant_s==grant,1);
   if all(ismember(plan.route(edge:edge+1),[1 2 3]))
    rear=P.M4.native_torque_gains.HG*main;
   else,rear=0;main=0;end
   delta=0;
  end
  Mf=modeMap(active,Uf,P);
  if ~Mf.source_kinematic_valid,costs(trial)=Inf;break,end
  [frontCap,rearCap]=nativeCaps(U,P,active,true,true);
  rearCap=min(Mf.TR_max,m1_score_reachable_cap(rearCap,active,Uf,P));
  if during
   rearCap=0;delta=0;Mf.tv=false;Mf.dT_max=0;
   credited=0;
   if retained
    rear=P.M4.native_torque_gains.HG*main;
    credited=min([rear/P.radius_m,2*min([Cf(3:4).Fx_slice_N]),max(0,sum(U.vehicle(14:15)))]);
    if any([Cf(3:4).net_coordinate])
     credited=min(sum(rearNetCredit([rear/2 rear/2],Cf,P)),max(0,sum(U.vehicle(14:15))));
    end
   else,rear=0;main=0;end
   Df.Fx_req_N=max(0,Df.Fx_req_N-credited);
  else
   if active==current&&grant==0,service=elapsed;end
   up=rearRecoveryRate(active,U,P,m~=current);
   if P.R31.recovery_ramp
    rearCap=min(rearCap,rear+up*service);
   end
  end
  Cscore=Cf;exogenousYaw=0;
  if during&&retained&&any([Cf(3:4).net_coordinate])
   net=rearNetCredit([rear/2 rear/2],Cf,P);
   exogenousYaw=P.rear_track_m*(net(2)-net(1))/2;
   Df.Mz_req_Nm=Df.Mz_req_Nm-exogenousYaw;
   Cscore=withoutRearOffset(Cscore);
  end
  Mf.TR_max=max(0,rearCap);
  frontGain=-expm1(-elapsed/P.modules.F1.Engine.TorqueResponseTimeConstant_s);
  front=min(frontCap,front+(frontCap-front)*frontGain);
  ct=capTorque(Cf,P);Df.TF_avail_Nm=min(max(0,front),2*min(ct(1:2)));
  % Predict only within the exact motor/road/current QP constraints.
  Q=mcqp_host_qp(Mf,Cscore,Df,w,Qp,opt);
  if Mf.tv
   step=P.modules.TV.deltaT_rate_limit_Nmps*service;
   Q.lb(3)=max(Q.lb(3),delta-step);Q.ub(3)=min(Q.ub(3),delta+step);
  end
  [u,info]=mcqp_r2_solve(Q,warm,Qp);nq=nq+1;wall=wall+info.time_s;
  if ~info.ok,costs(trial)=Inf;break,end
  front=u(1);delta=u(3);warm=u;
  if ~during
   rear=u(2);g=P.M4.native_torque_gains;
   if active==0,main=rear/g.LG;
   elseif active==3,main=rear/(2*g.TC_Main);
   else,main=rear/g.HG;end
  end
  missing=Q.dM*u+Q.mz_bias_Nm-Df.Mz_req_Nm;
  % A missing moment changes yaw first, then heading and path position.
  % The original driver time constant defines the error normalisers.
  if model.valid
   deliveredMoment=Q.dM*u+Q.mz_bias_Nm;
   if grant>t-defer-elapsed,deliveredMoment=deliveredMoment*service/elapsed;end
   deliveredMoment=deliveredMoment+exogenousYaw;
   before=state;state=model.advance_A*state+model.advance_B*[steer;deliveredMoment];
   heading0=heading;heading=heading+elapsed*(.5*(before(2)+state(2))-Df.v_mps*curvature);
   cross=cross+.5*elapsed*Df.v_mps*(sin(heading0+before(1))+sin(heading+state(1)));
   headingLoss=heading+state(1);crossLoss=cross;
  else
   decay=exp(-elapsed/tau);rate0=yawLoss;
   yawLoss=decay*yawLoss+tau*(1-decay)*missing/M1_SCENE_PARAMETERS.p3.Iz_kgm2;
   heading0=headingLoss;headingLoss=headingLoss+.5*elapsed*(rate0+yawLoss);
   crossLoss=crossLoss+.5*elapsed*Df.v_mps*(heading0+headingLoss);
  end
  yawScale=Qp.qp.Mn*tau/M1_SCENE_PARAMETERS.p3.Iz_kgm2;
  pathScale=max(Df.v_mps,M1_SCENE_PARAMETERS.p3.vx_control_min_mps)*tau^2*yawScale;
  addition=w.wM*((headingLoss/(tau*yawScale))^2+(crossLoss/pathScale)^2);
  if ~P.R31.yaw_loss,addition=0;end
  curve(i)=cost(Q,u,w,Df,Qp)+addition;
  eta=wheelUtilisation(Q,u);
  cparts=[w.wF*((Q.dF*u+Q.force_bias_N-Q.tF)/Qp.qp.Fn)^2, ...
   w.wM*((Q.dM*u+Q.mz_bias_Nm-Df.Mz_req_Nm)/Qp.qp.Mn)^2, ...
   sum(w.wU(:).*eta.^2),addition];
  components=components+width*cparts/A.horizon_s;
  headingCost=headingCost+width*addition/A.horizon_s;
  sumCost=sumCost+width*curve(i)/A.horizon_s;
  if i==numel(A.time_s),costs(trial)=sumCost;end
 end
 if trial==1
  stage.cost=curve;stage.transition=curve;
  stage.yaw_integral_cost=headingCost;stage.rear_endpoint_Nm=rear;
  stage.cost_components=components;
 end
end

total=costs(1)+double(m~=current)*Qp.qp.switch_cost;
steady=costs(1);loss=stage.yaw_integral_cost;
if trials==2,stage.deferral_gain=(costs(2)-costs(1))*A.horizon_s/.1;end
end

function rate=rearRecoveryRate(mode,U,P,afterSwitch)
g=P.M4.native_torque_gains;R=P.R31;
switch mode
 case 0,ratio=g.LG;rate=P.modules.LG.torque_rate_up_Nmps;
 case 1,ratio=g.HG;rate=P.modules.HG.torque_rate_up_Nmps;
 case 2,ratio=g.HG;rate=g.HG*R.main_up_Nmps;
 case 3,ratio=min(g.TC_Main,g.TC_Aux);
  rate=min(P.modules.TC.torque_rate_up_Nmps,2*min(g.TC_Main*R.main_up_Nmps,g.TC_Aux*R.aux_up_Nmps));
end
rate=min(rate,ratio*R.main_up_Nmps);
if ~afterSwitch&&U.rear.transaction_phase==5,rate=min(rate,mssRestoreRate(mode,P));end
end

function rate=mssRestoreRate(mode,P)
g=P.M4.native_torque_gains;R=P.R31;
switch mode
 case 0,rate=g.LG*R.restore_main_Nmps;
 case 3,rate=2*min(g.TC_Main*R.restore_main_Nmps,g.TC_Aux*R.restore_aux_Nmps);
 otherwise,rate=g.HG*R.restore_main_Nmps;
end
end

function [mode,during,retained,grant]=forecastMode(time,current,target,plan)
mode=current;during=false;retained=false;grant=0;
if isempty(plan),return,end
for i=1:numel(plan.start_s)
 if time<plan.start_s(i),return,end
 if time<plan.grant_s(i)
  during=true;retained=all(ismember(plan.route(i:i+1),[1 2 3]));return
 end
 mode=plan.route(i+1);grant=plan.grant_s(i);
end
assert(mode==target,'R31:ModeForecast','Forecast route did not end at its elected target.');
end
