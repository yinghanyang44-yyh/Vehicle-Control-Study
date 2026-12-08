# 脱敏源码摘录

左栏为原始行号。省略行以标记替换。

```text
0001  function [O,S]=p0_unified_step(U,S,P)
0002  global P0_UNIFIED_EVIDENCE_DIR
0003  % One state owner for force/yaw allocation and rear execution authority.
0004  % Fx N, Mz Nm, axle-total wheel-plane torque Nm; positive driving only.
0005  % Does not issue hardware commands. Physical authority requires real ACK.
0006  % a38 (LOCAL_CLAUDE): bumpless seeding of the active mode controller when rear
0007  % physical authority with usable capability returns (see seedModeController).
0008  if isfield(P,'recovery') && any(~isfinite(U.vehicle))
0009   % Preserve the allocator's full-row hard stop, including a bad signal that
0010   % it needs independently of the supervisor. Keep the supervisor's last
0011   % measured decision for the failure record before asserting.
0012   prior=[];issued=0;
0013   if isstruct(S)&&isfield(S,'recovery'),prior=S.recovery;issued=S.last_delta_Nm;end
0014   U.rear.command_delta_previous_Nm=issued;
0015   cf=struct('tick',-Inf,'solved',false,'gain',NaN);
0016   failed=recovery_measurements(U,U.driver_packet,round(U.time_s/P.Ts),false(5,1),cf);
0017   decision=recovery_supervisor_step(failed,prior,P.recovery);
0018   f=fopen(fullfile(P0_UNIFIED_EVIDENCE_DIR,'RECOVERY_INVALID_PLANT_STOP.json'),'w');
0019   assert(f>=0,'Recovery:Journal');fprintf(f,'%s\n',jsonencode(struct('decision',decision,'bad_ports',find(~isfinite(U.vehicle)))));fclose(f);
0020  end
0021  assert(all(isfinite([U.time_s U.Fx_req_N U.Mz_req_Nm U.vehicle(:)']))&&U.Fx_req_N>=0,'U13:Demand');
0022  if isempty(S)
0023   S=struct('mode_CTRL',U.rear.reference_mode_CTRL,'mode_since_s',0,'pending_CTRL',-1, ...
0024    'pending_since_s',0,'tick',0,'last_front_Nm',0,'last_rear_Nm',0,'physical_mode_seen',false, ...
0025    'rear_apply_prev',false);
0026  end
0027  assert(abs(U.time_s-S.tick*P.Ts)<1e-10,'U13:TickOrder');
0028  if U.rear.authority==2 && U.rear.physical_confirmed
0029   [actualCTRL,actualMapOK]=rear_mode_code_map_v1(U.rear.actual_PHYS,'phys2ctrl');
0030   assert(actualMapOK,'R14:ActualModeMap','Confirmed PHYS mode must map uniquely to CTRL.');
0031   if ~S.physical_mode_seen||S.mode_CTRL~=actualCTRL,S.mode_CTRL=actualCTRL;S.mode_since_s=U.time_s;S.physical_mode_seen=true;end
0032  end
0033  v=U.vehicle(:);R=P.radius_m;w=v(8:11);kappa=v(24:27);
0034  avail=[max(abs(w(3:4)))<=P.modules.RBC2.lg_abs_speed_max_radps; ...
0035   max(abs(w(3:4)))<=P.modules.RBC2.sym_abs_speed_max_radps; % Native HG has no minimum speed; H2.1 starts at zero ...
0036   max(abs(w(3:4)))<=P.modules.RBC2.tv_abs_speed_max_radps; ...
0037   max(abs(w(3:4)))<=P.modules.RBC2.tc_abs_speed_max_radps;false];
0038  if isfield(P,'development_mode_mask_CTRL')
0039   assert(numel(P.development_mode_mask_CTRL)==5,'U13:DevelopmentModeScope');
0040   avail=avail&logical(P.development_mode_mask_CTRL(:));
0041  end
0042  s3=isfield(U,'s3_task');s3Fixed=false;s3Ready=true;s3Assist=true;s3Parked=false;
0043  recovery=isfield(P,'recovery');allowRequest=true;
0044  if recovery && isfield(P,'S3_TASK')
0045   s3=true;s3Parked=U.time_s<P.S3_TASK.release_s;s3Ready=s3_tv_ready(U);
0046  elseif s3
0047   s3Parked=U.time_s<P.S3_TASK.release_s;
0048   s3Ready=s3_tv_ready(U);s3Assist=U.s3_task.assist;s3Fixed=strcmp(P.S3_TASK.arm,'B');
0049   if strcmp(P.S3_TASK.arm,'A')
0050    assert(U.rear.actual_PHYS~=4,'S3:NoTVPhysicalMode');avail(3)=false;
0051   elseif ~s3Assist&&S.mode_CTRL~=2
0052    avail(3)=false; % MSS finishes any already admitted transaction under original authority
0053   end
0054  end
0055  rescueEnabled=isfield(P,'S1C2_RESCUE_ARM') && ~isempty(P.S1C2_RESCUE_ARM);
0056  if rescueEnabled
0057   if ~isfield(S,'c2_phase'),S.c2_phase=0;S.c2_prefix_passed=false;end
0058   if ~S.c2_prefix_passed && U.time_s>=P.S1C2_PREFIX_SECONDS+2*P.Ts-1e-10
0059    g=fullfile(getenv('M1_REPOSITORY_ROOT'),'integration','claude_s1_physics','s1c2','continuous_prefix.py');
0060    out=fullfile(P0_UNIFIED_EVIDENCE_DIR,'S1S2_CONTINUOUS_PREFIX.json');
0061  % [已省略此行]
0062     P0_UNIFIED_EVIDENCE_DIR,getenv('S1C2_REFERENCE_SHORT'),P.S1C2_PREFIX_SECONDS,out));
0063    assert(rc==0,'C2:ContinuousPrefix','Measured continuous foreground prefix failed: %s',msg);
0064    S.c2_prefix_passed=true;
0065   end
0066   [rescue,S.c2_phase]=s1c2_rescue_step(U,P,S.c2_phase,S.mode_CTRL);
0067   assert((isfield(P,'S1C2_MOBILITY') && P.S1C2_MOBILITY) || S.c2_phase<2 || S.c2_prefix_passed,'C2:UngatedHandoff');
0068   if ~rescue.front_drive_enabled
0069    U.front.available_Nm=0;
0070    U.front.engine_available_power_W=0;
0071   end
0072  end
0073  desired=S.mode_CTRL;
0074  if P.strategy==2
0075   if ~isfield(S,'mcqp'),S.mcqp=[];end
0076   if ~isfield(S,'mode_previous_Nm'),S.mode_previous_Nm=zeros(4,1);S.mode_initialized=false(4,1);end
0077   U.rear.mode_previous_Nm=S.mode_previous_Nm(S.mode_CTRL+1);
0078   U.rear.mode_initialized=S.mode_initialized(S.mode_CTRL+1);
0079   U.rear.previous_apply=S.rear_apply_prev;
0080   if isfield(S,'last_delta_Nm'),U.rear.command_delta_previous_Nm=S.last_delta_Nm;else,U.rear.command_delta_previous_Nm=0;end
0081   if recovery
0082    if ~isfield(S,'recovery'),S.recovery=[];S.recovery_active_previous=false;end
0083    cf=struct('tick',-Inf,'solved',false,'gain',NaN,'time_s',0);
0084    if isstruct(S.mcqp)&&isfield(S.mcqp,'tv_cf'),cf=S.mcqp.tv_cf;end
0085    U.rear.aligned_request_Nm=S.last_rear_Nm;
0086    y=recovery_measurements(U,U.driver_packet,S.tick,avail,cf);
0087    if (y.driver.Recovery_Enable==1 || S.recovery_active_previous || s3) && mod(S.tick,100)==0 && y.actual>=0
0088     for target=[0 2]
0089      profile=d1_vehicle_transition_profile(y.actual,target,U,P);
0090      budget=profile.duration_s+P.persistence_s+max(0,P.minimum_dwell_s-(U.time_s-S.mode_since_s));
0091      if target==0 && y.actual==1,budget=max(budget,1.5*1.139);end
0092      if target==0,y.lg_plan_s=budget+.5;else,y.tv_plan_s=budget+.5*y.tv_edges;end
0093     end
0094    end
0095    [sup,S.recovery]=recovery_supervisor_step(y,S.recovery,P.recovery);
0096    U.recovery=sup;
0097    if sup.override
0098     s3=true;s3Ready=s3_tv_ready(U);
0099     U.Mz_req_Nm=sup.Mz_cmd_Nm;
0100     allowRequest=sup.request_allowed && abs(y.issued)<1e-9;
0101     % Preserve an already engaged TV path while its issued difference decays.
0102     avail(3)=avail(3)&&(sup.goal_ctrl==2 || S.mode_CTRL==2);
0103    end
0104    if sup.handback || (sup.override && ~S.recovery_active_previous)
0105     S.pending_CTRL=-1;
0106    end
0107    S.recovery_active_previous=sup.override;
0108   end
0109   [mc,S.mcqp]=mcqp_a41_native_step(U,S.mcqp,P,S.mode_CTRL,avail);
0110   desired=mc.desired;
0111   if s3Fixed&&s3Assist&&avail(3)&&P.yaw_force_mapping_verified
0112    desired=s3_fixed_tv_next(S.mode_CTRL,avail);
0113   end
0114  elseif abs(U.Mz_req_Nm)>1e-6,desired=2;
0115  elseif abs(v(1))<P.modules.LG.u0&&max(max(kappa(3:4),0))>P.modules.LG.kappa_ref_LG,desired=0;
0116  elseif max(max(kappa(3:4),0))>P.modules.TC.kappa_ref_TC,desired=3;
0117  end
0118  if ~avail(desired+1),desired=S.mode_CTRL;end
0119  if desired~=S.pending_CTRL,S.pending_CTRL=desired;S.pending_since_s=U.time_s;end
0120  transition_requested=desired~=S.mode_CTRL;transition_blocked=false;
0121  [physTarget,mapOK]=rear_mode_code_map_v1(desired,'ctrl2phys');
0122  % R14: current physical truth, request admission, and completion are separate.
0123  request_admitted=transition_requested&&mapOK&&avail(desired+1)&&U.rear.authority==2&& ...
0124   U.rear.can_request&&~U.rear.transition_busy&& ...
0125   m1_transition_health('allowed_phys',[U.rear.actual_PHYS physTarget])&& ...
0126   U.time_s-S.mode_since_s>=P.minimum_dwell_s&&U.time_s-S.pending_since_s>=P.persistence_s&& ...
0127   ~s3Parked&&allowRequest&&(desired~=2||(P.yaw_force_mapping_verified&&s3Assist));
0128  if recovery && sup.override && request_admitted
0129   % Recheck both the mechanical hop and final target at admission under the
0130   % live D1 source protection. Route reachability alone cannot grant a shift.
0131   for candidate=unique([desired sup.goal_ctrl])
0132    bound=d1_vehicle_mode_map(candidate,U,P);
0133    request_admitted=request_admitted && bound.source_kinematic_valid && ...
0134     bound.continuation_feasible && bound.TR_max>0 && U.hv.valid;
0135   end
0136  end
0137  % A completion ACK is NEVER required to issue a new transaction request.
0138  % Physical actual state is updated above only from confirmed observations.
0139  if transition_requested,transition_blocked=~request_admitted;end
0140  refOK=U.rear.authority==1&&U.rear.reference_mode_CTRL==S.mode_CTRL;
0141  physicalOK=U.rear.authority==2&&U.rear.ready_to_apply&& ...
0142   U.rear.physical_confirmed&&~U.rear.transition_busy;
0143  rearOK=(refOK||physicalOK)&&avail(S.mode_CTRL+1);
0144  frontCap=max(0,U.front.available_Nm)*double(U.front.valid&&U.hv.valid);
0145  if refOK
0146   rearCap=P.modules.RBC2.rear_total_torque_max_Nm;
0147  else
0148   if isfield(P,'D1')
0149    dm=d1_vehicle_mode_map(S.mode_CTRL,U,P);rearCap=dm.TR_max;ok=dm.source_kinematic_valid&&physicalOK;
0150   else
0151   [rearCap,ok]=p2_rear_usable_capability_v1(U.rear.main_available_Nm,U.rear.aux_available_Nm,U.rear.actual_PHYS,physicalOK);
0152   end
0153   rearOK=rearOK&&ok;
0154  end
0155  rearCap=rearCap*double(rearOK&&U.hv.valid);
0156  if U.rear.torque_restoration_active
0157   rearCap=min(rearCap,U.rear.restored_wheel_cap_Nm); % measured/executor-owned recovery cap
0158  end
0159  if ~U.hv.valid,frontCap=0;rearCap=0;end
0160  % Apply the existing source P2 shared-HV/slip policy to both strategies.
0161  pu=struct('T_req_Nm',U.Fx_req_N*R,'T_F_available_Nm',frontCap,'T_R_available_Nm',rearCap, ...
0162   'shared_battery_capability_W',U.hv.drive_power_W,'gear_actual',U.front.gear_actual,'shift_active',U.front.shift_active, ...
0163   'm_actual',U.rear.actual_PHYS,'v_x_mps',v(1),'kappa_F',max(abs(kappa(1:2))),'kappa_R',max(abs(kappa(3:4))), ...
0164   'shared_hv_capability_valid',U.hv.valid,'front_capability_valid',U.front.valid, ...
0165   'rear_capability_valid',rearOK);
0166  [pu.kappa_F,frontSlipPolicy]=mcqp_front_drive_slip(U,P);
0167  caps=p2_prepare_capabilities_v1(pu,P.allocator);
0168  frontCap=caps.T_F_usable_Nm;rearCap=caps.T_R_usable_Nm;
0169  domainGate=mcqp_domain_partition(U.wheels,P,U.time_s);
0170  domainValid=domainGate.all_valid;domainOperational=domainGate.operational;
0171  reason=uint32(0);mfF=0;mfR=0;
0172  if domainOperational
0173   for j=1:4
0174    q=U.wheels(j);
0175    assert(q.time_s<=U.time_s+1e-10&&U.time_s-q.time_s<=P.Ts+1e-9,'U13:StaleDomain');
0176    assert(q.Fz_N>0&&q.Fx_max_N>=0&&isfinite(q.Fy_query_N),'U13:Domain');
0177   end
0178   % NET soil slices need the same Q-space conversion as the QP. This changes
0179   % information coordinates only; the existing mechanical authority is intact.
0180   torqueCaps=mcqp_wheel_torque_caps(U.wheels,P);
0181   mfF=2*min(torqueCaps(1:2));
0182   if S.mode_CTRL~=2,mfR=2*min(torqueCaps(3:4));
0183   else,mfR=sum(torqueCaps(3:4));end
0184  end
0185  torqueCaps=mcqp_wheel_torque_caps(U.wheels,P);
0186  wheelCapsNm=2*torqueCaps(3:4)';
0187  if P.strategy==2&&mc.force.active
0188   % Same MF force boundaries in a causal force-to-torque affine coordinate.
0189   tauCaps=max(0,([U.wheels(3:4).Fx_max_N]'-mc.force.bias_N)./mc.force.gain_NperNm);
0190   wheelCapsNm=2*tauCaps';mfR=sum(tauCaps);
0191  end
0192  if P.strategy==2
0193   if ~domainOperational,frontCap=0;rearCap=0;
0194   else
0195    frontCap=min(frontCap,mfF)*domainGate.usable_axes(1);
0196    rearCap=min(rearCap,mfR)*domainGate.usable_axes(2);
0197   end
0198   if ~domainValid,reason=bitor(reason,uint32(1));end
0199   % Held QP requests remain subject to current executor/capability protection.
0200   F=min(frontCap,max(0,mc.u(1)));T=min(rearCap,max(0,mc.u(2)));
0201  elseif P.strategy==0
0202   % Source P2 fixed split. No reciprocal redistribution.
0203   F=min(P.allocator.alpha_F0*pu.T_req_Nm,frontCap);
0204   T=min(P.allocator.alpha_R0*pu.T_req_Nm,rearCap);
0205  else
0206   if ~domainValid
0207    frontCap=0;rearCap=0;reason=bitor(reason,uint32(1));
0208   else
0209    frontCap=min(frontCap,mfF);rearCap=min(rearCap,mfR);
0210   end
0211   A=p2_analytical_allocator_v1(pu.T_req_Nm,frontCap,rearCap,P.allocator);
0212   F=A.T_F_cmd_Nm;T=A.T_R_cmd_Nm;
0213  end
0214  frontRecovered=false;
0215  if P.strategy==2
0216   if ~isfield(S,'front_recovery'),S.front_recovery=[];end
0217   [F,S.front_recovery,frontRecovered]=mcqp_front_recovery_request(F,frontCap,mc,U,P,S.front_recovery);
0218  end
0219  % Shared electric/mechanical drive power guard; preserve requested Fx/Mz.
0220  speed=max(abs(v(1)),P.modules.F1.WheelRadius_m*max(abs(w(1:2))));
0221  powerAvailable=U.hv.drive_power_W+U.front.engine_available_power_W;
0222  if speed>0&&((F+T)/R)*speed>powerAvailable
0223   scale=max(0,powerAvailable)/(((F+T)/R)*speed);F=F*scale;T=T*scale;
0224   reason=bitor(reason,uint32(2));
0225  end
0226  delta=0;Mz_plan=0;
0227  if S.mode_CTRL==2&&domainOperational&&domainGate.usable_axes(2)&&P.yaw_force_mapping_verified
0228   if P.strategy==2,delta=mc.u(3);else,delta=2*R*U.Mz_req_Nm/P.rear_track_m;end
0229   if s3&&(~s3Assist||~s3Ready),delta=0;end
0230   delta=max(-P.modules.TV.deltaT_cap_Nm,min(P.modules.TV.deltaT_cap_Nm,delta));
0231   lo=max(-T,T-wheelCapsNm(1));
0232   hi=min(T,wheelCapsNm(2)-T);
0233   if lo<=hi,delta=max(lo,min(hi,delta));else,T=0;delta=0;reason=bitor(reason,uint32(4));end
0234   Mz_plan=P.rear_track_m*delta/(2*R);
0235  end
0236  if transition_blocked,reason=bitor(reason,uint32(8));end
0237  if ~rearOK,reason=bitor(reason,uint32(16));end
0238  if rescueEnabled
0239   requestedRear=T; jointCap=Inf;
0240   if rescue.valid && rescue.phase>=1 && delta==0 && domainOperational
0241    % Bound both requested axle torques before the unmodified mode actuator.
0242    % The original NET projection still checks the real returned mode command.
0243    jointCap=s1c2_joint_rear_budget(U,P,frontCap,powerAvailable,speed);
0244    T=min([T jointCap rescue.rear_preview_cap_Nm]);
0245    F=min(frontCap,F+requestedRear-T);
0246    if speed>0,F=min(F,max(0,powerAvailable*R/speed-T));end
0247   end
0248  end
0249  if isfield(U.wheels,'fault')
0250   if any(strcmp({U.wheels.fault},'OBSERVATION_PROVISIONAL')),reason=bitor(reason,uint32(64));end
0251   if any(strcmp({U.wheels.fault},'Q_MEASUREMENT_CONFLICT')),reason=bitor(reason,uint32(128));end
0252   if any(strcmp({U.wheels.fault},'GROUND_CAPACITY_INSUFFICIENT')),reason=bitor(reason,uint32(256));end
0253  end
0254  % a38 (LOCAL_CLAUDE) bumpless authority return: when rear physical authority
0255  % with restored usable capability (re)appears, seed the active frozen mode
0256  % controller through its own Enable=0 pass-through with the actually delivered
0257  % rear wheel torque, so its rate-limited output continues from the delivered
0258  % value instead of restarting from zero. Controller laws are unchanged.
0259  applyNow=physicalOK&&rearOK&&rearCap>0;
0260  if applyNow&&~S.rear_apply_prev
0261   seedModeController(max(0,U.rear.actual_wheel_Nm),v,S.mode_CTRL,P.modules);
0262  end
0263  S.rear_apply_prev=applyNow;
0264  % Existing mode controllers retain their actual rate/slip dynamics.
0265  modeInput=T;execution=struct('valid',false,'predicted_Nm',T,'lower_Nm',0,'upper_Nm',rearCap, ...
0266   'unreachable',false,'unavoidable_excess_Nm',0);
0267  if P.strategy==2&&ismember(S.mode_CTRL,[0 1 3])
0268   [modeInput,execution]=mcqp_execution_request(T,min(rearCap,mfR),S.mode_CTRL,U,P);
0269   if rearOK
0270    % Credit only road-feasible rear contact torque; do not count surplus shaft
0271    % torque accelerating a slipping wheel as delivered vehicle traction.
0272    expectedRear=min(mfR,max(0,execution.predicted_Nm));
0273    F=min(frontCap,max(0,F+T-expectedRear));
0274    if speed>0&&((F+T)/R)*speed>powerAvailable
0275     F=max(0,min(F,powerAvailable*R/speed-T));
0276    end
0277   end
0278  end
0279  frontRelease=struct('active',false);
0280  if P.strategy==2&&isfield(P,'R3')&&P.R3.front
0281   % Last front action: recovery/transition compensation cannot bypass it.
0282   releaseCap=frontCap;
0283   if speed>0,releaseCap=min(releaseCap,max(0,powerAvailable*R/speed-T));end
0284   [F,frontRelease]=r3_front_request(F,releaseCap,S.last_front_Nm,mc.front_reachability,P);
0285  end
0286  if strcmp(getenv('M1_FIX_FRONT_CMD_NOISE'),'1')&&abs(F)<1e-9
0287   % Issue131 fix 5 (isolated, default off). A front request of order 1e-16 N*m is rounding residue of the allocator
0288   % arithmetic, but the front powertrain tests cmd>0, so residue against exact zero switches engine availability and
0289   % steps the axle by 10-20 N*m. Below 1e-9 N*m the request is treated as the zero it is.
0290   F=0;
0291  end
0292  addSlip=~s3||(s3Assist&&s3Ready&&~s3Fixed);
0293  if recovery && sup.override
0294   % The held 10 ms endpoint can predate entry or handback. The frozen
0295   % actuator still slews from its own state and keeps its normal safety guard.
0296   delta=max(-sup.dT_envelope_Nm,min(sup.dT_envelope_Nm,delta));
0297   addSlip=sup.tv_authorized;
0298  end
0299  [T_exec,delta_exec,active]=modeStep(modeInput,delta,v,S.mode_CTRL,P.modules,U.steering_rad,P.strategy==2,wheelCapsNm,addSlip);
0300  if s3&&~s3Ready,delta_exec=0;end
0301  if s3Parked,F=0;frontCap=0;T_exec=0;delta_exec=0;end
0302  modeReturn=T_exec;
0303  if P.strategy==2
0304   % Observe the actual unmasked return, including calls made while MSS owns the
0305   % physical path. This follows state; it does not reset the frozen controller.
0306   S.mode_previous_Nm(S.mode_CTRL+1)=T_exec;S.mode_initialized(S.mode_CTRL+1)=true;
0307  end
0308  if ~rearOK||(domainGate.local_active&&~domainGate.usable_axes(2)),T_exec=0;delta_exec=0;end
0309  if S.mode_CTRL==2&&~P.yaw_force_mapping_verified
0310   delta_exec=0;reason=bitor(reason,uint32(32));
0311  end
0312  [F,frontNet]=mcqp_front_net_request(F,frontCap,T_exec,delta_exec,U,P,powerAvailable,speed);
0313  if rescueEnabled
0314   row=[U.time_s;rescue.sample_s;rescue.phase;rescue.x_m(:);rescue.front_drive_enabled;rescue.arrival_s; ...
0315    rescue.rear_preview_cap_Nm;jointCap;requestedRear;T;modeInput;T_exec;F;frontNet.lower_Nm;frontNet.upper_Nm; ...
0316    frontNet.feasible;U.front.actual_Nm;U.rear.actual_wheel_Nm];
0317   fid=fopen(fullfile(P0_UNIFIED_EVIDENCE_DIR,'S1S2_HANDOFF_1MS.f64'),'ab','ieee-le');
0318   assert(fid>=0,'C2:HandoffJournal');n=fwrite(fid,row,'double');fclose(fid);assert(n==numel(row),'C2:HandoffJournal');
0319  end
0320  if frontNet.tracking_saturated
0321   if ~isfield(S,'c2_tracking_saturated') || ~S.c2_tracking_saturated
0322    fid=fopen(fullfile(P0_UNIFIED_EVIDENCE_DIR,'C2_DRIVER_TRACKING_EVENTS.f64'),'ab','ieee-le');assert(fid>=0);
0323    fwrite(fid,[U.time_s frontNet.request_upper_Nm frontNet.physical_lower_Nm frontNet.physical_upper_Nm F T_exec],'double');fclose(fid);
0324   end
0325   S.c2_tracking_saturated=true;
0326  elseif isfield(S,'c2_tracking_saturated')
0327   S.c2_tracking_saturated=false;
0328  end
0329  if ~frontNet.feasible && ~frontNet.tracking_saturated
0330   failed=struct('time_s',U.time_s,'front',frontNet,'policy',frontSlipPolicy, ...
0331    'scope','EMPTY_ORIGINAL_NET_AND_SOURCE_COMMAND_INTERSECTION','MAIN_PROMOTION','NO');
0332   path=fullfile(P0_UNIFIED_EVIDENCE_DIR,'S1_NET_INFEASIBLE.json');
0333   if ~isfile(path),fid=fopen(path,'w','n','UTF-8');assert(fid>=0);fprintf(fid,'%s',jsonencode(failed,PrettyPrint=true));fclose(fid);end
0334   error('S1:NetControlInfeasible','Current original NET band and protected source/HV command limits have no intersection.');
0335  end
0336  pre=double(avail);cmd=double([rearOK;S.mode_CTRL;T_exec;delta_exec;w(3);w(4);1]);
0337  % Main/Aux are requests only unless an actual physical actuator owner ACKs.
0338  mainReq=0;auxReq=0;
0339  switch S.mode_CTRL
0340   case 0,mainReq=T_exec/P.modules.RBC2.K_LG;
0341   case 1,mainReq=T_exec/P.modules.RBC2.K_HG;
0342   case 3
0343    mainReq=T_exec/(2*P.modules.RBC2.K_TC);auxReq=mainReq;
0344   case 2
0345    if isfield(P,'D1'),mainReq=0;auxReq=0; % real D1 source map owns this below
0346    elseif P.strategy==2,[mainReq,auxReq]=mcqp_tv_motor_map(T_exec,delta_exec);
0347    else,mainReq=T_exec/P.modules.RBC2.K_MAIN;auxReq=delta_exec/P.modules.RBC2.K_TV;end
0348  end
0349  reportedActualCTRL=S.mode_CTRL;
0350  if U.rear.authority==2&&~U.rear.physical_confirmed,reportedActualCTRL=-1;end
0351  O=struct('front_axle_request_Nm',F,'rear_axle_request_Nm',T_exec,'DeltaT_rear_Nm',delta_exec, ...
0352   'alphaFR',[F T]/max(F+T,eps),'Fx_req_N',U.Fx_req_N,'Mz_req_Nm',U.Mz_req_Nm, ...
0353   'Fx_planned_N',(F+T)/R,'Fx_unmet_planned_N',max(0,U.Fx_req_N-(F+T)/R), ...
0354   'Fx_unmet_after_mode_dynamics_N',max(0,U.Fx_req_N-(F+T_exec)/R), ...
0355   'Mz_planned_Nm',Mz_plan,'Mz_unmet_Nm',U.Mz_req_Nm-Mz_plan, ...
0356   'mode_request_CTRL',desired,'mode_actual_CTRL',reportedActualCTRL,'mode_actual_PHYS',U.rear.actual_PHYS, ...
0357   'authority',U.rear.authority,'transition_blocked',transition_blocked,'physical_ACK',U.rear.synchronizer_ACK, ...
0358   'physical_MainAux_apply_authority',physicalOK,'Main_request_Nm',mainReq,'Aux_request_Nm',auxReq, ...
0359   'front_compensation_available_Nm',max(0,frontCap-F),'rear_handover_shortfall_Nm',max(0,T-T_exec), ...
0360   'front_tracking_error_Nm',S.last_front_Nm-U.front.actual_Nm,'rear_tracking_error_Nm',S.last_rear_Nm-U.rear.actual_wheel_Nm, ...
0361   'front_cap_Nm',frontCap,'rear_cap_Nm',rearCap,'mf_front_cap_Nm',mfF,'mf_rear_cap_Nm',mfR, ...
0362   'domain_valid',domainValid,'domain_operational',domainOperational, ...
0363   'domain_usable_axes',domainGate.usable_axes,'saturated',F+T<pu.T_req_Nm-1e-6||abs(U.Mz_req_Nm-Mz_plan)>1e-6, ...
0364   'reason_mask',double(reason),'Ts_s',P.Ts,'rbc2_input',cmd,'preselection5',pre, ...
0365   'supervisor5',double([S.mode_CTRL;desired;S.pending_CTRL;transition_blocked;1]), ...
0366   'transaction_admitted',request_admitted,'mode_request_PHYS',physTarget,'controller_active',active,'tick',S.tick,'strategy',P.strategy);
0367  % Kinematic audit only. This is NOT a physical engagement or yaw-admission flag.
0368  O.tv_delta_mapping_verified=true;
0369  if recovery,O.recovery=sup;O.recovery_measurements=y;end
0370  O.front_NET=frontNet;O.front_slip_policy=frontSlipPolicy;
0371  if isfield(P,'S1_TMRW_NATIVE_ENVELOPE')&&P.S1_TMRW_NATIVE_ENVELOPE
0372   % Execution monitor (observation only): commanded band versus actual delivered torque, wheel speed,
0373   % slip and terrain-normal load, so steady-envelope use is checked against real wheel dynamics.
0374   ev=nan(1,6);if isfield(frontNet,'envelope'),ev=[double(all(frontNet.envelope.valid)) frontNet.envelope.T_brake_peak_Nm(:).' frontNet.envelope.T_drive_peak_Nm(:).' NaN];end
0375   row=[U.time_s double(frontNet.active) frontNet.lower_Nm frontNet.upper_Nm frontNet.before_Nm frontNet.after_Nm ev(1:5) ...
0376    [U.wheels.Fn_terrain_N] [U.wheels.Fz_N] U.front.actual_Nm U.rear.actual_wheel_Nm U.vehicle(1) U.vehicle(24:27).' double(S.mode_CTRL)];
0377   fid=fopen(fullfile(P0_UNIFIED_EVIDENCE_DIR,'S1_ENVELOPE_MONITOR_1MS.f64'),'a','ieee-le');assert(fid>=0);fwrite(fid,row,'double');fclose(fid);
0378  end
0379  O.tv_common_projection_Nm=double(S.mode_CTRL==2)*max(0,T-T_exec);
0380  O.tv_common_floor_residual_Nm=double(S.mode_CTRL==2)*max(0,T_exec-T);
0381  if isfield(U.wheels,'use_sc2dtyc')&&any([U.wheels.use_sc2dtyc])
0382   planned=mcqp_wheel_net_force([F;T;delta],U.wheels,P);
0383   decoded=mcqp_wheel_net_force([F;T_exec;delta_exec],U.wheels,P);
0384   if ~rearOK
0385    planned(3:4)=U.vehicle(14:15);decoded(3:4)=U.vehicle(14:15); % MSS-owned delivery is already NET
0386   end
0387   O.Fx_planned_N=sum(planned);O.Fx_unmet_planned_N=max(0,U.Fx_req_N-sum(planned));
0388   O.Fx_unmet_after_mode_dynamics_N=max(0,U.Fx_req_N-sum(decoded));
0389   O.Mz_planned_Nm=P.rear_track_m*(planned(4)-planned(3))/2;
0390   O.Mz_unmet_Nm=U.Mz_req_Nm-O.Mz_planned_Nm;
0391  end
0392  O.tv_unavoidable_request_slice_excess_Nm=double(S.mode_CTRL==2)*max([0 T_exec-delta_exec-wheelCapsNm(1) T_exec+delta_exec-wheelCapsNm(2)]);
0393  if P.strategy==2
0394   O.mcqp=mc;O.mcqp.front_recovery_authorized=frontRecovered;
0395   O.mcqp.front_release=frontRelease;
0396   O.mcqp.front_protected_request_Nm=F;O.mcqp.rear_protected_request_Nm=T;
0397   O.mcqp.rear_after_mode_dynamics_Nm=T_exec;
0398   O.mcqp.mode_input_request_Nm=modeInput;O.mcqp.execution=execution;
0399   O.mcqp.execution_prediction_error_Nm=modeReturn-execution.predicted_Nm;
0400   O.mcqp.mechanical_excess_over_contact_plan_Nm=max(0,T_exec-T);
0401   O.mcqp.current_mode_contact_torque_credit_Nm=double(rearOK)*min(mfR,max(0,execution.predicted_Nm));
0402   O.mcqp.current_unavoidable_road_excess_Nm=double(rearOK)*max(0,execution.predicted_Nm-mfR);
0403   O.mcqp.current_request_equivalent_Fx_N=(F+O.mcqp.current_mode_contact_torque_credit_Nm)/R;
0404   if isfield(U.wheels,'use_sc2dtyc')&&any([U.wheels.use_sc2dtyc])
0405    credit=mcqp_wheel_net_force([F;O.mcqp.current_mode_contact_torque_credit_Nm;delta_exec],U.wheels,P);
0406    if ~rearOK,credit(3:4)=U.vehicle(14:15);end
0407    O.mcqp.current_request_equivalent_Fx_N=sum(credit);
0408   end
0409  end
0410  if isfield(P,'S1_AXLE_LOCAL')&&P.S1_AXLE_LOCAL
0411   logDomain(U.time_s,domainGate,U.wheels,frontCap,rearCap);
0412  end
0413  S.last_front_Nm=F;S.last_rear_Nm=T_exec;S.last_delta_Nm=delta_exec;S.tick=S.tick+1;
0414  end
0415  
0416  function logDomain(t,D,w,frontCap,rearCap)
0417  global P0_UNIFIED_EVIDENCE_DIR
0418  row=[t;double(D.all_valid);double(D.operational);double(D.usable_axes(:)); ...
0419   double([w.valid]');double(D.local_active);frontCap;rearCap];
0420  assert(numel(row)==12&&all(isfinite(row)),'S1:DomainJournal');
0421  f=fopen(fullfile(P0_UNIFIED_EVIDENCE_DIR,'S1_DOMAIN_ISOLATION_1MS.f64'),'ab','ieee-le');assert(f>=0);
0422  c=onCleanup(@()fclose(f));assert(fwrite(f,row,'double')==12);
0423  end
0424  
0425  function seedModeController(seed,v,m,P)
0426  % a38: Enable=0 pass-through of the frozen controller sets its internal
0427  % prev_cmd to the (bounded) request; no torque is issued by this call.
0428  switch m
0429   case 0
0430    Q=P.LG;rear_lg_traction_step_v1(0,v(1),v(26),v(27),seed,Q.kappa_ref_LG,Q.kappa_lim_LG,Q.kappa_release_LG, ...
0431     Q.slip_gain_LG,Q.torque_min_scale_LG,Q.rear_total_torque_max_Nm,Q.torque_rate_up_Nmps,Q.torque_rate_down_Nmps,Q.Ts);
0432   case 1
0433    Q=P.HG;rear_hg_recovery_step_v1(0,v(1),v(26),v(27),seed,Q.kappa_ref_HG,Q.kappa_lim_HG,Q.kappa_release_HG, ...
0434     Q.slip_gain_HG,Q.torque_min_scale_HG,Q.v_recovery_low_mps,Q.v_recovery_full_mps,Q.recovery_min_factor,Q.smooth_tau_s, ...
0435     Q.rear_total_torque_max_Nm,Q.torque_rate_up_Nmps,Q.torque_rate_down_Nmps,Q.Ts);
0436   case 3
0437    Q=P.TC;rear_tc_traction_step_v1(0,v(1),v(26),v(27),seed,Q.kappa_ref_TC,Q.kappa_lim_TC,Q.kappa_release_TC, ...
0438     Q.slip_gain_TC,Q.torque_min_scale_TC,Q.release_boost_TC,Q.high_request_threshold_Nm,Q.rear_total_torque_max_Nm,Q.torque_rate_up_Nmps,Q.torque_rate_down_Nmps,Q.Ts);
0439   otherwise
0440    % TV keeps its own accepted state handling.
0441  end
0442  end
0443  
0444  function [t,d,active]=modeStep(req,delta,v,m,P,steer,mcqpOwnsYaw,wheelCapsNm,addSlip)
0445  d=0;active=false;
0446  switch m
0447   case 0
0448    Q=P.LG;[t,~,~,active]=rear_lg_traction_step_v1(1,v(1),v(26),v(27),req,Q.kappa_ref_LG,Q.kappa_lim_LG,Q.kappa_release_LG, ...
0449     Q.slip_gain_LG,Q.torque_min_scale_LG,Q.rear_total_torque_max_Nm,Q.torque_rate_up_Nmps,Q.torque_rate_down_Nmps,Q.Ts);
0450   case 1
0451    Q=P.HG;[t,~,~,active]=rear_hg_recovery_step_v1(1,v(1),v(26),v(27),req,Q.kappa_ref_HG,Q.kappa_lim_HG,Q.kappa_release_HG, ...
0452     Q.slip_gain_HG,Q.torque_min_scale_HG,Q.v_recovery_low_mps,Q.v_recovery_full_mps,Q.recovery_min_factor,Q.smooth_tau_s, ...
0453     Q.rear_total_torque_max_Nm,Q.torque_rate_up_Nmps,Q.torque_rate_down_Nmps,Q.Ts);
0454   case 3
0455    Q=P.TC;[t,~,~,active]=rear_tc_traction_step_v1(1,v(1),v(26),v(27),req,Q.kappa_ref_TC,Q.kappa_lim_TC,Q.kappa_release_TC, ...
0456     Q.slip_gain_TC,Q.torque_min_scale_TC,Q.release_boost_TC,Q.high_request_threshold_Nm,Q.rear_total_torque_max_Nm,Q.torque_rate_up_Nmps,Q.torque_rate_down_Nmps,Q.Ts);
0457   case 2
0458    % TV wheel differential is admitted only under actual current TV authority.
0459    % Existing TV dynamics/rate owner remains the accepted controller.
0460    persistent prev
0461    if isempty(prev),prev=0;end
0462    Q=P.TV;
0463    previous=prev;
0464    [t,tvDelta,~,active,~,~,~,guard,slipDelta,~,~,~,~,~]=rear_tv_cornering_yaw_assist_step_v1(1,v(1),v(26),v(27),v(3),steer,req, ...
0465     Q.deltaT_cap_Nm,Q.deltaT_rate_limit_Nmps,Q.yaw_control_sign,Q.K_slip_Nm,Q.K_yaw_Nm_per_radps,Q.slip_deadband, ...
0466     Q.yaw_deadband_radps,Q.wheelbase_m,Q.yaw_ref_abs_max_radps,Q.yaw_error_guard_ref_radps,Q.yaw_rate_guard_ref_radps,Q.guard_min_factor,Q.Ts,prev);
0467    requestedDelta=delta+tvDelta;
0468    if mcqpOwnsYaw
0469     % One owner for yaw request; retain the frozen slip correction, yaw safety
0470     % guard, differential slew and policy bounds. No second yaw demand is added.
0471     requestedDelta=(delta+double(addSlip)*slipDelta)*guard;
0472    end
0473    d=max(previous-Q.deltaT_rate_limit_Nmps*Q.Ts,min(previous+Q.deltaT_rate_limit_Nmps*Q.Ts,requestedDelta));
0474    if mcqpOwnsYaw
0475     d=max(-Q.deltaT_cap_Nm,min(Q.deltaT_cap_Nm,d));
0476    else
0477     d=max(-min(t,Q.deltaT_cap_Nm),min(min(t,Q.deltaT_cap_Nm),d));
0478    end
0479    if mcqpOwnsYaw
0480     % Do not project the differential AFTER its slew limiter: that jumps
0481     % a 10ms QP endpoint directly onto the 1ms request. Reduce common torque
0482     % to the value feasible with the differential the original law can issue.
0483     feasibleCommon=min([t,wheelCapsNm(1)+d,wheelCapsNm(2)-d]);
0484     % The retained differential cannot vanish faster than the original
0485     % slew law. Its positive-wheel common-torque floor is unavoidable when
0486     % the requested common torque falls faster. Disclose residual slice excess
0487     % rather than declaring a zero request executable or changing Plant forces.
0488     % The QP retains its MF constraints; native motor/HV limits remain in force.
0489     t=max(abs(d),max(0,feasibleCommon));
0490    end
0491    prev=d;
0492   otherwise,error('U13:Mode','No SC or undefined execution');
0493  end
0494  end
```
