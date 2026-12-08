function d1_mss_lifecycle_sfun(b)
% D1 isolated derivative. Original core/ACK/dog/speed/dwell gates unchanged.
% Input1 carries wheel TR/delta/target/admission/TR. Input4 carries allocated
% budgets, previous final requests, actual motor bus voltages and budgetValid.
% The joint guard follows the original MSS assistance/rate logic and precedes
% delivered/core memory. The inner drive guard independently covers all paths.
% No native PASS is inferred from this source transformation.
% Existing Issue21 upper lifecycle + unchanged v1.1 core, actual M4 feedback.
% a38 (LOCAL_CLAUDE): retained-path hold also covers the post-engagement
% authority gap; supplies upstream validity and the equal-wheel-torque TC split.
b.NumDialogPrms=2;b.NumInputPorts=4;b.NumOutputPorts=3;
b.SetPreCompInpPortInfoToDynamic;b.SetPreCompOutPortInfoToDynamic;
iw=[5 26 70 7];ow=[4 4 20];
for k=1:4,b.InputPort(k).Dimensions=iw(k);b.InputPort(k).DatatypeID=0;b.InputPort(k).Complexity='Real';b.InputPort(k).DirectFeedthrough=true;end
for k=1:3,b.OutputPort(k).Dimensions=ow(k);b.OutputPort(k).DatatypeID=0;b.OutputPort(k).Complexity='Real';end
b.SampleTimes=[.001 0];b.SimStateCompliance='HasNoSimState';
b.RegBlockMethod('InitializeConditions',@init);b.RegBlockMethod('Outputs',@output);b.RegBlockMethod('Terminate',@term);
end
function init(~),state('init');end
function term(~),state('clear');end
function output(b)
try
 [y,life,trace]=state('step',double(b.CurrentTime),b.InputPort(1).Data(:),b.InputPort(2).Data(:),b.InputPort(3).Data(:),b.InputPort(4).Data(:),b.DialogPrm(1).Data,string(b.DialogPrm(2).Data));
catch ME
 global P0_UNIFIED_EVIDENCE_DIR R14_MSS_BINDING R14_MSS_PARAMS
 path=fullfile(P0_UNIFIED_EVIDENCE_DIR,'FIRST_MSS_NATIVE_FAILURE_POINT.mat');
 if ~isfile(path)
  point=struct('time_s',double(b.CurrentTime),'request5',b.InputPort(1).Data(:), ...
   'actual_native26',b.InputPort(2).Data(:),'actual_vehicle70',b.InputPort(3).Data(:), ...
   'B',R14_MSS_BINDING,'source_parameters',R14_MSS_PARAMS,'identifier',ME.identifier,'message',ME.message,'stack',ME.stack);
  point.mss_runtime_state=state('snapshot');
  save(path,'point','-v7.3');
 end
 rethrow(ME)
end
b.OutputPort(1).Data=y;b.OutputPort(2).Data=life;b.OutputPort(3).Data=trace;
r14_live_progress('stop_if_goal'); % optional scoped observation stop only
end
function [y,life,trace]=state(action,varargin)
persistent s core previousEnable lastTick cached delivered
global R14_MSS_BINDING R14_MSS_PARAMS R14_MSS_LOG R14_ALLOW_TRANSITION P0_UNIFIED_CONTEXT
y=[];life=[];trace=[];
switch action
 case 'init'
  global D1_MSS_GUARD_LOG D1_UPSTREAM_MAPPING_LOG
  D1_MSS_GUARD_LOG={};D1_UPSTREAM_MAPPING_LOG={};
  s=[];core={MotorSpeedSynchronizer.safeState(),MotorSpeedSynchronizer.safeState()};
  m1_transition_health('init');
  previousEnable=false(2,1);lastTick=-1;cached=[];delivered=zeros(2,1);
  R14_MSS_LOG=struct('time_s',{},'request5',{},'native26',{},'output4',{},'life4',{},'trace20',{});
 case 'snapshot'
  y=struct('lifecycle',s,'core',{core},'previous_enable',previousEnable,'last_tick',lastTick,'delivered',delivered);return
 case 'clear'
  s=[];core=[];cached=[];lastTick=[];
 case 'step'
  t=varargin{1};cmd=varargin{2};x=varargin{3};vehicle=varargin{4};tick=round(t/.001);
  assert(abs(t-.001*tick)<1e-10,'R14:MSSClock','MSS must execute on actual 1ms ticks.');
  if tick==lastTick,y=cached.y;life=cached.life;trace=cached.trace;return;end
  assert(tick==lastTick+1,'R14:MSSSkippedTick','Missing MSS tick.');
  m1_transition_health('clock',t);
  stepTimer=tic;r14_live_progress('phase',struct('name','mss_step_enter','time_s',t));
  assert(numel(x)==26&&numel(vehicle)==70&&all(isfinite([cmd;x;vehicle])),'R14:MSSNativeFeedback','Actual feedback must be finite.');
  protection4=varargin{5};V=varargin{6};
  assert(numel(protection4)==7&&all(isfinite(protection4))&&all(protection4(1:2)>=0),'D1:MSSProtectionInput','Require budgets, delivered requests, actual bus voltages and validity.');
  % These are previous final DELIVERED REQUESTS, never actual motor torque.
  if tick>0,delivered=protection4(3:4);end
  % x1:10 original lifecycle; 11/12 shaft speeds;13/14 actual torques;
  % 15/16 drive availability;17:22 A_R,HA,HB,B_R,HA,HB;23/24 regen;
  % 25/26 mechanical dog X1, in metres. All channels share one RT release.
  B=R14_MSS_BINDING;p=R14_MSS_PARAMS;r=B.planetary_rs_ratio;
  incomingRequest5=cmd;mappingRequest5=cmd;
  % The original MSS owns an active transaction until it completes. New
  % driver mode requests remain separate while mapping the active path.
  if ~isempty(s)&&s.phase>0&&ismember(s.target_mode,1:4),mappingRequest5(3)=s.target_mode;end
  upstream=d1_live_rear_request(V,mappingRequest5,x,vehicle(10:11),protection4,varargin{7});
  cmd=upstream.request5;cmd(3)=incomingRequest5(3);cmd(4)=min(cmd(4),incomingRequest5(4));cmd(5)=incomingRequest5(5);
  global D1_UPSTREAM_MAPPING_LOG
  if isempty(D1_UPSTREAM_MAPPING_LOG),D1_UPSTREAM_MAPPING_LOG={};end
  D1_UPSTREAM_MAPPING_LOG{end+1,1}=struct('time_s',t,'actual_source_native26',x,'incoming_request5',incomingRequest5,'decision',upstream);
  p.recovery_dwell_s=B.params{1}.dwell_time_s;
  mainReconstructed=(1+r(1))*x(19)-r(1)*x(17);
  auxReconstructed=(1+r(2))*x(20)-r(2)*x(17);
  residual=[x(11)-mainReconstructed;x(12)-auxReconstructed];
  assert(all(abs(residual)<=B.force_interface_tolerance),'R14:MSSNativeKinematics', ...
   'Native shaft/synchronizer kinematic residuals %.17g %.17g rad/s at %.17g.',residual(1),residual(2),t);
  kinematicValid=all(abs(residual)<=B.force_interface_tolerance);
  % Physical q=-X1: LG couples ring to HA; TC couples B carrier to HB.
  % Preserve the raw native26 legacy deltas; only source-bound target/side decoding changes.
  targets=[(1+r(1))*x(19)-r(1)*x(18);(1+r(2))*x(22)-r(2)*x(17)];
  deltas=[x(18)-x(17);x(22)-x(20)]; % HA-R for LG; HB-R for TC, physical X1 sign.
  target=1;if ismember(x(4),[1 2 3 4]),target=x(4);end
  admitted=logical(cmd(4))&&logical(R14_ALLOW_TRANSITION);
  if admitted&&~m1_transition_health('allowed_phys',[x(4) cmd(3)]),admitted=false;end
  if admitted
   assert(ismember(cmd(3),[1 2 3 4]),'R14:UnsupportedTransaction','Unsupported physical transaction.');
   if cmd(3)==4,assert(isfield(P0_UNIFIED_CONTEXT.M4,'allow_tv_transaction')&&P0_UNIFIED_CONTEXT.M4.allow_tv_transaction,'TV:ClosedTransaction','TV transaction is closed outside the isolated verified runner.');end
   target=cmd(3);
  end
  if ~isempty(s)&&s.phase>0,target=s.target_mode;end
  if target==1&&~isempty(s)&&((isfield(s,'source_mode')&&s.source_mode==2)||s.phase==8)
   targets(1)=x(19);deltas(1)=x(19)-x(17); % HG is A ring-to-HB contact
  end
  if target==4
   % TV uses the real B-HA hub, whereas accepted TC uses B-HB.
   targets(2)=(1+r(2))*x(21)-r(2)*x(17);deltas(2)=x(21)-x(20);
  end
  phaseBefore=0;if ~isempty(s),phaseBefore=s.phase;end
  % Future-mode feasibility admits a transaction; it does not authorize its
  % future motor requests on the current mechanical path. Seed UNLOAD with
  % previous final commands and retain that path until the real ACK.
  authority=d1_mss_command_authority(upstream.request5,x,phaseBefore,delivered,target);
  cmd(1:2)=authority.core_request5(1:2);
  D1_UPSTREAM_MAPPING_LOG{end}.authority_decision=authority;
  u=struct('mode_target',target,'mode_actual',x(4),'shift_status',x(1),'engagement_verified',x(2)>.5, ...
   'omega_RL_radps',vehicle(10),'omega_RR_radps',vehicle(11),'omega_main_radps',x(11),'omega_aux_radps',x(12), ...
   'delta_omega_sync_A_radps',deltas(1),'delta_omega_sync_B_radps',deltas(2), ...
   'Tm_request_Nm',cmd(1),'Ta_request_Nm',cmd(2),'Tm_actual_Nm',x(13),'Ta_actual_Nm',x(14), ...
   'Tm_available_Nm',x(15),'Ta_available_Nm',x(16),'sync_delta_valid',kinematicValid, ...
   'torque_speed_polarity_verified',true,'shift_enable_request',true, ...
   'dog_A_X1_m',x(25),'dog_B_X1_m',x(26), ...
   'omega_main_target_native_radps',targets(1),'omega_aux_target_native_radps',targets(2), ...
   'previous_main_command_Nm',delivered(1),'previous_aux_command_Nm',delivered(2));
  u.current_contact_delta_AB=zeros(2,1);
  if ismember(x(4),[1 2 3 4]),u.current_contact_delta_AB=r14_contact_delta_v2([x(4);x(17:22)]);end
  % The accepted TC lifecycle retains its HG Main path while Aux syncs.
  % Preserve its accepted, bounded Main request during backend busy feedback;
  % this is a command, never an actual torque or completion acknowledgement.
  % a38: native Main/Aux requests are zero until the upstream owner regains
  % physical authority with restored capability (r14_native_motor_requests),
  % which lags the verified engagement tick. The retained path is therefore
  % held through that gap as well; RESTORE then redistributes (transition step).
  upstreamValid=upstream.valid&&any(upstream.original_wheel_request5(1:2)~=0)&&authority.drive_authorized;
  if phaseBefore>=1&&phaseBefore<=4&&ismember(s.target_mode,[1 3 4])&&(logical(x(3))||~upstreamValid)
   u.Tm_request_Nm=r14_tc_latest_hold_main(delivered(1));
  end
  u.upstream_request_valid=upstreamValid;
  G=P0_UNIFIED_CONTEXT.M4.native_torque_gains;
  wheelHold=G.HG*delivered(1); % wheel-plane torque of the retained HG path
  % V2-C: finite signed capacity split at actual measured speed/Vdc capability.
  [u.tc_hold_main_target_Nm,u.tc_hold_aux_target_Nm]=v2c_tc_hold_split(wheelHold,G,max(0,x(15:16)),abs(x(23:24)));
  if target==4,u.tc_hold_main_target_Nm=wheelHold/G.HG;u.tc_hold_aux_target_Nm=0;end
  m=zeros(11,1);selected=1;if ismember(target,[3 4]),selected=2;end
  enabled=phaseBefore==3||(~isempty(s)&&s.phase==8&&s.recovery.stage==3);
  % Keep the accepted positive core configuration. Actual dynamic motor and
  % battery limits act below on the issued request, including zero capability.
  params=B.params{selected};
  if enabled&&~previousEnable(selected)
   core{selected}=MotorSpeedSynchronizer.safeState();core{selected}.previous_torque_cmd=delivered(selected);
  end
  released=abs(x(24+selected))<=p.dog_disengage_tol_m;
  input=struct('enable',enabled,'reset',false,'motor_speed_actual_radps',B.polarity(selected)*x(10+selected), ...
   'motor_speed_target_radps',B.polarity(selected)*targets(selected),'physical_delta_speed_radps',deltas(selected));
  if ~released||~kinematicValid,core{selected}.dwell_timer=int32(0);end
  [o,next]=MotorSpeedSynchronizer.step(input,core{selected},params,.001);
  assert(o.status_code>=0,'R14:MSSCoreFault','v1.1 status %d.',o.status_code);
  if ~released||~kinematicValid,next.dwell_timer=int32(0);o.sync_ready=false;o.dwell_elapsed_s=0;end
  core{selected}=next;
  m=[o.sync_torque_cmd_Nm;targets(selected)-x(10+selected);double(o.sync_ready);o.dwell_elapsed_s;double(o.saturated); ...
   double(o.status_code);B.polarity(selected)*params.ki*next.integral_error;0;0;double(next.dwell_timer);double(enabled)];
  recoveryEvent='';
  if ~isempty(s)&&s.phase==8
   permission=p4_transition_permission_v1(x(1),x(2));
   u.native_hardware_safe=permission.known_status&&~permission.shift_fault;
   [s,out,recoveryEvent]=m1_mss_recovery_step(s,u,p,m,t);
  else
   [s,out]=r14_issue21_transition_step(s,u,p,m);
   if s.phase==7&&ismember(s.fault,[1 2 3])
    permission=p4_transition_permission_v1(x(1),x(2));
    if kinematicValid&&permission.known_status&&~permission.shift_fault
     u.native_hardware_safe=true;
     [s,out,recoveryEvent]=m1_mss_recovery_step(s,u,p,m,t);
    end
   end
  end
  m1_mss_recovery_log(t,recoveryEvent,s,u);
  raw=[out.Tm_cmd_Nm;out.Ta_cmd_Nm];
  lo=max(B.signed_min_Nm,-abs(x(23:24)));hi=min(B.signed_max_Nm,max(0,x(15:16)));
  bounded=max(lo,min(hi,raw));
  [actual,commandBound]=m1_motor_command_bound(bounded,delivered,lo,hi,B.torque_up_Nmps,B.torque_down_Nmps,.001);
  m1_motor_bound_event(t,commandBound,x(13:14));
  assert(all(actual>=lo-1e-6&actual<=hi+1e-6),'R14:MSSActualCapability','Actuator capability dropped below the source rate-limited command.');
  transitionProtection=(s.phase>=1&&s.phase<=4)||s.phase==8||logical(x(3))||x(4)==0;
  protection=d1_guard_requests(actual,double(x(4)),-double(x(11:12)), ...
   double([hi(1);abs(lo(1));hi(2);abs(lo(2))]),logical(x(10)>.5&&protection4(1)>0&&protection4(7)==1), ...
   V.request_protection,double(protection4(1)),double(protection4(2)),logical(transitionProtection));
  actual=protection.protected;
  global D1_MSS_GUARD_LOG
  if isempty(D1_MSS_GUARD_LOG),D1_MSS_GUARD_LOG={};end
  D1_MSS_GUARD_LOG{end+1,1}=struct('time_s',t,'final_source_guard',protection,'protection4',protection4);
  % Core next command follows delivered adapter request, not an unserved PI value.
  if enabled,core{selected}.previous_torque_cmd=actual(selected);end
  previousEnable(:)=false;previousEnable(selected)=enabled;delivered=actual;
  nativeEnable=r14_tc_native_hold_enable(s.phase,s.target_mode,out.mode_to_P1C0,out.shift_enable,s.fault);
  if s.target_mode==2&&s.phase==1&&out.mode_to_P1C0==1&&s.fault==0,nativeEnable=true;end
  if s.phase==8&&~s.recovery.fatal,nativeEnable=logical(out.shift_enable);end
  if s.target_mode==4&&s.phase>=1&&s.phase<=4&&out.mode_to_P1C0==1&&s.fault==0,nativeEnable=true;end
  y=[actual;out.mode_to_P1C0;double(nativeEnable)];
  life=double([s.phase;s.target_mode;o.sync_ready;s.fault]);
  trace=[targets;deltas;residual;raw;actual;double(selected);double(enabled);double(o.sync_ready); ...
   o.dwell_elapsed_s;double(s.phase);double(s.fault);double(admitted);x(11:12);double(x(4))];
  assert(numel(trace)==20&&all(isfinite(trace)),'R14:MSSTrace','Native lifecycle trace must be finite.');
  R14_MSS_LOG(end+1)=struct('time_s',t,'request5',cmd,'native26',x,'output4',y,'life4',life,'trace20',trace); %#ok<AGROW>
  r14_durable_callback('mss',[t;cmd;x;vehicle;y;life;trace]);
  r14_live_progress('native',struct('time_s',t,'source_time_s',max(0,t-.001), ...
   'measured',t>=.002,'request5',cmd,'native26',x,'output4',y,'life4',life,'trace20',trace));
  r14_live_progress('timing',struct('name','mss_step','wall_s',toc(stepTimer)));
  r14_live_progress('phase',struct('name','mss_step_leave','time_s',t));
  assert(s.fault==0||(s.phase==8&&~s.recovery.fatal),'R14:MSSLifecycleFault','Original Issue21 lifecycle fault %g in phase %g at %.17g.',s.fault,s.phase,t);
  lastTick=tick;cached=struct('y',y,'life',life,'trace',trace);
end
end
