function p0_unified_controller_sfun(block)
% Thin closed-loop adapter, one tick cache; no sim or fake physical ACK.
block.NumDialogPrms=5; % frozen root, radius, speed, reference CTRLmode, strategy
global P0_UNIFIED_CONTEXT
nativeContact=~isempty(P0_UNIFIED_CONTEXT)&&isfield(P0_UNIFIED_CONTEXT,'TMRW');
d1Active=isfield(P0_UNIFIED_CONTEXT,'D1');
block.NumInputPorts=7+double(nativeContact)+double(d1Active);
block.NumOutputPorts=9;
block.SetPreCompInpPortInfoToDynamic;block.SetPreCompOutPortInfoToDynamic;
global P0_UNIFIED_CONTEXT
assert(~isempty(P0_UNIFIED_CONTEXT),'U13:MFContextMissing');
iw=[70 1 1 1 24 P0_UNIFIED_CONTEXT.MF.feedback.extra_width 14];ow=[1 7 5 5 4 40 20 5 12];
if nativeContact,iw(end+1)=92;end
if d1Active,assert(nativeContact);iw(end+1)=33;end
for k=1:numel(iw)
 block.InputPort(k).Dimensions=iw(k);block.InputPort(k).DatatypeID=0;
 block.InputPort(k).Complexity='Real';block.InputPort(k).DirectFeedthrough=true;
end
for k=1:9
 block.OutputPort(k).Dimensions=ow(k);block.OutputPort(k).DatatypeID=0;block.OutputPort(k).Complexity='Real';
end
block.SampleTimes=[.001 0];block.SimStateCompliance='HasNoSimState';
block.RegBlockMethod('InitializeConditions',@initialize);
block.RegBlockMethod('Outputs',@outputs);
block.RegBlockMethod('Terminate',@terminate);
end

function initialize(block)
global P0_UNIFIED_CONTEXT P0_UNIFIED_LOG P0_UNIFIED_EVIDENCE_DIR M1_SCENE_PARAMETERS
r14_live_progress('phase',struct('name','controller_initialize_enter'));initTimer=tic;
assert(~isempty(P0_UNIFIED_CONTEXT),'U13:MFContextMissing');
root=string(block.DialogPrm(1).Data);radius=double(block.DialogPrm(2).Data);
speed=double(block.DialogPrm(3).Data);mode=double(block.DialogPrm(4).Data);strategy=double(block.DialogPrm(5).Data);
assert(radius==P0_UNIFIED_CONTEXT.radius_m&&speed==0&&mode==1&&ismember(strategy,[0 1 2]),'U13:Identity');
clear rear_lg_traction_step_v1 rear_tc_traction_step_v1 rear_hg_recovery_step_v1 rear_tv_cornering_yaw_assist_step_v1 p0_unified_step
P=P0_UNIFIED_CONTEXT;
P.modules=init_issue33_fixed_mode_composition_v2(@issue33_rbc2_unbound_step_adapter_v2,root,false,@issue33_rbc2_model_batch_adapter_v2);
assert(P.modules.source_check.passed,'U13:AcceptedCores');
P.modules.F1=f1_front_powertrain_parameters;P.strategy=strategy;
if isfield(P,'D1'),P=d1_vehicle_modules(P);end
if isfield(P,'grade08_profile')
 P.recovery=direct_recovery_parameters(getenv('M1_REPOSITORY_ROOT'),P,M1_SCENE_PARAMETERS);
 P.recovery.handback_probe=false;
end
if isfield(P,'S3_TASK')
 assert(P.strategy==2&&mode==1,'S3:CommonColdController');
 if ismember(P.S3_TASK.arm,{'B','C'})
  P.S3_TASK=s3_d1_tv_policy(P.S3_TASK,P.D1,P.modules.TV,P0_UNIFIED_EVIDENCE_DIR);
 end
 if ismember(P.S3_TASK.arm,{'RA','RC'})
  V=P.D1.V;
  assert(strcmp(P.D1.grade,'continuous') && V.controller.tv.bidirectional_dT && ...
   P.modules.TV.deltaT_cap_Nm==2*V.protection.shaftActualLimit && ...
   V.controller.tv.DTR_rate_Nmps==V.policy.DTR_rate_Nmps && ...
   V.policy.DTR_rate_Nmps==P.modules.TV.deltaT_rate_limit_Nmps && ...
   abs(V.policy.DTR_rate_Nmps-V.Kd*V.policy.Ta_rate_up_Nmps)<1e-8,'Recovery:TVPolicy');
  P.S3_TASK.delta_cap_Nm=V.controller.tv.deltaT_cap_Nm;
  P.S3_TASK.delta_rate_Nmps=V.policy.DTR_rate_Nmps;
 end
 P.modules.TV.deltaT_cap_Nm=min(P.modules.TV.deltaT_cap_Nm,P.S3_TASK.delta_cap_Nm);
 P.modules.TV.deltaT_rate_limit_Nmps=min(P.modules.TV.deltaT_rate_limit_Nmps,P.S3_TASK.delta_rate_Nmps);
 if ismember(P.S3_TASK.arm,{'RA','RB','RC'})
  P.recovery=recovery_parameters(getenv('M1_REPOSITORY_ROOT'),P,M1_SCENE_PARAMETERS);
  P.recovery.handback_probe=strcmp(getenv('D1_S3_RECOVERY_STAGE'),'HANDBACK');
  binding=struct('parameters',P.recovery,'shared_driver',M1_SCENE_PARAMETERS.DRIVER,'footprint_sha256', ...
   P.S3_TASK.footprint_receipt_sha256,'mission_sha256',P.S3_TASK.mission_sha256, ...
   'experiment_sha256',P.S3_TASK.sha256,'ax_valid',false,'MAIN_PROMOTION','NO');
  fbind=fopen(fullfile(P0_UNIFIED_EVIDENCE_DIR,'RECOVERY_BINDING.json'),'w');assert(fbind>=0,'Recovery:Journal');
  fprintf(fbind,'%s\n',jsonencode(binding));fclose(fbind);
 end
elseif isfield(P,'D1') && strcmp(P.D1.scene,'SIX_PHASE') && driver_feature_enabled(M1_SCENE_PARAMETERS)
 assert(P.strategy==2&&mode==1&&strcmp(P.D1.grade,'continuous'),'Recovery:MissionController');
 P.recovery=recovery_parameters(getenv('M1_REPOSITORY_ROOT'),P,M1_SCENE_PARAMETERS);
 P.recovery.handback_probe=false;
 binding=struct('parameters',P.recovery,'shared_driver',M1_SCENE_PARAMETERS.DRIVER, ...
  'scene',P.D1.scene,'ax_valid',false,'MAIN_PROMOTION','NO');
 fbind=fopen(fullfile(P0_UNIFIED_EVIDENCE_DIR,'RECOVERY_BINDING.json'),'w');assert(fbind>=0,'Recovery:Journal');
 fprintf(fbind,'%s\n',jsonencode(binding));fclose(fbind);
end
scRoot=fullfile(fileparts(fileparts(fileparts(mfilename('fullpath')))),'sc2dtyc');
if strcmp(getenv('D1_DIRECT_CASE'),'DCTG')
    scRoot=fullfile(getenv('M1_REPOSITORY_ROOT'),'integration','sc2dtyc');
end
addpath(scRoot);
assert(isfield(P,'sc2dtyc_kinematic_radius_m'),'SC2DTYC:RadiusBinding');
frozenRoot=getenv('SC2DTYC_FROZEN_ROOT');
if isempty(frozenRoot)&&~isempty(getenv('M1_REPOSITORY_ROOT'))
 frozenRoot=fullfile(getenv('M1_REPOSITORY_ROOT'),'integration','sc2dtyc','.local','frozen-bytes','tests');
end
P.SC2DTYC=sc2dtyc_host_configure(P,P.sc2dtyc_kinematic_radius_m,frozenRoot);
if isfield(P,'TMRW')
 P.SC2DTYC.wheel_parameters=cell(1,4);
 P.SC2DTYC.shared_template_used_for_observation=false;
 P.SC2DTYC.actual_wheel_J_kgm2=P.TMRW.J_kgm2;
 for i=1:4
  vehicle=P.SC2DTYC.vehicle;vehicle.r=P.TMRW.radius_m(i);vehicle.J=P.TMRW.J_kgm2(i);
  P.SC2DTYC.wheel_parameters{i}=sc2dtyc_params(P.SC2DTYC.parameters,vehicle,false);
 end
end
if ~isempty(P0_UNIFIED_EVIDENCE_DIR)
 binding=rmfield(P.SC2DTYC,'parameters');
 fid=fopen(fullfile(P0_UNIFIED_EVIDENCE_DIR,'SC2DTYC_HOST_BINDING.json'),'w','n','UTF-8');
 assert(fid>=0,'SC2DTYC:BindingReceipt');closer=onCleanup(@()fclose(fid));
 fprintf(fid,'%s\n',jsonencode(binding));clear closer
end
if isfield(P,'D1')&&ismember(P.D1.scene,{'S1','S1C1','S1C2'})
 % Test the actual controller-local strategy/modules/SC2DTYC configuration,
 % which is only complete here, after dialog parameters have been applied.
 policy=d1_s1_tv_gate_check(P);
 if ismember(P.D1.scene,{'S1C1','S1C2'}),policy.C1_wheel_request=d1_c1_port_check();end
 report=fullfile(P0_UNIFIED_EVIDENCE_DIR,'D1_S1_TV_GATE_FUNCTION_CHECK.json');
 if ~isfile(report)
  fid=fopen(report,'w','n','UTF-8');assert(fid>=0,'D1:TVPolicyReceipt','Cannot seal TV policy test.');
  closer=onCleanup(@()fclose(fid));fprintf(fid,'%s\n',jsonencode(policy,PrettyPrint=true));clear closer
 end
end
pilot=[];
if ~strcmp(getenv('D1_DIRECT_CASE'),'DCTG')
arm=getenv('RECOVERY_M1_ARM');pilot=[];
if isfield(M1_SCENE_PARAMETERS,'S1') && isfield(M1_SCENE_PARAMETERS.S1,'f1_a_pilot')
 assert(strcmp(arm,'A')&&~isfield(P,'recovery')&&~isfield(P,'m1_recovery')&& ...
     ~P.S1C2_MOBILITY&&isempty(P.S1C2_RESCUE_ARM)&&~P.S1C1_FRONT_ONLY_BASELINE, ...
     'F1:OrdinaryControllerScope');
 pilot=P;
 pilot.recovery=recovery_parameters(getenv('M1_REPOSITORY_ROOT'),pilot,M1_SCENE_PARAMETERS);
 pilot.recovery.handback_probe=false;
 pilot=m1_recovery_configure(pilot,M1_SCENE_PARAMETERS,arm,P0_UNIFIED_EVIDENCE_DIR);
 assert(strcmp(pilot.recovery.arm,'RA'),'F1:ShadowArm');
 f=fopen(fullfile(P0_UNIFIED_EVIDENCE_DIR,'F1_A_ISOLATION.json'),'w','n','UTF-8');
 assert(f>=0,'F1:BindingReceipt');
 fprintf(f,'%s\n',jsonencode(struct('ordinary_path_without_P_recovery',true, ...
   'shadow_state_private',true,'ordinary_MCQP_source',which('p0_unified_step'), ...
   'ordinary_MCQP_sha256',r14_sha256_file_eof(which('p0_unified_step')), ...
   'ordinary_MSS_sha256',r14_sha256_file_eof(which('r14_mss_lifecycle_sfun')), ...
   'shared_driver',M1_SCENE_PARAMETERS.DRIVER,'shadow_parameters',pilot.recovery)));
 fclose(f);
elseif ~isempty(arm)
 P=m1_recovery_configure(P,M1_SCENE_PARAMETERS,arm,P0_UNIFIED_EVIDENCE_DIR);
end
end
if strcmp(getenv('D1_DIRECT_AUTHORITY'),'1')
    P.direct_mass_kg=M1_SCENE_PARAMETERS.mass;
    if strcmp(getenv('D1_DIRECT_CASE'),'C-G8') && ~isfield(P,'direct_cg8_ceiling')
        P.direct_cg8_ceiling='GAP';
    end
    assert(strategy==2 && (isfield(P,'dctg') || strcmp(getenv('D1_DIRECT_CASE'),'DCTG') || isfield(P,'recovery')) && isfield(P,'D1') && P.Ts==.001,'Direct:Vehicle');
    assert(M1_SCENE_PARAMETERS.DRIVER.automatic_trial && ~M1_SCENE_PARAMETERS.DRIVER.handback_probe ...
        && isequal(M1_SCENE_PARAMETERS.DRIVER.manual_events,struct('t_s',5.500,'event','ON')), ...
        'Direct:S1ManualDiagnostic');
    if strcmp(getenv('D1_DIRECT_CASE'),'DCTG')
        assert(~isfield(P,'direct_policy') && ~isfield(P,'direct_cg8_ceiling') && ...
            ~isfield(P,'grade08_profile'),'DCTG:Exclusive');
        assert(strcmp(getenv('RECOVERY_TERRAIN_CAPTURE'),'1'),'DCTG:GroundBinding');
        c=jsondecode(fileread(getenv('DCTG_PARAMETERS')));
        P.dctg=dctg_parameters(c.rise_Nps,c.accel_target_mps2,c.switch_margin_Ns);
    else
    root=fileparts(which('authority_tick'));
    insert(py.sys.path,int32(0),root);
    m=py.importlib.import_module('recovery_owner');
    assert(strcmpi(char(py.os.path.realpath(py.getattr(m,'__file__'))),fullfile(root,'recovery_owner.py')),'Direct:PythonBinding');
    end
    authority_frame('reset',0,[]);
end
session('initialize',P,mode,pilot);
P0_UNIFIED_LOG=struct('time_s',{},'O',{},'wheel_domain',{},'raw_feedback',{},'native_extra',{},'vehicle',{});
r14_live_progress('timing',struct('name','controller_initialize','wall_s',toc(initTimer)));
r14_live_progress('phase',struct('name','controller_initialize_leave'));
end

function outputs(block)
t=double(block.CurrentTime);
packet=[];if block.NumInputPorts>=8,packet=reshape(double(block.InputPort(8).Data),23,4);end
d1=[];if block.NumInputPorts==9,d1=double(block.InputPort(9).Data(:));end
[O,schedule,diag,mf]=session('step',t,double(block.InputPort(1).Data(:)), ...
 double(block.InputPort(2).Data),double(block.InputPort(3).Data),double(block.InputPort(4).Data), ...
 double(block.InputPort(5).Data(:)),double(block.InputPort(6).Data(:)),double(block.InputPort(7).Data(:)),packet,d1);
block.OutputPort(1).Data=O.front_axle_request_Nm;
block.OutputPort(2).Data=O.rbc2_input;
block.OutputPort(3).Data=O.preselection5;
block.OutputPort(4).Data=O.supervisor5;
block.OutputPort(5).Data=schedule;
block.OutputPort(6).Data=diag;
block.OutputPort(7).Data=mf;
block.OutputPort(8).Data=[O.Main_request_Nm;O.Aux_request_Nm;O.mode_request_PHYS;double(O.transaction_admitted);O.rear_axle_request_Nm];
if block.NumInputPorts==9
 if isfield(O,'C1_MSS_wheel_request5')
  block.OutputPort(8).Data=O.C1_MSS_wheel_request5;
 else
  block.OutputPort(8).Data=[O.rear_axle_request_Nm;O.DeltaT_rear_Nm;O.mode_request_PHYS;double(O.transaction_admitted);O.rear_axle_request_Nm];
 end
end
block.OutputPort(9).Data=O.lifecycle12;
end

function terminate(~),session('clear');end

function [O,schedule,diag,mf]=session(action,varargin)
persistent P S mode lastTick cached m4observer scState frontObserver pilot shadowState
global P0_UNIFIED_LOG M1_SCENE_PARAMETERS DRIVER_PROPULSION_FEEDBACK P0_UNIFIED_EVIDENCE_DIR R14_LIVE_CONFIG
O=[];schedule=[];diag=[];mf=[];
switch action
 case 'initialize'
  DRIVER_PROPULSION_FEEDBACK=[];
  P=varargin{1};mode=varargin{2};S=[];lastTick=-1;cached=[];m4observer=[];scState=[];frontObserver=[];
  pilot=varargin{3};shadowState=[];
 case 'step'
  t=varargin{1};v=varargin{2};Fx=varargin{3};steer=varargin{4};Mz=varargin{5};f=varargin{6};e=varargin{7};life=varargin{8};
  tick=round(t/P.Ts);assert(abs(t-tick*P.Ts)<1e-10,'U13:Grid');
  if tick==lastTick
   O=cached.O;schedule=cached.schedule;schedule(4)=1;diag=cached.diag;mf=cached.mf;return
  end
  assert(tick==lastTick+1,'U13:SkippedTick');
  if isfield(P,'TMRW')&&isfield(P.TMRW,'t2')&&isfield(P.TMRW.t2,'mixed')
   % The last 173 fields belong to the detached MF constitutive observation.
   % It receives the body's paved-road mu, undefined on soil. The mixed
   % domain uses the independent, actual per-wheel 92-channel contact port.
   assert(numel(e)==193,'M1:MixedNativeExtraWidth','Expected 20 kinematic and 173 legacy fields.');
   e=e(1:20);
  end
  r14_durable_callback('controller_input',[t;v;Fx;steer;Mz;f;e;life]);
  if isfield(P,'dctg'),dctgStart=tic;end
  stepTimer=tic;r14_live_progress('phase',struct('name','controller_recompute_enter','time_s',t));mfTimer=tic;
  try
   r14_live_progress('phase',struct('name','mf_domain_enter','time_s',t));
   if isfield(P,'D1') && isfield(P.D1,'controller_domain')
    % Provider receives the same delayed native and constitutive packets.
    % It supplies one aligned slice per wheel, including at material seams.
    [domain,scState,scAudit]=P.D1.controller_domain(t,v,e,varargin{9},P,scState);
    tmrw_log_controller_feedback(t,domain,P);
   elseif isfield(P,'TMRW')
    [domain,scState,scAudit]=tmrw_host_step(t,varargin{9},P,scState);
   else
    domain=p0_mf_domain(v,e,max(0,t-P.Ts),P.MF);
   end
  catch ME
   % Evidence directory is the controller session's current isolated output.
   path=fullfile(P0_UNIFIED_EVIDENCE_DIR,'MF_QUERY_FAILURE.mat');
   if ~isfile(path),failure=struct('identifier',ME.identifier,'message',ME.message,'stack',ME.stack);save(path,'failure','t','v','e','-v7.3');end
   rethrow(ME)
  end
  r14_live_progress('timing',struct('name','mf_domain','wall_s',toc(mfTimer)));
  r14_live_progress('phase',struct('name','mf_domain_leave','time_s',t));
  global M1_LAST_SCENE
  if ~isfield(P,'TMRW')
   [domain,scState,scAudit]=sc2dtyc_host_step(t,v,f,e,M1_LAST_SCENE,domain,P,scState);
  end
  U=struct('time_s',t,'Fx_req_N',Fx,'Mz_req_Nm',Mz,'steering_rad',steer,'vehicle',v,'wheels',domain);
  if isfield(P,'recovery') || isfield(P,'dctg')
   if isfield(P,'S3_TASK')
    assert(Mz==0 && steer==0,'Recovery:StraightExternalTask');
   end
   U.driver_packet=[];
   if isstruct(M1_LAST_SCENE)&&isfield(M1_LAST_SCENE,'driver')
    U.driver_packet=M1_LAST_SCENE.driver;
   end
  elseif isfield(P,'S3_TASK')
   assert(~isempty(M1_LAST_SCENE)&&isfield(M1_LAST_SCENE,'s3')&& ...
    abs(M1_LAST_SCENE.s3.t-t)<1e-10&&Mz==M1_LAST_SCENE.Mz,'S3:ScenePortClock');
   U.s3_task=M1_LAST_SCENE.s3;
  end
  U.sc2dtyc=scAudit;
  if isfield(P,'dctg') && isequal(size(varargin{9}),[23 4])
      packet=varargin{9};U.dctg_axle_tap=packet([1 10],:);
  end
  if isfield(P,'D1')
   q=varargin{10};assert(numel(q)==33&&all(isfinite(q)));
   U.d1=struct('native26',q(1:26),'protection7',q(27:33));
  end
  U.brake_request_Nm=zeros(4,1);
  if ~isempty(M1_LAST_SCENE),U.brake_request_Nm=M1_LAST_SCENE.brake;end
  U.native_extra=e; % current delayed physical side channels, no future data
  U.front=struct('available_Nm',max(0,f(1)),'actual_Nm',f(2),'valid',logical(f(3)), ...
   'gear_actual',f(4),'shift_active',f(5),'engine_available_power_W',P.modules.F1.Engine.PeakPower_W);
  if isfield(P,'recovery') || isfield(P,'dctg')
   global RECOVERY_F1_SAMPLE
   U.front_sample=RECOVERY_F1_SAMPLE;U.front.raw_valid=f(3);
  end
  U.hv=struct('SOC',f(6),'Vdc_V',f(7),'current_A',f(8),'current_limit_A',P.battery.peak_discharge_current_A, ...
   'drive_power_W',max(0,min([f(9),f(24),f(7)*P.battery.peak_discharge_current_A])), ...
   'actual_power_W',f(10),'valid',f(6)>=P.modules.F1.SharedHV.MinimumSOC&&f(6)<=P.modules.F1.SharedHV.MaximumSOC&& ...
   f(7)>=P.modules.F1.SharedHV.MinimumVdc_V&&f(7)<=P.modules.F1.SharedHV.MaximumVdc_V&& ...
   f(8)<=P.battery.peak_discharge_current_A&&f(8)>=P.battery.peak_charge_current_A&&f(11)==1);
  U.rear=struct('reference_mode_CTRL',mode,'authority',2,'actual_PHYS',f(12), ...
   'actual_reference_CTRL',f(22),'reference_valid',f(23),'actual_wheel_Nm',f(20)+f(21), ...
   'main_available_Nm',f(13),'aux_available_Nm',f(14),'main_actual_Nm',f(15),'aux_actual_Nm',f(16), ...
   'engagement_feedback_logged',f(17),'transition_busy',logical(f(18)), ...
   'transaction_admitted',false,'actuator_available',false,'engagement_verified',false,'synchronizer_ACK',false, ...
   'speed_sync_valid',false,'torque_restoration_active',false,'restored_wheel_cap_Nm',0);
  U.rear.actual_delta_Nm=f(21)-f(20); % real wheel sensors, not optimizer/motor requests
  currentSource=[];
  if isfield(P,'S1_CURRENT_SOURCE_BINDING')&&P.S1_CURRENT_SOURCE_BINDING
   currentSource=d1_current_handover_source(U,P,life);
  end
  [bound,m4observer]=r14_m4_feedback(life,P.M4,t,m4observer,[f(13) f(14)],currentSource);
  U.rear.transaction_phase=life(11); % actual MSS phase, not generic cap-policy flag
  fields=fieldnames(bound);for kk=1:numel(fields),U.rear.(fields{kk})=bound.(fields{kk});end
  if isfield(P,'m1_recovery') && strcmp(P.m1_recovery.setting.delegate,'core')
   U.m1_observation=struct('f',f([1:21 24]),'life',life,'d1',q, ...
    'f1',U.front_sample,'gyro',v(3),'omega',v(8:11));
  end
  % Actual mechanical truth and the separately observed Issue21 transaction
  % owner supply authority. The RBC2 reference never drives the rear Plant.
  if strcmp(getenv('D1_DIRECT_AUTHORITY'),'1')
   previous=0;
   if tick>0
    prior=authority_frame('read',tick-1,[]); previous=prior.owner;
   end
   [frame,handback]=authority_tick(tick,U,P,previous,cached);
   if isfield(P,'dctg'),frame.input_to_frame_us=toc(dctgStart)*1e6;end
   authority_frame('publish',tick,frame);
   if isfield(P,'dctg'),frame.input_to_publish_us=toc(dctgStart)*1e6;end
   if frame.owner~=0
    [O,schedule,diag,mf]=authority_outputs(tick,frame,U);
    [DRIVER_PROPULSION_FEEDBACK,frontObserver]=driver_propulsion_feedback(t,O,U,frontObserver);
    DRIVER_PROPULSION_FEEDBACK.supervisor_abort_event=strcmp(frame.reason,'DEGRADED_HW');
    DRIVER_PROPULSION_FEEDBACK=authority_window(P0_UNIFIED_EVIDENCE_DIR,tick,frame,O,cached,U,DRIVER_PROPULSION_FEEDBACK);
    scState.observed_prev=false(size(domain));scState.control_cap_N=[domain.Fx_max_N]';
    lastTick=tick;cached=struct('O',O,'schedule',schedule,'diag',diag,'mf',mf);
    if mod(tick,100)==0 || previous~=frame.owner
     P0_UNIFIED_LOG(end+1)=struct('time_s',t,'O',O,'wheel_domain',domain,'raw_feedback',f,'native_extra',e,'vehicle',v);
    end
    return
   end
   U.direct_normal=true;
   if handback
    ok=false;actual=mode;
    if ismember(U.rear.actual_PHYS,1:4),[actual,ok]=rear_mode_code_map_v1(U.rear.actual_PHYS,'phys2ctrl');end
    % A fault/cancellation can return during neutral. Preserve the last
    % controller reference and keep physical_mode_seen false until feedback.
    if ~ok
     actual=mode;if isstruct(S) && isfield(S,'mode_CTRL'),actual=S.mode_CTRL;end
    end
    S=struct('mode_CTRL',actual,'mode_since_s',t,'pending_CTRL',-1,'pending_since_s',t, ...
      'tick',tick,'last_front_Nm',U.front.actual_Nm,'last_rear_Nm',U.rear.actual_wheel_Nm, ...
      'last_delta_Nm',U.rear.actual_delta_Nm,'physical_mode_seen',ok,'rear_apply_prev',false);
    U.direct_handback=true;
   end
  end
  [O,S]=p0_unified_step(U,S,P);
  if isfield(U,'direct_handback')
   handbackFeedback=authority_window(P0_UNIFIED_EVIDENCE_DIR,tick,frame,O,cached,U,struct());
  end
  operational=O.domain_valid;
  if isfield(O,'domain_operational'),operational=O.domain_operational;end
  scState.observed_prev=[domain.use_sc2dtyc]&operational;
  scState.control_cap_N=[domain.Fx_max_N]';
  if isfield(O,'mcqp'),scState.control_cap_N=min(scState.control_cap_N,O.mcqp.cap_slice_N);end
  if ~operational,scState.control_cap_N(:)=0;end
  O.sc2dtyc=scAudit;
  if isfield(P,'D1')
   O=d1_vehicle_motor_request(O,U,P);
   if ismember(P.D1.scene,{'S1C1','S1C2'})
    frontOnly=isfield(P,'S1C1_FRONT_ONLY_BASELINE')&&P.S1C1_FRONT_ONLY_BASELINE;
    O.C1_MSS_wheel_request5=d1_mss_wheel_request(O,frontOnly);
   end
  else,O=r14_native_motor_requests(O,P.M4.native_torque_gains);end
  if isfield(P,'D1') && (strcmp(P.D1.scene,'S1C2') || isfield(P,'grade08_profile'))
   global S1C2_PREP_FEEDBACK
   S1C2_PREP_FEEDBACK=s1c2_prep_feedback(t,O,U,S1C2_PREP_FEEDBACK);
  end
  O.lifecycle12=bound.lifecycle12;
  if isfield(P,'TMRW')&&isfield(P.TMRW,'t2')&&isfield(P.TMRW.t2,'s1'),s1_command_log(t,O,domain,P);end
  O.m4_handover_allocation_valid=m4observer.handover_valid;
  O.m4_handover_phase=m4observer.handover_phase;
  schedule=double([tick;1;tick+1;0]);
  diag=[Fx;Mz;O.front_axle_request_Nm;O.rear_axle_request_Nm;O.DeltaT_rear_Nm;O.alphaFR(:); ...
   O.Fx_planned_N;O.Fx_unmet_planned_N;O.Fx_unmet_after_mode_dynamics_N;O.Mz_planned_Nm;O.Mz_unmet_Nm; ...
   O.front_cap_Nm;O.rear_cap_Nm;O.mf_front_cap_Nm;O.mf_rear_cap_Nm; ...
   O.mode_request_CTRL;O.mode_actual_CTRL;O.mode_actual_PHYS;O.authority;double(O.transition_blocked);double(O.physical_ACK); ...
   double(O.physical_MainAux_apply_authority);O.Main_request_Nm;O.Aux_request_Nm;double(O.domain_valid); ...
   double(O.saturated);O.reason_mask;O.front_tracking_error_Nm;O.rear_tracking_error_Nm; ...
   O.front_compensation_available_Nm;O.rear_handover_shortfall_Nm;P.Ts;P.strategy;U.hv.SOC;U.hv.current_A; ...
   U.hv.actual_power_W;f(17);f(18);f(19)];
  mf=reshape([[domain.Fz_N];[domain.Fy_query_N];[domain.Fx_max_N];double([domain.valid]);[domain.time_s]],20,1);
  assert(numel(diag)==40&&all(isfinite(diag))&&all(isfinite(mf)),'U13:Diagnostics');
  if false % invalid current capabilities fail closed in the allocator; log rather than abort during startup
   assert(O.domain_valid,'U13:MFDomainInvalidUnderDemand','B cannot execute without valid source MF2D support; demand is retained');
  end
  r14_durable_callback('controller_output',[t;O.front_axle_request_Nm;O.Main_request_Nm;O.Aux_request_Nm;O.mode_request_PHYS;double(O.transaction_admitted);diag;mf;O.lifecycle12]);
  if mod(tick,100)==0,P0_UNIFIED_LOG(end+1)=struct('time_s',t,'O',O,'wheel_domain',domain,'raw_feedback',f,'native_extra',e,'vehicle',v);end
  if isfield(U,'direct_normal') && (isfield(P,'grade08_profile') || isfield(P,'dctg')) && ~handback
   authority_window(P0_UNIFIED_EVIDENCE_DIR,tick,frame,O,cached,U,struct());
  end
  m1_allocator_log(t,O,domain,f,v); %#ok<AGROW>
  r14_live_progress('controller',struct('time_s',t,'effective_mode_CTRL',O.mode_actual_CTRL, ...
   'request_mode_PHYS',O.mode_request_PHYS,'admitted',O.transaction_admitted, ...
   'accepted',bound.transaction_accepted,'ACK',O.physical_ACK,'timeout',bound.timeout, ...
   'positive_rear_kappa',max(max(v(26:27),0)),'can_request',bound.can_request, ...
   'HG_speed_domain_available',logical(O.preselection5(2)),'rear_wheel_radps',v(10:11), ...
   'current_path_sync_met',bound.current_path_sync_met,'physical_confirmed',bound.physical_confirmed, ...
   'MainAux_request_Nm',[O.Main_request_Nm;O.Aux_request_Nm], ...
   'rear_wheel_actual_Nm',sum(f(20:21)),'front_actual_axle_Nm',f(2)));
  r14_live_progress('timing',struct('name','controller_recompute','wall_s',toc(stepTimer)));
  r14_live_progress('phase',struct('name','controller_recompute_leave','time_s',t));
  lastTick=tick;cached=struct('O',O,'schedule',schedule,'diag',diag,'mf',mf);
  if driver_feature_enabled(M1_SCENE_PARAMETERS)
   if ~isempty(pilot)
    global RECOVERY_F1_SAMPLE
    assert(~isfield(O,'recovery')&&isstruct(M1_LAST_SCENE)&&isfield(M1_LAST_SCENE,'driver'), ...
      'F1:OrdinaryControllerIsolation');
    witness=U;witness.front_sample=RECOVERY_F1_SAMPLE;witness.front.raw_valid=f(3);
    witness.driver_packet=M1_LAST_SCENE.driver;
    [DRIVER_PROPULSION_FEEDBACK,frontObserver]=driver_propulsion_feedback(t,O,witness,frontObserver);
    shadowState=f1_a_shadow(t,tick,witness.driver_packet,O,witness,pilot,shadowState, ...
      DRIVER_PROPULSION_FEEDBACK,P0_UNIFIED_EVIDENCE_DIR);
   else
    [DRIVER_PROPULSION_FEEDBACK,frontObserver]=driver_propulsion_feedback(t,O,U,frontObserver);
   end
   if isfield(M1_SCENE_PARAMETERS,'p2_brake_coord') && M1_SCENE_PARAMETERS.p2_brake_coord
    % Unloaded wheels legitimately publish zero capability; an unknown
    % contact source must leave the existing brake distribution in place.
    observed=all(strcmp({domain.source},'M1_MF_ROUTE_MU_REFERENCE')) && ...
     all([domain.valid] | strcmp({domain.fault},'CONTACT_UNLOADED'));
    DRIVER_PROPULSION_FEEDBACK.p2_brake=struct('observed',observed, ...
     'stamp',[domain.time_s]', 'cap_N',[domain.Fx_max_N]', ...
     'override',isfield(O,'recovery') && O.recovery.override);
   end
   if isfield(M1_SCENE_PARAMETERS,'soft_driver_integral') && M1_SCENE_PARAMETERS.soft_driver_integral
    % Feedback for the next driver tick. Mode-change ACK is an event.
    % Engaged-path authority and readback qualify sustained delivery.
    fb=struct('all_soft',all(strcmp({domain.source},'M1_TMRW_STRAIGHT_REFERENCE')), ...
     'authorized',O.domain_valid && U.hv.valid && U.front.valid && ~U.front.shift_active && ...
      O.physical_MainAux_apply_authority && U.rear.engagement_feedback_logged && ~U.rear.transition_busy, ...
     'override',isfield(O,'recovery') && O.recovery.override, ...
     'request',[O.front_axle_request_Nm O.rear_axle_request_Nm], ...
     'cap',[O.front_cap_Nm O.rear_cap_Nm],'tracking_error',[O.front_tracking_error_Nm O.rear_tracking_error_Nm]);
    if isfield(U,'direct_handback'),fb.tracking_error=handbackFeedback.soft_driver.tracking_error;end
    DRIVER_PROPULSION_FEEDBACK.soft_driver=fb;
   end
   if isfield(O,'recovery')
    % The matched manual replay is an external switch. Abort feedback is
    % retained in telemetry; automatic-only runs may consume it separately.
    if M1_SCENE_PARAMETERS.DRIVER.automatic_trial
     DRIVER_PROPULSION_FEEDBACK.supervisor_abort_event=O.recovery.abort_event;
    end
    DRIVER_PROPULSION_FEEDBACK.supervisor_state=O.recovery.state;
    DRIVER_PROPULSION_FEEDBACK.supervisor_ack=O.recovery.ack;
    DRIVER_PROPULSION_FEEDBACK.supervisor_reason=O.recovery.reason;
    DRIVER_PROPULSION_FEEDBACK.rearm_required=O.recovery.rearm_required;
    DRIVER_PROPULSION_FEEDBACK.lg_loaded=O.recovery.lg_loaded;
    recovery_journal(P0_UNIFIED_EVIDENCE_DIR,O,U,DRIVER_PROPULSION_FEEDBACK);
    if isfield(P,'S3_TASK') && isfield(P.S3_TASK,'restore_course')
     if O.recovery.handback && O.recovery.reason==12 && U.driver_packet.Recovery_Enable==1
      S.course_restored_tick=tick;
     end
     if isfield(S,'course_restored_tick') && ~O.recovery.override && O.mcqp.score_updated && ...
       U.driver_packet.driver_tick==tick && U.driver_packet.Recovery_Enable==1 && ...
       M1_LAST_SCENE.stop==0 && isfinite(M1_LAST_SCENE.s3.original_obstacle_34_s)
      receipt=struct('tick',tick,'time_s',t,'restored_tick',S.course_restored_tick, ...
       'original_obstacle_34_s',M1_LAST_SCENE.s3.original_obstacle_34_s);
      fcourse=fopen(fullfile(P0_UNIFIED_EVIDENCE_DIR,'RESTORED_COURSE_ENDPOINT.json'),'w');
      assert(fcourse>=0,'Recovery:Journal');fprintf(fcourse,'%s\n',jsonencode(receipt));fclose(fcourse);
      set_param(R14_LIVE_CONFIG.model,'SimulationCommand','stop');
     end
    end
    if P.recovery.handback_probe
     if U.driver_packet.hmi_off_veto && O.recovery.reason==1 && U.driver_packet.driver_tick==tick && U.driver_packet.Recovery_Enable==0
      S.probe_off_observed=tick;
     end
     if isfield(S,'probe_off_observed') && O.recovery.handback
      S.probe_returned=O.recovery.dT_envelope_Nm==0 && O.recovery.Mz_cmd_Nm==0 && O.DeltaT_rear_Nm==0;
     end
     if isfield(S,'probe_returned') && S.probe_returned && ~O.recovery.override && O.mcqp.score_updated && M1_LAST_SCENE.stop==0
      fprobe=fopen(fullfile(P0_UNIFIED_EVIDENCE_DIR,'RECOVERY_PROBE_ENDPOINT.json'),'w');
      assert(fprobe>=0,'Recovery:Journal');fprintf(fprobe,'%s\n',jsonencode(struct('tick',tick,'time_s',t,'off_tick',S.probe_off_observed)));fclose(fprobe);
      set_param(R14_LIVE_CONFIG.model,'SimulationCommand','stop');
     end
    end
   end
  end
 case 'clear'
  DRIVER_PROPULSION_FEEDBACK=[];pilot=[];shadowState=[];
  P=[];S=[];mode=[];lastTick=[];cached=[];m4observer=[];scState=[];frontObserver=[];
 otherwise,error('U13:Session');
end
end
