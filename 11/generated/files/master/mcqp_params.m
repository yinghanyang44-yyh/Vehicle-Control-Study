function P = mcqp_params()
%MCQP_PARAMETERS Mode-Conditioned Capability-Aware (H)QP allocator parameters.
% Every physical value cites its project source. Weights are design choices of
% this prototype and are labelled as such. Units SI; torques are axle-total
% wheel-plane N*m (same convention as R13 p0_unified_step).
P = struct;
P.id = "MCQP-CLAUDE-V1-20261103";
P.Ts = 0.01;            % allocator period [s]; capability refresh is 10 ms (offroad handoff sec.4); executors keep 1 ms

% ---- vehicle (actual A38/A41 native plant model workspace VEH, read-only load) ----
P.veh.m = 1921; P.veh.a = 1.29796; P.veh.b = 1.59204; P.veh.L = 2.89;
P.veh.h = 0.62; P.veh.track = 1.636; P.veh.g = 9.81;
P.R = 0.309384029954;   % R13 CASE_CONTRACT radius_m (actual native kinematic radius)

% ---- front axle F1 (integration/r14_execution/dependencies/f1_front_powertrain_parameters.m) ----
P.front.peak_drive_Nm = 1800;           % FrontAxle.PeakDriveTorque_Nm
P.front.open_differential = true;       % front is NOT left/right independent: Fx_FL = Fx_FR

% ---- rear DC-TVDS (CTRL coding LG=0 HG=1 TV=2 TC=3; rear_mode_code_map_v1) ----
% actuator torque-capability map: p2_rear_usable_capability_v1 (R13 accepted path)
% Main/Aux request map: RBC2 init_rear_dctvds_5mode_vehicle_executor_v1 K-values as used by p0_unified_step
P.rear.K_LG = (99/44)*((25+35)/25); P.rear.K_HG = 99/44; P.rear.K_TC = 99/44;
P.rear.K_MAIN = 6.0; P.rear.K_TV = 2.8;
P.rear.cap_ratio_p2 = 80/35;            % p2_rear_usable_capability_v1 ratio (GAP-1: differs from K_HG=99/44)
P.rear.main_limit_HG_TV = 525; P.rear.main_limit_LG = 220; P.rear.LG_mult = 1+1.4; P.rear.half_limit_TC = 262.5;
P.rear.deltaT_cap_Nm = 140;             % TV controller cap (init_rear_tv_cornering_yaw_assist_v1), = 0.5*280 RBC2 envelope
P.rear.deltaT_rate_Nmps = 720;          % TV deltaT rate limit (same source)
P.rear.lg_w_max = 220; P.rear.hg_w_min = 20; P.rear.sym_w_max = 500; P.rear.tv_w_max = 500; P.rear.tc_w_max = 500; % RBC2 [rad/s]
P.rear.verified = logical([0 1 0 1]);   % LG HG TV TC: native M4 evidence exists only for HG and TC (SOT v22.3 R14_HG_TO_TC)
P.rear.allow_unverified = true;         % replay switch: LG/TV usable as CANDIDATE (labelled) -- never a PASS claim
P.rear.transaction_s = 0.555;           % A41 native HG->TC ENGAGE->ACK 2.243-2.798 s (A41_DEFAULT_NATIVE_RESULT.md); other pairs: GAP-4
P.rear.minimum_dwell_s = 0.40; P.rear.persistence_s = 0.10;   % p4_parameters_v1
P.rear.cap_during_transaction_Nm = 0;   % conservative: no rear wheel torque credited until ACK (A41 restoration cap is Plant-owned)

% ---- shared HV / power (f1 SharedHV.DrivePowerCap_W, Engine.PeakPower_W) ----
P.power.hv_drive_W = 310e3; P.power.engine_W = 120e3;

% ---- R13 baseline (p2_capability_allocator_parameters_v1, LG/TC init files) ----
P.r13.alpha_R0 = 1.28/(1.28+1.57); P.r13.alpha_F0 = 1-P.r13.alpha_R0;
P.r13.kappa_soft = 0.10; P.r13.kappa_hard = 0.20; P.r13.min_slip_scale = 0.20;
P.r13.LG_u0 = 1.2; P.r13.kappa_ref_LG = 0.10; P.r13.kappa_ref_TC = 0.16;

% ---- capability adapter (CAPABILITY_ADAPTER.md) ----
P.cap.mu_prior_lo = 0.50;  P.cap.xi_prior_hi = 1.0;   % fail-closed prior when input invalid
P.cap.p_dominant = 0.90;   % terrain probability where the dominant hypothesis is fully trusted
P.cap.Rc_p_ref = 0.50;     % soft resistance credited fully at p_soft>=0.5
P.cap.release_rate = 4000; % [N/s] per wheel capability increase limit (drop-fast/release-slow, SOT 7.3)

% ---- QP normalisation and FIXED weights (design choice, arm B) ----
P.qp.Fn = 1000; P.qp.Mn = 200; P.qp.Tn = 100;
P.qp.wF = 1.0; P.qp.wM = 1.0; P.qp.wU = 0.05; P.qp.wD = 0.02; P.qp.reg = 1e-6;
P.qp.switch_cost = 0.05; P.qp.switch_hyst = 0.02; P.qp.unverified_cost = 0.0;
P.qp.switch_horizon_s = 1.0;   % benefit horizon over which a transaction's rear-torque loss is amortised (design)

% ---- dynamic weight laws (arm C/D) ----
P.dyn.kM = 4.0;  P.dyn.kF_soft = 1.0; P.dyn.kF_yaw = 0.5;
P.dyn.eta0 = 0.70; P.dyn.kU = 10.0; P.dyn.kConf = 3.0;
P.dyn.kD_rate = 0.5; P.dyn.wD_min = 0.2; P.dyn.wD_max = 3.0;
P.dyn.lat_util0 = 0.60; P.dyn.lat_util_span = 0.30;

% ---- hierarchical QP (arm D) ----
P.hqp.yaw_tol_min = 0.01; P.hqp.yaw_tol_span = 0.5;  % yaw band as fraction of current yaw authority; relaxed ~(1-s_yaw)^2
P.hqp.fx_tol = 0.02;                                 % normalized (x Fn) traction band at level 3
P.hqp.prox = 1e-3;                                   % proximal weight (x 1/Tn^2) at levels 1-2

% ---- solver ----
P.solver.algorithm = 'active-set';    % warm-startable; 'interior-point-convex' benchmarked
P.solver.tol = 1e-9; P.solver.max_iter = 200;
end
