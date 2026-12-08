function V=d1_parameter_bundle(candidate)
% Isolated, explicitly assumed motor/ratings/protection bundle; no model edit.
arguments,candidate (1,1) string {mustBeMember(candidate,["D1","C_G1"])}="D1";end
root=fileparts(fileparts(mfilename('fullpath')));repo=fileparts(fileparts(fileparts(root)));
addpath(fullfile(repo,'research/dctvds_v2_upgrade/V2_SIMSCAPE_MIGRATION'));
if candidate=="D1"
 addpath(fullfile(root,'pr61_selected','V2_D_SIMSCAPE_PARAMETERS'),'-begin');
 V=dctvds_v2d_parameters("D1");
else
 V=dctvds_v2_parameters("C");
 V.main.peak_kW=50;V.aux.peak_kW=30; % Explicit registered C-G1 design values.
 V.main.rating_30s_Nm=.8*V.main.peak_Nm;V.aux.rating_30s_Nm=.8*V.aux.peak_Nm;
 V.main.cont_Nm=.5*V.main.peak_Nm;V.aux.cont_Nm=.5*V.aux.peak_Nm;
 V.main.cont_kW=.67*V.main.peak_kW;V.aux.cont_kW=.67*V.aux.peak_kW;
 V.sync_capacity_Nm=[1000 1000];
end
assert(abs(V.g-4)<1e-12&&abs(V.l-99/31)<1e-12&&abs(V.k_main-3.6)<1e-12&&abs(V.k_aux-3.96)<1e-12, 'D1:FixedG1Gears', 'D1:FixedG1Gears check failed.');
assert(all(V.sync_capacity_Nm==1000), 'D1:DoNotUpgradeSynchronizerClass', 'D1:DoNotUpgradeSynchronizerClass check failed.');
V.teeth=struct('common',[26 104],'common_module_mm',3.5,'branch',[31 99], ...
 'branch_module_mm',3.5,'main_ZsZpZrN',[20 26 72 4],'aux_ZsZpZrN',[25 37 99 4],'centre_mm',227.5);
V.Kd=V.k_aux*V.g;V.native_gains=struct('HG',V.g,'LG',(1+V.k_main)*V.g,'TC_Main',V.g,'TC_Aux',V.g);
V.rating=struct('status','EXTERNAL_DESIGN_ASSUMPTION_NOT_THERMAL_MODEL', ...
 'torque_30s_factor',.8,'continuous_torque_factor',.5,'continuous_power_factor',.67, ...
 'stall_derate',.8,'stall_threshold_radps',10,'rating_30s_duration_s',30, ...
 'rear_drive_budget_peak_30s_cont_W',[110000 110000 45000]);
V.protection=struct('g',V.g,'l',V.l,'km',V.k_main,'ka',V.k_aux,'etaSP',.96,'etaRP',.98, ...
 'Ause',800,'Buse',800,'shaftActualLimit',1150,'ShaftStatic',1120.0, ...
 'LGPositiveTmMax',121.7897802488748,'motorOmegaMax',[1000 1000],'etaElectrical',.92, ...
 'transient_bound_proven',false,'available_tolerance_is_not_tracking_bound',true);
% Initial test request reserves are recorded separately from actual hard gates.
% They are engineering choices, not a proved tracking/overshoot guarantee.
V.request_policy=struct('rating_fraction',.98,'sync_request_limit_Nm',780, ...
 'shaft_request_limit_Nm',1100,'LG_magnitude_request_limit_Nm',.98*121.7897802488748, ...
 'robust_locked_reaction',true,'growth_rate_Nmps',[300 200], ...
 'source_voltage_domain_V',[330 450],'Ts_s',.001,'s30_clock_policy','FIRST_NONZERO_REQUEST_NO_RESET');
V.request_protection=V.protection;
V.request_protection.Ause=V.request_policy.sync_request_limit_Nm;
V.request_protection.Buse=V.request_policy.sync_request_limit_Nm;
V.request_protection.ShaftStatic=V.request_policy.shaft_request_limit_Nm;
V.request_protection.LGPositiveTmMax=V.request_policy.LG_magnitude_request_limit_Nm;
V.request_protection.robustLockedReaction=V.request_policy.robust_locked_reaction;
V.imported_design_policy=V.policy;
V.policy.Tm_rate_up_Nmps=V.request_policy.growth_rate_Nmps(1);
V.policy.Ta_rate_up_Nmps=V.request_policy.growth_rate_Nmps(2);
V.policy.DTR_rate_Nmps=V.Kd*V.policy.Ta_rate_up_Nmps;
V.controller=dctvds_v2_controller_configs(V);
% Continue the explicitly recorded C-G1 geometric-similarity law, instead of
% silently switching to PR61's linear rotor-inertia estimate. Native testing
% and any later sensitivity must label this assumption.
V.assumed_rotor_J_kgm2=[.0027*(V.main.peak_Nm/220)^(5/3),.0027*(V.aux.peak_Nm/80)^(5/3)];
V.rotor_inertia_assumption='C_G1_CONTINUED_GEOMETRIC_J_PROPORTIONAL_T_TO_5_OVER_3_NOT_MEASURED';
V.admission=struct('raw_syncA_demand_ideal_Nm',V.k_main*V.main.peak_Nm+V.k_aux*V.aux.peak_Nm, ...
 'raw_syncA_admission_margin',800/(V.k_main*V.main.peak_Nm+V.k_aux*V.aux.peak_Nm), ...
 'guarded_native_admission',false,'READY_FOR_VEHICLE_INTEGRATION',false);
V.candidate_scope=candidate;V.motor_hardware_identified=false;
end
