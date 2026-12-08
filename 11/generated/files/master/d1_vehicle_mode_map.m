function M=d1_vehicle_mode_map(mode,U,P)
% Source-bound D1 prediction in u=[TF,TR,deltaTR], same rows as final guard.
V=P.D1.V;phys=rear_mode_code_map_v1(mode,'ctrl2phys');
z=d1_live_rear_request(V,[0;0;phys;0;0],U.d1.native26,U.vehicle(10:11),U.d1.protection7,P.D1.grade);
E=z.capability_rows;
if ~isfield(E,'A'),E=struct('A',[0 1 0;0 -1 0;0 0 1;0 0 -1],'b',zeros(4,1),'valid',false);end
M=struct('tv',mode==2,'TR_max',0,'dT_max',0,'D1_rows',E, ...
 'source_kinematic_valid',false,'continuation_feasible',false, ...
 'continuation_horizon_s',0,'forecast_main_radps',0);
if ~z.valid,return,end
w=z.source_context.omega;
M.motor_target_radps=w;M.forecast_main_radps=abs(w(1));
M.source_kinematic_valid=all(abs(w)<=V.protection.motorOmegaMax(:));
M.continuation_feasible=M.source_kinematic_valid;
a=E.A(:,2);b=E.b;sel=a>1e-12;
if any(sel),M.TR_max=max(0,min(b(sel)./a(sel)));end
% Coupled rows, not this loose scalar, constrain TV in every QP.
if mode==2,M.dT_max=2*V.request_protection.ShaftStatic;end
if mode==0
 global R14_MSS_PARAMS
 p=R14_MSS_PARAMS;
 h=abs(U.rear.main_actual_Nm)/p.unload_rate_main_Nmps+p.neutral_timeout_s+ ...
 p.sync_timeout_s+p.engage_timeout_s+P.minimum_dwell_s+P.persistence_s;
 forecast=abs(w(1))+(1+V.k_main)*V.g*max(0,U.vehicle(32))/P.radius_m*h;
 M.continuation_horizon_s=h;M.forecast_main_radps=forecast;
 M.continuation_feasible=M.continuation_feasible&&forecast<=V.main.max_valid_speed_radps;
end
if ~M.source_kinematic_valid,M.TR_max=0;M.dT_max=0;end
end
