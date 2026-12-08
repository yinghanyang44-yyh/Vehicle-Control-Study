function profile=d1_vehicle_transition_profile(source,target,U,P)
% No V1 measured transition time is credited to D1.
global R14_MSS_PARAMS
p=R14_MSS_PARAMS;[route,ok]=m1_mode_route(source,target,true(5,1));assert(ok);
duration=0;
for k=2:numel(route)
 sync=max(p.sync_timeout_s,p.tc_sync_timeout_s);
 duration=duration+abs(U.rear.main_actual_Nm)/p.unload_rate_main_Nmps+ ...
 p.neutral_timeout_s+sync+p.engage_timeout_s+p.restore_authority_wait_s;
end
if numel(route)>2,duration=duration+P.minimum_dwell_s+P.persistence_s;end
profile=struct('duration_s',duration,'mean_rear_Nm',0,'route_CTRL',route, ...
 'basis','D1_CURRENT_MSS_CONSERVATIVE_BOUNDS_NOT_MEASURED_DURATION');
end
