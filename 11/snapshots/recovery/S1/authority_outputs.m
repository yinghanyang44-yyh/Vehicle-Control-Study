function [O,schedule,diag,mf]=authority_outputs(k,frame,U)
r=U.rear;
[mode,known]=rear_mode_code_map_v1(r.actual_PHYS,'phys2ctrl');
if ~known,mode=-1;end
% Ports 2--4 are the legacy reference path. It has no D1 drive authority.
O.rbc2_input=[0;max(mode,0);0;0;U.vehicle(10:11);1];
O.preselection5=zeros(5,1);
O.supervisor5=[mode;mode;-1;0;0];
O.physical_MainAux_apply_authority=r.physical_confirmed && r.ready_to_apply && ~r.transition_busy;
O.physical_ACK=r.synchronizer_ACK;
% Scalar F1 load intent is a wheel-plane equivalent for driver observation.
% The source actuators receive the separate frame before response dynamics.
O.front_axle_request_Nm=frame.wheel(1);
O.Main_request_Nm=frame.shaft(3); O.Aux_request_Nm=frame.shaft(4);
O.mode_request_PHYS=frame.mode; O.transaction_admitted=logical(frame.admit);
O.rear_axle_request_Nm=frame.wheel(2); O.DeltaT_rear_Nm=frame.wheel(3);
O.C1_MSS_wheel_request5=[frame.wheel(2:3);frame.mode;frame.admit;frame.wheel(2)];
O.lifecycle12=r.lifecycle12; O.direct=frame;
schedule=[k;1;k+1;0];
% D1 physical channels remain available; QP-only estimates have no sample.
diag=nan(40,1); diag([1 2 3 4 5 18 19 22 23 24 25])=[U.Fx_req_N;U.Mz_req_Nm; ...
    frame.wheel(:);mode;r.actual_PHYS;O.physical_ACK; ...
    O.physical_MainAux_apply_authority;frame.shaft(3:4)];
w=U.wheels;
mf=reshape([[w.Fz_N];[w.Fy_query_N];[w.Fx_max_N];double([w.valid]);[w.time_s]],20,1);
end
