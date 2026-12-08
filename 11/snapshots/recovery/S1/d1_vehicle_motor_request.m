function O=d1_vehicle_motor_request(O,U,P)
% Diagnostic source request; the real MSS receives wheel coordinates below.
O.Main_request_Nm=0;O.Aux_request_Nm=0;
if ~O.physical_MainAux_apply_authority,return,end
z=d1_live_rear_request(P.D1.V,[O.rear_axle_request_Nm;O.DeltaT_rear_Nm; ...
 O.mode_actual_PHYS;0;O.rear_axle_request_Nm],U.d1.native26,U.vehicle(10:11),U.d1.protection7,P.D1.grade);
if z.valid,O.Main_request_Nm=z.mapping.motor_request(1);O.Aux_request_Nm=z.mapping.motor_request(2);end
O.D1_source_prediction=z;
end
