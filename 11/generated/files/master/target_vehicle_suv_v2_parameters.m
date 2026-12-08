function P = target_vehicle_suv_v2_parameters()
%TARGET_VEHICLE_SUV_V2_PARAMETERS Single SUV V2 source of truth.
% Native chassis values are provenance-bound; unresolved fields remain explicit.
P.ParameterSet = "TARGET_VEHICLE_PARAMETER_SET_V2";
P.VehicleClass = "SUV_OFFROAD_BASELINE";
P.Source.Vehicle = "CarSim native Vehicle_08321351-d9b3-459b-838d-6d4374df0ed8";
P.Vehicle.Wheelbase_m = 2.950;
P.Vehicle.SprungMass_kg = 1590.0;
P.Vehicle.FrontUnsprungMass_kg = 158.2;
P.Vehicle.RearUnsprungMass_kg = 171.0;
P.Vehicle.TotalMass_kg = 1919.2;
P.Vehicle.CGHeightSprung_m = 0.720;
P.Vehicle.CGFrontTotal_m = 1.240438724;
P.Vehicle.CGRearTotal_m = 1.709561276;
P.Vehicle.CGHeightTotal_m = 0.6629496665;
P.Vehicle.FrontTrack_m = 1.575; P.Vehicle.RearTrack_m = 1.575;
P.Vehicle.IxxSprung_kgm2 = 894.4; P.Vehicle.IyySprung_kgm2 = 2687.1; P.Vehicle.IzzSprung_kgm2 = 2687.1;
P.Vehicle.IxxTotal_kgm2 = 1060.567215; P.Vehicle.IyyTotal_kgm2 = 3493.946039; P.Vehicle.IzzTotal_kgm2 = 3572.852299;
P.Tire.Size = "265/75 R16"; P.Tire.R0_m = 0.402; P.Tire.RRE_m = 0.393; P.Tire.ReferenceFz_N = 11500; P.Tire.Mass_kg = 28;
P.Tire.CombinedSlipStatus = "FAIL_NO_DEFENSIBLE_SOURCE";
P.Tire.MFCoefficientSource = "NONE";
P.Tire.ProxyAccepted = false;
P.Suspension.Front = "Independent native kinematics/compliance"; P.Suspension.Rear = "Hotchkiss solid axle native kinematics/compliance";
P.Steering.Source = "E-Class SUV Power R&P"; P.Aero.Source = "E-Class SUV Aero";
P.Aero.FrontalArea_m2 = 3.0;
P.Aero.DragCoefficientZeroSlip = 0.30;
P.Aero.Provenance = "CarSim Stage3R_HG_Run_all.par: AREA_AERO 3.0; FX_AERO_SHAPING_TABLE at 0 deg = 0.3";
P.FrontPowertrainReference.Architecture = "Engine + P2 + 8AT";
P.RearDCTVDSReference.Architecture = "HG + TC + LG + TV; RearMain + RearAux";
P.Status = "PARTIAL_BLOCKED";
end
