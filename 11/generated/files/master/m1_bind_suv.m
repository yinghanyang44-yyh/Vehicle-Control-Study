function binding=m1_bind_suv(native,root)
% Reuse the existing accepted CarSim E-Class SUV engineering parameters.
% The tire compatibility status is independent of body/suspension availability.
source=fullfile(root,'suv_source','01_parameter_set');addpath(source,'-begin');P=target_vehicle_suv_v2_parameters;
ws=get_param(native,'ModelWorkspace');old=ws.getVariable('VEH');V=old;
V.Mass=P.Vehicle.TotalMass_kg;V.SprungMass=P.Vehicle.SprungMass_kg;
V.UnsprungMassFrontAxle=P.Vehicle.FrontUnsprungMass_kg;V.UnsprungMassRearAxle=P.Vehicle.RearUnsprungMass_kg;
V.WheelBase=P.Vehicle.Wheelbase_m;V.FrontAxlePositionfromCG=P.Vehicle.CGFrontTotal_m;
V.RearAxlePositionfromCG=P.Vehicle.CGRearTotal_m;V.HeightCG=P.Vehicle.CGHeightTotal_m;
V.TrackWidth=P.Vehicle.FrontTrack_m;
V.RollMomentInertia=P.Vehicle.IxxTotal_kgm2;V.PitchMomentInertia=P.Vehicle.IyyTotal_kgm2;V.YawMomentInertia=P.Vehicle.IzzTotal_kgm2;
V.FrontalArea=P.Aero.FrontalArea_m2;V.DragCoefficient=P.Aero.DragCoefficientZeroSlip;
front=P.Vehicle.TotalMass_kg*9.81*P.Vehicle.CGRearTotal_m/P.Vehicle.Wheelbase_m/2;
rear=P.Vehicle.TotalMass_kg*9.81*P.Vehicle.CGFrontTotal_m/P.Vehicle.Wheelbase_m/2;
% These VEH fields are kg equivalents in the inherited VDB model; F0z is N.
V.StaticNormalFrontLoad.FL=front/9.81;V.StaticNormalFrontLoad.FR=front/9.81;
V.StaticNormalRearLoad.RL=rear/9.81;V.StaticNormalRearLoad.RR=rear/9.81;
assignin(ws,'VEH',V);assignin(ws,'F0z',[front rear]);assignin(ws,'F0zWhlAxl',rear);
% Wheel-level local linearization of the frozen native spring/damper data.
% Native spring N/mm and damper N/(mm/s) are converted once; the existing
% suspension topology remains. Full K&C table equivalence is not asserted.
frontSpring=146e3*.6111^2;rearSpring=46e3;
frontDamping=(333/.020)*.614^2;rearDamping=333/.020;
assignin(ws,'Kz',frontSpring);assignin(ws,'KzWhlAxl',rearSpring);
assignin(ws,'Cz',frontDamping);assignin(ws,'CzWhlAxl',rearDamping);
assignin(ws,'NrmlWhlRates',[frontSpring frontSpring rearSpring rearSpring]/1000);
assignin(ws,'ShckFrcVsCompRate',[frontDamping frontDamping rearDamping rearDamping]/1000);
assignin(ws,'MotRatios',[1 1]);
assignin(ws,'AxlM',P.Vehicle.RearUnsprungMass_kg);
% Bare axle roll inertia + two wheel/tire inertias and the parallel-axis term.
assignin(ws,'AxlIxx',24+2*(1.6+.33+P.Tire.Mass_kg*(P.Vehicle.RearTrack_m/2)^2));
assignin(ws,'TARGET_VEHICLE_PARAMETER_SET','CARSIM_ECLASS_SUV_V2_CHASSIS_TIRE_COMPATIBILITY_PENDING');
global P0_UNIFIED_CONTEXT
P0_UNIFIED_CONTEXT.rear_track_m=P.Vehicle.RearTrack_m;
binding=struct('parameter_set','CARSIM_ECLASS_SUV_V2_CHASSIS_TIRE_COMPATIBILITY_PENDING', ...
 'source_vehicle',P.Source.Vehicle,'old_VEH',old,'new_VEH',ws.getVariable('VEH'), ...
 'F0z_N',ws.getVariable('F0z'),'front_Kz_Npm',frontSpring,'rear_Kz_Npm',rearSpring, ...
 'front_Cz_Nspm',frontDamping,'rear_Cz_Nspm',rearDamping, ...
 'suspension_semantics','NATIVE_SPRING_AND_NEAR_ZERO_DAMPER_WHEEL_EQUIVALENT__FULL_KC_NOT_EQUAL', ...
 'tire_compatibility','SEPARATE_ITEM_NO_SUV_MF_ACCEPTANCE_INFERRED', ...
 'controller_track_m',P0_UNIFIED_CONTEXT.rear_track_m,'planning_radius_m',P0_UNIFIED_CONTEXT.radius_m);
assert(V.Mass==V.SprungMass+V.UnsprungMassFrontAxle+V.UnsprungMassRearAxle);
assert(abs(V.FrontAxlePositionfromCG+V.RearAxlePositionfromCG-V.WheelBase)<1e-9);
assert(ws.getVariable('VEH').Mass==P.Vehicle.TotalMass_kg);
end
