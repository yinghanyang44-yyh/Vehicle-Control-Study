function [Y,N,D] = f1_front_powertrain_eval_v1(P,U,S)
%F1_FRONT_POWERTRAIN_EVAL_V1 Mature mapped engine/P2/8AT front-axle step.
% TCU gear ownership is internal. U contains no gear command.

cmd = double(U(1));
veh9 = double(U(2:71));
soc = double(U(72));
vdc = double(U(73));
battDrive = max(0,double(U(74)));
battRegen = max(0,double(U(75)));
pdcMain = double(U(76));
pdcAux = double(U(77));
enable = double(U(78)) > 0.5;

finiteInputs = all(isfinite(U));
omegaWheel = max(0,0.5*(veh9(8)+veh9(9)));
% A41 offline candidate: body speed schedules gear; shaft kinematics below
% still use actual driven-wheel speeds and unchanged hardware ratios.
vehicleSpeed = max(0,veh9(1));
policy = p2_capability_allocator_parameters_v1;
loadIntent = cmd;
if isfield(S,'load_intent_Nm') && cmd > 0 && ...
        (S.shift_timer_s > 0 || max(abs(veh9(24:25))) > policy.kappa_soft)
    % A reduced execution request during traction limiting/shift transfer is
    % not a driver instruction to upshift. This affects scheduling only.
    loadIntent = max(cmd,S.load_intent_Nm);
end
if ~enable,loadIntent = 0;end
desiredGear = localDesiredGear(P,vehicleSpeed,loadIntent);
gear = max(1,min(8,round(S.gear_actual)));
shiftActive = S.shift_timer_s > 0 || desiredGear ~= gear;
ratio = P.Transmission.GearRatios(gear)*P.Transmission.FinalDriveRatio;
% The original mapped F1 applied an instantaneous ratio change at timer expiry.
% During the existing shift interval, transfer torque between the two existing
% gear paths. These are normalized control-oriented engagement weights, not
% measured hydraulic clutch pressures or a new physical transmission model.
% Hardware ratios, peak curves, response dynamics, shift duration and the
% existing minimum torque-transfer factor are retained without calibration.
progress = 0;
newWeight = 0;
target = gear;
if S.shift_timer_s > 0
    target = max(1,min(8,round(S.shift_target)));
    progress = min(1,max(0,1-S.shift_timer_s/P.Transmission.ShiftTime_s));
    newWeight = progress*progress*(3-2*progress);
    targetRatio = P.Transmission.GearRatios(target)*P.Transmission.FinalDriveRatio;
    ratio = (1-newWeight)*ratio + newWeight*targetRatio;
end
omegaShaft = omegaWheel*ratio;
engineSpeed = max(P.Engine.IdleSpeed_rpm,omegaShaft*60/(2*pi));

engineAvailable = localEngineAvailable(P,engineSpeed,enable && cmd > 0);
[p2DriveAvailable,p2RegenAvailable,sharedCapability] = ...
    localP2Available(P,omegaShaft,battDrive,battRegen,pdcMain,pdcAux,cmd,soc,vdc,enable);

shiftFactor = 1;
if S.shift_timer_s > 0
    % Planned transfer envelope: unity at both connected endpoints and the
    % unchanged ShiftTorqueFactor at the midpoint. Apply upstream of source
    % requests, shaft speeds, capability and torque delivery, never to logs.
    shiftFactor = 1-(1-P.Transmission.ShiftTorqueFactor)*sin(pi*progress)^2;
end

capabilityValid = enable && finiteInputs && soc >= P.SharedHV.MinimumSOC && ...
    soc <= P.SharedHV.MaximumSOC && vdc >= P.SharedHV.MinimumVdc_V && ...
    vdc <= P.SharedHV.MaximumVdc_V && gear >= 1 && gear <= 8;

if cmd >= 0
    % A40: a deliberate transmission torque reduction must not be inverted
    % into a larger source torque request. Slow ICE/P2 execution otherwise
    % stores excess shaft torque which is released as transmission recovers.
    % This changes the positive-drive request only. Actual transmission gain,
    % source response/slew, engine overspeed guard and all hardware caps stay.
    shaftRequest = cmd/max(ratio*P.Transmission.DriveEfficiency,eps);
    p2Request = min(p2DriveAvailable,P.FrontAxle.P2NominalShare*shaftRequest);
    engineRequest = min(engineAvailable,max(0,shaftRequest-p2Request));
    p2Request = min(p2DriveAvailable,max(p2Request,shaftRequest-engineRequest));
    available = (engineAvailable+p2DriveAvailable)*ratio* ...
        P.Transmission.DriveEfficiency*shiftFactor;
    available = min(P.FrontAxle.PeakDriveTorque_Nm,max(0,available));
else
    shaftRequest = cmd/max(ratio*P.Transmission.RegenEfficiency*shiftFactor,eps);
    engineRequest = 0;
    p2Request = max(p2RegenAvailable,shaftRequest);
    available = p2RegenAvailable*ratio*P.Transmission.RegenEfficiency*shiftFactor;
    available = max(P.FrontAxle.PeakRegenTorque_Nm,min(0,available));
end

alphaEngine = 1-exp(-P.Ts/P.Engine.TorqueResponseTimeConstant_s);
engineNext = S.engine_torque_Nm + alphaEngine*(engineRequest-S.engine_torque_Nm);
engineActual = min(engineAvailable,max(0,S.engine_torque_Nm));

deltaP2 = max(-P.P2.MaximumTorqueSlewRate_Nmps*P.Ts, ...
    min(P.P2.MaximumTorqueSlewRate_Nmps*P.Ts,p2Request-S.p2_torque_Nm));
p2Slew = S.p2_torque_Nm + deltaP2;
alphaP2 = 1-exp(-P.Ts/P.P2.TorqueResponseTimeConstant_s);
p2Next = S.p2_torque_Nm + alphaP2*(p2Slew-S.p2_torque_Nm);
p2Actual = min(p2DriveAvailable,max(p2RegenAvailable,S.p2_torque_Nm));

if cmd >= 0
    axleActual = (engineActual+p2Actual)*ratio*P.Transmission.DriveEfficiency*shiftFactor;
else
    axleActual = p2Actual*ratio*P.Transmission.RegenEfficiency*shiftFactor;
end
axleActual = min(P.FrontAxle.PeakDriveTorque_Nm, ...
    max(P.FrontAxle.PeakRegenTorque_Nm,axleActual));

pEngine = engineActual*(engineSpeed*2*pi/60);
pP2 = p2Actual*omegaShaft;
if pP2 > 0
    pdcP2 = pP2/P.P2.DriveEfficiency + P.P2.AuxiliaryLoss_W;
elseif pP2 < 0
    pdcP2 = pP2*P.P2.RegenEfficiency;
else
    pdcP2 = 0;
end

powertrainValid = capabilityValid && isfinite(axleActual) && ...
    isfinite(pdcP2) && abs(omegaShaft) <= P.P2.MaximumSpeed_radps+1e-9;
if ~powertrainValid
    axleActual = 0;
    available = 0;
    pdcP2 = 0;
end

N = S;
N.load_intent_Nm = loadIntent;
N.engine_torque_Nm = engineNext;
N.p2_torque_Nm = p2Next;
N.shift_timer_s = max(0,S.shift_timer_s-P.Ts);
if S.shift_timer_s > 0 && N.shift_timer_s <= 0
    N.gear_actual = S.shift_target;
elseif S.shift_timer_s <= 0 && desiredGear ~= gear
    N.shift_target = gear + sign(desiredGear-gear);
    N.shift_timer_s = P.Transmission.ShiftTime_s;
end
if ~enable
    N.engine_torque_Nm = 0;
    N.p2_torque_Nm = 0;
end

Y = zeros(18,1);
Y(1) = axleActual;
Y(2) = available;
Y(3) = gear;
Y(4) = double(shiftActive);
Y(5) = engineSpeed*2*pi/60;
Y(6) = engineActual;
Y(7) = engineAvailable;
Y(8) = pEngine;
Y(9) = omegaShaft;
Y(10) = p2Request;
Y(11) = p2Actual;
if cmd >= 0, Y(12) = p2DriveAvailable; else, Y(12) = p2RegenAvailable; end
Y(13) = pP2;
Y(14) = pdcP2;
Y(15) = double(powertrainValid);
Y(16) = double(capabilityValid);
Y(17) = sharedCapability;
Y(18) = double(abs(cmd-axleActual) > 5);
D = [gear;target;progress;1-newWeight;newWeight;ratio;shiftFactor; ...
    engineRequest;p2Request;engineActual;p2Actual;available;axleActual;desiredGear;loadIntent];
end

function gear = localDesiredGear(P,vehicleSpeed,cmd)
v = vehicleSpeed*3.6;
gear = 1 + sum(v >= P.Transmission.Upshift_kph);
if abs(cmd) > 0.65*P.FrontAxle.PeakDriveTorque_Nm
    gear = max(1,gear-1);
end
gear = max(1,min(8,gear));
end

function t = localEngineAvailable(P,speedRpm,enabled)
if ~enabled || speedRpm > P.Engine.MaximumSpeed_rpm
    t = 0;
    return
end
t = interp1(P.Engine.SpeedTable_rpm,P.Engine.MaxTorqueTable_Nm, ...
    min(max(speedRpm,P.Engine.SpeedTable_rpm(1)),P.Engine.SpeedTable_rpm(end)),"linear");
t = min([t,P.Engine.PeakTorque_Nm,P.Engine.PeakPower_W/max(speedRpm*2*pi/60,eps)]);
end

function [driveT,regenT,shared] = localP2Available(P,omega,battDrive,battRegen,pdcMain,pdcAux,cmd,soc,vdc,enabled)
valid = enabled && isfinite(omega) && abs(omega) <= P.P2.MaximumSpeed_radps && ...
    soc >= P.SharedHV.MinimumSOC && soc <= P.SharedHV.MaximumSOC && ...
    vdc >= P.SharedHV.MinimumVdc_V && vdc <= P.SharedHV.MaximumVdc_V;
if ~valid
    driveT = 0; regenT = 0; shared = 0; return
end
driveBudget = max(0,min(P.SharedHV.DrivePowerCap_W,battDrive) - ...
    max(0,pdcMain)-max(0,pdcAux)-P.SharedHV.ReservePower_W);
regenBudget = max(0,min(P.SharedHV.RegenPowerCap_W,battRegen) - ...
    max(0,-pdcMain)-max(0,-pdcAux));
driveT = min(P.P2.PeakDriveTorque_Nm,P.P2.PeakPower_W/max(abs(omega),1));
regenT = -min(abs(P.P2.PeakRegenTorque_Nm),P.P2.PeakRegenPower_W/max(abs(omega),1));
if abs(omega) >= 1
    driveT = min(driveT,driveBudget*P.P2.DriveEfficiency/abs(omega));
    regenT = max(regenT,-regenBudget/(P.P2.RegenEfficiency*abs(omega)));
end
if cmd >= 0, shared = driveBudget; else, shared = regenBudget; end
end
