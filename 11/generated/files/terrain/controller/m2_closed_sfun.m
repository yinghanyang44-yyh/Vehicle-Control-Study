function m2_closed_sfun(b)
b.NumDialogPrms=0;b.NumInputPorts=1;b.NumOutputPorts=1;
b.InputPort(1).Dimensions=16;b.InputPort(1).DirectFeedthrough=false;b.OutputPort(1).Dimensions=5;
b.SampleTimes=[.0005 0];b.RegBlockMethod('PostPropagationSetup',@setup);b.RegBlockMethod('InitializeConditions',@init);
b.RegBlockMethod('Outputs',@outputs);b.RegBlockMethod('Update',@update);
end
function setup(b)
b.NumDworks=1;b.Dwork(1).Name='TorqueLast';b.Dwork(1).Dimensions=4;b.Dwork(1).DatatypeID=0;b.Dwork(1).Complexity='Real';b.Dwork(1).UsedAsDiscState=true;
end
function init(b),b.Dwork(1).Data=zeros(4,1);end
function outputs(b)
d=sroc_driver(b.CurrentTime,'terrain',1);b.OutputPort(1).Data=[b.Dwork(1).Data;d.steer_deg];
end
function update(b)
global M2C
x=b.InputPort(1).Data;t=b.CurrentTime; assert(all(isfinite(x)));
ref=sroc_driver(t,'terrain',1); prev=b.Dwork(1).Data;
if t<1
    T=zeros(4,1); row=struct('mode','INITIAL_SETTLING','u_cmd',T);
else
    obs=struct('vx',x(1)/3.6,'ay',9.80665*x(2),'r',deg2rad(x(3)),'om',x(4:7)*2*pi/60,'T',x(8:11),...
        'Fd',ref.Fd,'r_des',ref.r_des,'rdot_des',ref.rdot_des,'steer_sw_deg',ref.steer_deg,'level','A2');
    if isfield(M2C.p,'neural'),obs.nn_brake=x(12:15);end
    [T,M2C.state,d]=tb_s2_sroc_step(obs,M2C.state,M2C.p,'CAP',M2C.CT,t-1);
    sd=d.sroc; a=d.actuation;
    used=logical([sd.sustain.ok]);target=sd.soft_q(:);old=sd.old_soft_q(:);
    row=struct('mode','SC2D_SUSTAIN_INPUT','u_cmd',T,'yaw_ref',ref.r_des,'supported',used,'why',[sd.sustain.why],...
        'selected_slip',[sd.sustain.s],'F_available_N',[sd.sustain.F],'reserve_N',[sd.sustain.reserve],...
        'soft_q_N',target,'prior_soft_q_N',old,'Qobs_N',sd.Qhat_N,'roll_N',sd.roll_N,'condition_Fy_N',sd.nm_Fy_req,...
        'load_N',sd.load_W,'solver',a.solver,'actuator_limit_Nm',a.perwheel_torque_limit,'hard_Q_N',sd.hard_q,...
        'price_slack_N',a.slack,'nominal_cap_net_N',d.cap_qp,'dev_weights',vertcat(sd.dev.w),'dev_blend',sd.dev_blend,...
        'dev_F_available_N',[sd.dev.F],'dev_reserve_N',[sd.dev.reserve]);
    if isfield(d,'nn'),row.nn=d.nn;end
    if isfield(a,'lossqp') && isfield(M2C.p,'lossqp'),row.lossqp=a.lossqp;end
end
assert(all(isfinite(T)) && max(abs(T-row.u_cmd))<1e-8);
row.time=t;row.u_applied=prev;row.delivery=x(8:11);row.brake=x(12:15);
fprintf(M2C.fid,'%s\n',jsonencode(row));b.Dwork(1).Data=T;
end
