function [flight,history]=dctg_trade_data(Y,flight,history,destination,ordinary)
% Causal gross wheel-reaction impulse over the whole logical transaction,
% including the HG leg, until actual forward load is restored at the endpoint.
r=Y.rear;k=Y.tick;g=Y.ground;v=Y.motion;
valid=all(g.supported==1) && all(isfinite([g.domain_code g.reaction_q_N Y.omega_radps])) && ...
    all(Y.omega_radps(3:4)>=0) && v.speed_valid && Y.front.valid && Y.hv.valid;
if destination~=0
    flight=[];
    if valid && ordinary && all(r.halfshaft_Nm>0)
        flight=struct('from',r.phys_actual,'to',destination,'start',k,'last',k, ...
            'rear_Nm',sum(r.halfshaft_Nm),'gear',Y.front.gear_actual,'intent',Y.intent_N, ...
            'domain',g.domain_code,'impulse',0,'speed_sign',sign(v.speed_mps));
    end
    return
end
if isempty(flight),return,end
if ~valid || k~=flight.last+1 || ~isequal(g.domain_code,flight.domain) || ...
       flight.gear~=Y.front.gear_actual || flight.intent~=Y.intent_N || r.fault || r.timeout
    flight=[];return
end
% Q at CONTROL k is the gross axle-equivalent reaction of physical tick k-1.
flight.last=k;F=sum(g.reaction_q_N);flight.impulse=flight.impulse+.001*F;
if ordinary && r.phys_actual==flight.to && sum(r.halfshaft_Nm)>=flight.rear_Nm && ...
        all(r.halfshaft_Nm>0) && F>0 && sign(v.speed_mps)==flight.speed_sign
    T=.001*(k-flight.start);
    flight.loss_Ns=max(0,T*F-flight.impulse);
    flight.loaded_F_eq_N=F;flight.duration_s=T;
    history{flight.from,flight.to}=flight;flight=[];
end
end
