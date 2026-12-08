function [e,s]=dctg_evidence(Y,s,lastWheel)
% Numeric classes 0 unknown, 1 carrying, 2 source saturation, 3 ground saturation, 4 free spin.
% Carry is an observation; a probe target never enters the upper bound.
k=Y.tick;g=Y.ground;r=Y.radius_m;w=Y.omega_radps;
if isempty(s)
    s=struct('rear_mode',NaN,'domain',nan(1,4),'support',nan(1,4),'carry',zeros(1,4), ...
        'sat',nan(1,4),'omega',nan(1,4),'tick',-2,'zero_count',[0 0],'qHist',nan(340,1),'qTick',-ones(340,1));
end
changed=isfinite(g.domain_code) & g.domain_code~=s.domain;
supportChanged=isfinite(g.supported) & isfinite(s.support) & g.supported~=s.support;
s.sat(changed | supportChanged | ~isfinite(g.domain_code))=NaN;
s.domain=g.domain_code;s.support=g.supported;
T=[repmat(Y.front.actual_Nm/2,1,2) Y.rear.halfshaft_Nm];
if isfield(Y,'halfshaft_Nm'),T=Y.halfshaft_Nm;else,T(1:2)=NaN;end
cls=zeros(1,4);aWheel=nan(1,4);
if s.tick==k-1,aWheel=r*(w-s.omega)/.001;end
shaft=[mean(w(1:2))*Y.front.ratio_blend,4*mean(w(3:4))];
zero=abs(shaft)<=1e-6;s.zero_count=(s.zero_count+1).*zero;
unverified=~isfinite(shaft) | shaft < -1e-6 | s.zero_count>10;
rear=Y.rear;
engaged=rear.phase==0 && rear.ready && rear.ack && ~rear.busy && ~rear.accepted && ...
    ~rear.fault && ~rear.timeout && rear.source_valid && rear.protection_valid;
% The previous write and the current readback must describe the same drive path.
rearScope=engaged && rear.phys_actual==s.rear_mode && ~unverified(2) && s.tick==k-1;
sameContact=~changed(3:4) & ~supportChanged(3:4) & g.supported(3:4)==1;
observed=rearScope & sameContact & isfinite(lastWheel(3:4)) & ...
    isfinite(g.reaction_q_N(3:4)) & isfinite(T(3:4)) & ...
    w(3:4)>=0 & s.omega(3:4)>=0 & mean(s.omega(3:4))>=0;
s.rear_mode=rear.phys_actual;
clearRear=[false false ~observed];
s.sat(clearRear)=NaN;s.carry(clearRear)=0;
for i=1:4
    if i>2 && ~observed(i-2),continue,end
    req=lastWheel(i);del=T(i);q=g.reaction_q_N(i);
    if ~isfinite(req) || ~isfinite(del),continue,end
    if del<req-max(5,.05*abs(req)),cls(i)=2;continue,end
    % A signed opposing reaction or unloaded shaft is not a forward capacity test.
    if i>2 && (req<=0 || del<=1e-6 || q<0),continue,end
    a=Y.motion.response_mps2;
    if ~all(isfinite([q,aWheel(i),a])),continue,end
    rho=1;if del>1e-6,rho=r*q/del;end
    gap=aWheel(i)-a;slip=r*w(i)-Y.motion.speed_mps;
    spin=gap>.5 || (slip>.25 && gap>0);
    if spin && rho<.9
        cls(i)=3;s.sat(i)=min(s.sat(i),max(0,r*q),'omitnan');
    elseif ~spin && rho>=.9
        cls(i)=1;s.carry(i)=max(s.carry(i),max(0,del));
    elseif spin,cls(i)=4;
    end
end
e=struct('class',cls,'lower_Nm',s.carry,'upper_Nm',nan(1,4), ...
    'source',zeros(1,4),'support_event',any(supportChanged),'quadrant',sign(w));
e.quadrant=[sign(shaft(1)),sign(shaft(2))];e.quadrant(zero)=0;
e.model_zero=isfinite(shaft(1)) && shaft(1)<-1e-6 && Y.front.shaft_speed_model_radps==0;
e.unverified=unverified;
for i=1:4
    if g.supported(i)==0
        e.lower_Nm(i)=0;e.upper_Nm(i)=0;e.source(i)=1;
    elseif unverified(1+(i>2))
        e.lower_Nm(i)=0;e.source(i)=2;
    else
        if isfinite(s.sat(i))
            e.upper_Nm(i)=s.sat(i);e.lower_Nm(i)=min(e.lower_Nm(i),s.sat(i));e.source(i)=3;
        elseif isfinite(g.forward_probe_limit_Nm(i)),e.source(i)=4;
        elseif Y.map.valid(i),e.source(i)=5;
        end
    end
end
% Align the causal 31-point receiver slope to its own trailing observation window.
% q measured at physical 2k-2 represents controller time k-1.
idx=mod(k-1,340)+1;s.qHist(idx)=sum(g.reaction_q_N);s.qTick(idx)=k-1;
e.F_act_N=sum(g.reaction_q_N);e.demand_N=[NaN NaN];
t=Y.motion.sample_tick;
if isfinite(t) && t>=300 && Y.motion.response_valid
    ticks=t-300:t;idx=mod(ticks,340)+1;
    if all(s.qTick(idx)==ticks') && all(isfinite(s.qHist(idx)))
        % OLS over the same 31 speed releases equals a weighted mean of the
        % thirty 10 ms accelerations. Apply the same weights to the reaction.
        v=reshape(s.qHist(idx(2:end)),10,30);j=1:30;weight=j.*(31-j);
        qbar=sum(mean(v,1).*weight)/sum(weight);
        demand=qbar-Y.mass_kg*Y.motion.response_mps2;e.demand_N=[demand demand];
    end
end
if Y.motion.speed_valid && abs(Y.motion.speed_mps)<=.05,e.demand_N=[e.F_act_N NaN];end
s.tick=k;s.omega=w;
end
