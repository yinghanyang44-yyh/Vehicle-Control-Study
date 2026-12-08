function g=dctg_ground(k,z)
% Consume one existing #27 R1 read, FL FR RL RR. Numeric unknown is NaN.
n=nan(1,4);pair=nan(2,4);
g=struct('domain_code',n,'supported',n,'sample_500us',n,'reaction_sample_500us',n, ...
    'current_fx_sample_500us',n,'forward_probe_limit_Nm',n,'reaction_q_N',n, ...
    'longitudinal_slice_N',pair,'forward_margin_N',pair,'current_fx_N',pair);
if isempty(z) || k<1 || z.tick_1ms~=k,return,end
contact=z.sample_500us==2*k-1;
effort=z.reaction_sample_500us==2*k-2;
g.sample_500us(contact)=z.sample_500us(contact);
g.reaction_sample_500us(effort)=z.reaction_sample_500us(effort);
g.domain_code(contact)=z.domain_code(contact);
% #27 code 2 is observed loss of support. Code 3 is a transient, so
% no stationary lower bound can be carried across it.
g.supported(contact & z.domain_code==2)=0;
g.supported(contact & ismember(z.domain_code,4:12))=1;
i=contact & z.probe_valid;
g.forward_probe_limit_Nm(i)=z.forward_probe_limit_Nm(i);
i=effort & z.reaction_valid;
g.reaction_q_N(i)=z.reaction_q_N(i);
i=contact & z.longitudinal_slice_valid;
g.longitudinal_slice_N(:,i)=z.longitudinal_slice_N(:,i);
i=contact & z.forward_margin_valid;
g.forward_margin_N(:,i)=z.forward_margin_N(:,i);
% Producer uses contact stamp on measured slices and effort stamp on net intervals.
i=z.current_fx_valid & (z.current_fx_sample_500us==2*k-1 | z.current_fx_sample_500us==2*k-2);
g.current_fx_N(:,i)=z.current_fx_N(:,i);
g.current_fx_sample_500us(i)=z.current_fx_sample_500us(i);
end
