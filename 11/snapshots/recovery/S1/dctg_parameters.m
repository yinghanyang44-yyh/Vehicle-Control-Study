function c=dctg_parameters(rise_Nps,accel_target_mps2,switch_margin_Ns)
% Explicit caller calibration. The S123 comparison must use the same parameters.
validateattributes(rise_Nps,{'numeric'},{'scalar','real','finite','positive'});
validateattributes(accel_target_mps2,{'numeric'},{'scalar','real','finite','positive'});
validateattributes(switch_margin_Ns,{'numeric'},{'scalar','real','finite','nonnegative'});
edges=nan(4,4,2);
% R1 observed duration intervals, seconds. Other directions lack a measured edge.
edges(1,2,:)=[1.139 1.477];edges(1,4,:)=[1.526 1.526];edges(2,1,:)=[1.740 1.740];
c=struct('rise_Nps',rise_Nps,'accel_target_mps2',accel_target_mps2, ...
    'switch_margin_Ns',switch_margin_Ns,'edges_s',edges,'p2_eff',.90*.975);
end
