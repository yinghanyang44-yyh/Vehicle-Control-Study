function R=d1_live_rear_request(V,request5,native26,wheels,protection7,grade)
% Actual-source rear capability/mapping stage, upstream of the original MSS.
% request5=[TR;deltaTR;targetPHYS;transactionAdmission;TR_for_core].
% protection7=[driveDC;regenDC;previousDeliveredMain;previousDeliveredAux;
%               actualMainBusV;actualAuxBusV;allocatedBudgetValid].
% This executes the rear MCQP-C capability module and map, NOT a vehicle QP.
R=struct('valid',false,'request5',request5(:),'original_wheel_request5',request5(:), ...
 'source_context',struct,'mapping',struct,'capability_rows',struct,'forecast_is_actual_speed',false);
try
 assert(numel(request5)==5&&numel(native26)==26&&numel(wheels)==2&&numel(protection7)==7);
 assert(all(isfinite([request5(:);native26(:);wheels(:);protection7(:)])));
 p=double(protection7(:));x=double(native26(:));w=double(wheels(:));cmd=double(request5(:));
 assert(ismember(cmd(3),1:4)&&ismember(cmd(4),[0 1])&&ismember(p(7),[0 1]));
 mode=cmd(3);average=mean(w);nativeCommon=-V.g*average;
 omega=[-nativeCommon;-x(12)];relative=x(12)-x(20);
 if mode==2,omega(1)=(1+V.k_main)*V.g*average;
 elseif mode==3,omega(2)=-nativeCommon;
 elseif mode==4
  % Willis uses native rotational coordinates. Convert ONCE to normalized
  % electrical power coordinates for motor limits and T*omega budgets.
  nativeAuxCarrier=-V.l*w(1);
  nativeAuxSun=(1+V.k_aux)*nativeAuxCarrier-V.k_aux*nativeCommon;
  omega(2)=-nativeAuxSun;relative=nativeAuxSun-nativeAuxCarrier;
 end
 C=struct('omega',omega,'vdc',p(5:6),'physicalCaps',[x(15);abs(x(23));x(16);abs(x(24))], ...
  'sourceValid',logical(x(10)==1),'budgetValid',logical(p(7)==1), ...
  'driveBudget_W',p(1),'regenBudget_W',p(2),'auxRelativeNativeSpeed',relative);
 M=d1_rear_source_request(V,cmd(1:2),mode,C,string(grade));
 E=d1_mcqp_source_rows(V,mode,C,string(grade));
 cmd(1:2)=M.motor_request;cmd(4)=double(logical(cmd(4))&&M.valid&&E.valid);
 R.valid=M.valid&&E.valid;R.request5=cmd;R.source_context=C;R.mapping=M;R.capability_rows=E;
 R.forecast_basis='candidate kinematics at actual wheel boundary; min with same-release actual source caps/bus/budget';
catch ME
 R.request5(1:2)=0;R.request5(4)=0;R.error_identifier=ME.identifier;R.error_message=ME.message;
end
end
