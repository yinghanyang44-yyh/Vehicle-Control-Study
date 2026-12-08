# 脱敏源码摘录

左栏为原始行号。省略行以标记替换。

```text
0001  function R=r31_parameters(binding,mss)
0002  % New score terms use the original driver time scale and QP normalisers.
0003  % Motor rates are from the executed synchronizer/restore binding.
0004  R=struct('revision','MCQP-C-R3.1-CANDIDATE','delivered_preview',true, ...
0005   'steering_coordination',true,'yaw_loss',true,'recovery_ramp',true, ...
0006   'main_up_Nmps',binding.torque_up_Nmps(1), ...
0007   'aux_up_Nmps',binding.torque_up_Nmps(2), ...
0008   'restore_main_Nmps',mss.restore_rate_main_Nmps, ...
0009   'restore_aux_Nmps',mss.restore_rate_aux_Nmps);
0010  R.handover=m4_transition_handover_parameters_r4a4();
0011  R.handover_source=which('m4_transition_handover_parameters_r4a4');
0012  R.handover_source_sha256=r14_sha256_file_eof(R.handover_source);
0013  R.main_down_Nmps=binding.torque_down_Nmps(1);R.aux_down_Nmps=binding.torque_down_Nmps(2);
0014  persistent measured
0015  if isempty(measured)
0016   folder=fileparts(fileparts(mfilename('fullpath')));
0017   events=jsondecode(fileread(fullfile(folder,'evidence','NATIVE08_MODE_EVENTS.json')));
0018  % [已省略此行]
0019   h=fopen(file,'rb','ieee-le');assert(h>=0);cleanup=onCleanup(@()fclose(h));
0020   measured=struct('ack_s',nan(4),'main_entry_Nm',nan(4),'aux_entry_Nm',nan(4), ...
0021    'source_sha256',r14_sha256_file_eof(file));map=[1 0 3 2];
0022   for i=1:numel(events.events)
0023    if iscell(events.events),e=events.events{i};else,e=events.events(i);end
0024    if ~e.native_path_observed_complete||~e.admission_flag,continue,end
0025    row=map(e.source_PHYS)+1;column=map(e.target_PHYS)+1;
0026    fseek(h,round(e.start_s/.001)*305*8,'bof');packet=fread(h,305,'double');
0027    assert(abs(packet(1)-e.start_s)<1e-9,'R31:TimingPacket','Entry timing is not aligned to the native packet.');
0028    measured.ack_s(row,column)=e.actual_ack_s-e.start_s;
0029    measured.main_entry_Nm(row,column)=packet(89);measured.aux_entry_Nm(row,column)=packet(90);
0030   end
0031  end
0032  R.measured=measured;
0033  end
```
