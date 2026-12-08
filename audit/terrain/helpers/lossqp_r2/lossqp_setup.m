function [block,lognames]=lossqp_setup(root,stage,r2)
% Explicit separate arm. The frozen setup still runs with one argument as before.
addpath(fileparts(mfilename('fullpath')),root,'-begin');
setup_m2_closed(root,stage);
global M2C
mdl=which('capability_2d'); assert(~isempty(mdl));
m=jsondecode(fileread(fullfile(fileparts(mdl),'net_mobility','evidence','nm_model.json')));
M2C.p.lossqp=struct('power_scale_W',10000,'yaw_weight',.75,'family_s_max',[m.s_valid_H,m.s_valid_S]);
if nargin>=3 && r2
    e=M2C.p.sroc.tp_e_yaw;
    M2C.p.lossqp.r2=struct('force_scale_N',1000,'deadzone_rad_s',e/2,'release_rad_s',e);
end
block='m2_closed_sfun'; lognames={};
canon=@(s) replace(s,char(92),'/');
for n={'sroc_allocate','sroc_budget','tb_s2_sroc_control','tb_s2_sroc_step'}
    assert(strcmpi(canon(which(n{1})),canon(fullfile(root,'overlay',[n{1} '.m']))));
end
assert(strcmpi(canon(which(block)),canon(fullfile(root,[block '.m']))));
end
