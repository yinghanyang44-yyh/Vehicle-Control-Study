function ctrl=nn_setup(root,mode,scene)
% A configuration-only opt-in. This function never starts a vehicle plant.
assert(ismember(mode,{'off','nn','ls','reference'}));
review=fileparts(root);
matrix=fullfile(review,'traction_window_matrix');
addpath(matrix,'-begin');
if nargin<3,scene='M2';end
paved=ismember(scene,{'high','low','split'});
if paved
    host=fullfile(review,'r2_all_conditions','paved','host');
    addpath(host,fullfile(host,'revision02'),'-begin');
    [ctrl,~,~]=builtin_setup(host,'SC2D');
    audit_native_paths(host,ctrl);
    addpath(fullfile(matrix,'controller'),'-begin');
    provider=fullfile(root,'controller_paved');
else
    ctrl=window_setup(matrix);
    provider=fullfile(root,'controller');
end
global M2C
if strcmp(mode,'reference'),return,end
addpath(root,provider,'-begin');
if ~strcmp(mode,'off')
    file=load(fullfile(root,'network.mat'));
    bank=file.(sprintf('layer_%d',paved));
    M2C.p.neural=struct('mode',mode,'bank',bank,'nominal',file.nominal,'layer',double(paved));
end
for item={'sroc_allocate','sroc_budget','tb_s2_sroc_step','tb_s2_sroc_control',ctrl}
    assert(strcmpi(which(item{1}),fullfile(provider,[item{1} '.m'])));
end
end
