function build_models
% Build the four Simulink models referenced by the CarSim run datasets.
root = fileparts(mfilename('fullpath'));
outDir = fullfile(fileparts(root),'04_联仿数据','MAT');
if ~exist(outDir,'dir'), mkdir(outDir); end
addpath(root);
addpath('C:/software/carsim2023/Programs/solvers/Matlab');
load_system('Solver_SF');

defs = {
    'Paper4WID4WIS_DLC_A', 1, 1;
    'Paper4WID4WIS_DLC_B', 2, 1;
    'Paper4WID4WIS_DLC_C', 3, 1;
    'Paper4WID4WIS_OVT_C', 3, 2};

for i=1:size(defs,1)
    mdl = defs{i,1}; strategy = defs{i,2}; scenario = defs{i,3};
    if bdIsLoaded(mdl), close_system(mdl,0); end
    new_system(mdl);
    set_param(mdl,'Solver','ode45','StopTime','13','MaxStep','0.001', ...
        'SignalLogging','off','ReturnWorkspaceOutputs','off');
    add_block('Solver_SF/CarSim S-Function',[mdl '/CarSim S-Function'], ...
        'Position',[420 120 535 210],'SIMFILE','simfile.sim');
    add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[mdl '/Hierarchical MPC'], ...
        'Position',[120 120 285 210], ...
        'FunctionName','hier_mpc_sfunc', ...
        'Parameters',sprintf('%d,%d',strategy,scenario));
    add_line(mdl,'CarSim S-Function/1','Hierarchical MPC/1','autorouting','on');
    add_line(mdl,'Hierarchical MPC/1','CarSim S-Function/1','autorouting','on');

    add_block('simulink/Sinks/To Workspace',[mdl '/CarSim log'], ...
        'Position',[590 105 690 135],'VariableName','cslog', ...
        'SaveFormat','Structure With Time','MaxDataPoints','inf');
    add_block('simulink/Sinks/To Workspace',[mdl '/Command log'], ...
        'Position',[315 230 415 260],'VariableName','cmdlog', ...
        'SaveFormat','Structure With Time','MaxDataPoints','inf');
    add_line(mdl,'CarSim S-Function/1','CarSim log/1','autorouting','on');
    add_line(mdl,'Hierarchical MPC/1','Command log/1','autorouting','on');

    init = sprintf("addpath('%s');",strrep(root,'\','/'));
    matFile = fullfile(outDir,[mdl '.mat']);
    stop = sprintf("save('%s','cslog','cmdlog');",strrep(matFile,'\','/'));
    set_param(mdl,'InitFcn',init,'StopFcn',stop);
    save_system(mdl,fullfile(root,[mdl '.slx']));
    close_system(mdl,0);
end
close_system('Solver_SF',0);
fprintf('Built %d co-simulation models in %s\n',size(defs,1),root);
end
