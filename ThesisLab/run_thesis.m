function result = run_thesis(cfg,showPlots)
% Run the Simulink model, compare solutions with truth, and plot histories.
if nargin < 2, showPlots = true; end
name = 'INS_GNSS_ThesisLab';
load_system(name);
if nargin < 1 || isempty(cfg)
    cfg = thesis.Experiment.read(name);
end
data = thesis_scenario(cfg);
in = Simulink.SimulationInput(name);
% The script evaluates its own SimulationOutput after sim returns.
in = in.setModelParameter('StopFcn','');
in = in.setVariable('useScriptInputs',true,'Workspace',name);
in = in.setVariable('cfg',cfg,'Workspace',name);
in = in.setVariable('data',data,'Workspace',name);
in = in.setVariable('par',data.par,'Workspace',name);
out = sim(in);
assert(numel(out.truth.Time)==size(data.truth,1),'Simulation did not reach the scenario end.');
result = thesis.evaluateRun(out,cfg,data,showPlots);
end
