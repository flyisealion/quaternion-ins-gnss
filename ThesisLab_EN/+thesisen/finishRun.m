function finishRun(model)
% StopFcn runs before Simulink publishes the SimulationOutput in the workspace.
ws = get_param(model,'ModelWorkspace');
run = Simulink.sdi.getCurrentSimulationRun(model);
if isempty(run) || run.SignalCount==0
    return
end
dataset = export(run);
logs = struct();
for k = 1:dataset.numElements
    signal = dataset{k};
    path = signal.BlockPath.getBlock(1);
    if strcmp(get_param(path,'BlockType'),'ToWorkspace')
        logs.(get_param(path,'VariableName')) = signal.Values;
    end
end
if ~isfield(logs,'truth') || isempty(logs.truth.Time)
    return
end
result = thesisen.evaluateRun(logs,ws.getVariable('cfg'),ws.getVariable('data'),true);
assignin('base','thesisResultEN',result);
end
