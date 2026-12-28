function build_thesis_en()
% Rebuild the distributed SLX from standard Simulink blocks.
name = 'INS_GNSS_ThesisLab_EN';
folder = fileparts(mfilename('fullpath'));
if bdIsLoaded(name)
    assert(strcmp(get_param(name,'Dirty'),'off'),'Save or close the edited model before rebuilding.');
    close_system(name,0);
end
load_system('simulink');
new_system(name);
ws = get_param(name,'ModelWorkspace');
ws.DataSource = 'MATLAB Code';
ws.MATLABCode = sprintf('cfg = thesisen.Experiment.defaults();\ndata = thesis_scenario_en(cfg);\npar = data.par;\nuseScriptInputs = false;');
ws.reload();
set_param(name,'SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
    'FixedStep','cfg.dt','StopTime','cfg.duration','SaveTime','off', ...
    'SaveOutput','off','ReturnWorkspaceOutputs','on','SignalLogging','off', ...
    'InitFcn','thesisen.Experiment.initialize(bdroot);', ...
    'StopFcn','thesisen.finishRun(bdroot);');
thesisen.Experiment.addBlock(name,[15 -46 280 58]);
subsystem(name,'MEMS IMU',[45 108 202 163]);
sensor=[name '/MEMS IMU'];
source(sensor,'Inverse kinematics','data.ideal',[25 40 170 76]);
source(sensor,'4.1.1  White noise','data.white',[25 110 170 146]);
source(sensor,'4.1.3  Driving noise','data.drive',[25 188 170 224]);
delay(sensor,'Previous bias','zeros(6,1)',[217 290 321 329]);
chart(sensor, '4.1.2  Bias dynamics', blockSource('drift'), ...
    [275 163 438 240], true);
chart(sensor, '4.1  Sensor output', blockSource('mix'), ...
    [524 50 673 142], false);
port(sensor,'Out1','imu',1,[770 90 800 104]);
wire(sensor,'Inverse kinematics/1','4.1  Sensor output/1');
wire(sensor,'4.1.1  White noise/1','4.1  Sensor output/2');
wire(sensor,'Previous bias/1','4.1.2  Bias dynamics/1');
wire(sensor,'4.1.3  Driving noise/1','4.1.2  Bias dynamics/2');
wire(sensor,'Inverse kinematics/1','4.1.2  Bias dynamics/3');
wire(sensor,'4.1.2  Bias dynamics/1','Previous bias/1');
wire(sensor,'4.1.2  Bias dynamics/1','4.1  Sensor output/3');
wire(sensor,'4.1  Sensor output/1','imu/1');
nn=Simulink.Annotation(sensor,sprintf('Fig. 4.1–4.2    |    White noise + Gauss–Markov drift\nAdd noise and drift to ideal IMU samples. Model 1 has zero driving noise.'));
nn.Position=[20 -43];nn.FontSize=12;
set_param(sensor,'ContentPreviewEnabled','off','BackgroundColor','[0.98 0.92 0.76]');
source(name,'GPS receiver','data.fix',[45 215 180 259]);
source(name,'Reference trajectory','data.truth',[45 345 180 389]);
subsystem(name,'INS only',[305 50 510 120]);
subsystem(name,'INS with GPS',[305 166 510 265]);
pure = [name '/INS only'];
port(pure,'In1','imu',1,[30 84 60 98]);
port(pure,'Out1','navigation',1,[530 81 560 95]);
strapdown(pure,'Strapdown integration',[170 73 320 132]);
delay(pure,'Previous state','data.x0',[182 200 257 240]);
chart(pure, 'Geodetic output', blockSource('output'), ...
    [370 65 480 110], false);
wire(pure,'Previous state/1','Strapdown integration/1');
wire(pure,'imu/1','Strapdown integration/2');
wire(pure,'Strapdown integration/1','Previous state/1');
wire(pure,'Strapdown integration/1','Geodetic output/1');
wire(pure,'Geodetic output/1','navigation/1');

fused = [name '/INS with GPS'];
port(fused,'In1','imu',1,[25 62 55 76]);
port(fused,'In1','fix',2,[25 200 55 214]);
port(fused,'Out1','navigation',1,[710 75 740 89]);
port(fused,'Out1','diagnostics',2,[710 180 740 194]);
strapdown(fused,'INS time update',[210 45 350 100]);
equations(fused,'Covariance prediction',[210 126 350 200], ...
    'predictCov',{'x','P','imu'},{'Pp'},{
    '3.5.29  Error dynamics',       'errorDynamics',   '', 'δẋ = F δx + B δu', 'Compute the error rates from state and input errors.';
    '2.5.4-5  Discretization',      'discretizeModel', '', 'Φ ≈ I + FΔt + (FΔt)²/2', 'Use a second-order state transition matrix.';
    '2.4.13  Prior covariance',    'covariance',      '', 'Pp = Φ P Φᵀ + Qd', 'Propagate the covariance and add discrete process noise.'});
equations(fused,'GPS measurement update',[400 85 550 180], ...
    'correct',{'x','P','fix'},{'xc','Pc','stats'},{
    '3.4.3-5  GPS quaternion',   'receiver', '', 'z = [v_n, q_en, h]', 'Express GPS position and velocity in the estimated wander frame.';
    '3.5.54  GPS residual',         'observation',   '', 'r = z − predicted observation', 'Subtract the predicted observation from the measurement.';
    '3.5.57  Kalman gain',          'gain',          '', 'K = P Hᵀ (H P Hᵀ + R)⁻¹', 'Weight the prediction and the measurement by their uncertainty.';
    '3.5.58  Estimated error',      'estimateError', '', 'δx = K r', 'Apply the gain to the residual to estimate the state error.';
    '3.5.60  State correction',     'inject',        '', 'q+ = δq ⊗ q−', 'Left-multiply the predicted quaternion by the correction.';
    '3.5.61  Posterior covariance', 'posterior',     'resetJacobian', 'Joseph form (2.4.22) + tangent reset', 'Apply the Joseph update and reset the tangent frame.';
    'Log  Diagnostics','diagnostics','','σ = sqrt(diag(P+))', 'Record update flags, NIS, residuals and standard deviations.'});
chart(fused, 'Geodetic output', blockSource('output'), ...
    [580 57 675 105], false);
delay(fused,'Previous state','data.x0',[80 260 165 300]);
delay(fused,'Previous covariance','data.P0',[240 308 330 350]);
wire(fused,'Previous state/1','INS time update/1');
wire(fused,'imu/1','INS time update/2');
wire(fused,'Previous state/1','Covariance prediction/1');
wire(fused,'Previous covariance/1','Covariance prediction/2');
wire(fused,'imu/1','Covariance prediction/3');
wire(fused,'INS time update/1','GPS measurement update/1');
wire(fused,'Covariance prediction/1','GPS measurement update/2');
wire(fused,'fix/1','GPS measurement update/3');
wire(fused,'GPS measurement update/1','Previous state/1');
wire(fused,'GPS measurement update/2','Previous covariance/1');
wire(fused,'GPS measurement update/1','Geodetic output/1');
wire(fused,'Geodetic output/1','navigation/1');
wire(fused,'GPS measurement update/3','diagnostics/1');
Simulink.BlockDiagram.arrangeSystem(fused);
Simulink.BlockDiagram.arrangeSystem(pure);

sink(name,'INS solution','ins',[635 66 775 104]);
sink(name,'Fused solution','fused',[635 167 775 205]);
sink(name,'Update flag and NIS','updates',[635 232 775 270]);
sink(name,'GPS observations','gps',[305 284 510 318]);
sink(name,'Reference solution','truth',[305 348 510 386]);
subsystem(name,'Result scopes',[635 326 775 426]);
buildScopes([name '/Result scopes']);
wire(name,'MEMS IMU/1','INS only/1');
wire(name,'MEMS IMU/1','INS with GPS/1');
wire(name,'GPS receiver/1','INS with GPS/2');
wire(name,'GPS receiver/1','GPS observations/1');
wire(name,'INS only/1','INS solution/1');
wire(name,'INS with GPS/1','Fused solution/1');
wire(name,'INS with GPS/2','Update flag and NIS/1');
wire(name,'Reference trajectory/1','Reference solution/1');
wire(name,'Reference trajectory/1','Result scopes/1');
wire(name,'INS only/1','Result scopes/2');
wire(name,'INS with GPS/1','Result scopes/3');
wire(name,'GPS receiver/1','Result scopes/4');
wire(name,'MEMS IMU/1','Result scopes/5');
subsystem(name,'Filter diagnostics',[635 450 790 504]);
diagSys=[name '/Filter diagnostics'];
port(diagSys,'In1','stats',1,[25 80 55 94]);
chart(diagSys, 'Innovation analysis', blockSource('check'), ...
    [145 60 320 215], false);
wire(diagSys,'stats/1','Innovation analysis/1');
add_block('simulink/Sinks/Scope',[diagSys '/NIS'],'Position',[662 20 744 80]);
wire(diagSys,'Innovation analysis/1','NIS/1');
sc=get_param([diagSys '/NIS'],'ScopeConfiguration');sc.Title='NIS  |  6 observations';sc.AxesScaling='Auto';
timeScope(diagSys,'Gyro bias sigma','rad/s','Innovation analysis/2',{'X','Y','Z'},128);
timeScope(diagSys,'Position residual','sigma','Innovation analysis/3',{'North','East','Height'},254);
for path={[diagSys '/NIS'],[diagSys '/Position residual']}
    pref=jsondecode(get_param(path{1},'GraphicalSettings'));
    n=str2double(get_param(path{1},'NumInputPorts'));
    pref.GraphicalSettings.Style.Style.Marker=repmat({'.'},1,n);
    pref.GraphicalSettings.Style.Style.LineStyle=repmat({'none'},1,n);
    set_param(path{1},'GraphicalSettings',jsonencode(pref));
end
wire(name,'INS with GPS/2','Filter diagnostics/1');
set_param(diagSys,'ContentPreviewEnabled','off','BackgroundColor','[0.83 0.92 0.97]');
set_param(pure,'BackgroundColor','lightBlue');
set_param(fused,'BackgroundColor','[0.80, 0.92, 0.84]');
note = Simulink.Annotation(name,sprintf('ThesisLab EN    |    Quaternion INS + GPS\nChapters 3 and 4    |    Navigation experiment'));
note.Position = [288 -35];
help=Simulink.Annotation(name,sprintf(['1. Open Experiment settings to set the flight path and sensor noise.\n' ...
    '2. Select model 2 and enable Estimate gyro bias to use both pairs.\n' ...
    '3. Click OK, then Run. View the settings in thesisResultEN.config.']));
help.Position=[35 448];help.FontSize=10;
note.FontSize = 13;
set_param(name,'ZoomFactor','FitSystem');
save_system(name,fullfile(folder,[name '.slx']));
close_system(name,0);
end

function buildScopes(sys)
inputs = {'Truth','INS','Fused','GPS','IMU'};
for k = 1:numel(inputs)
    port(sys,'In1',inputs{k},k,[35 70*k 65 70*k+16]);
end
groups = {'Horizontal trajectories','Position error and height','Velocity and attitude','IMU measurements'};
groupInputs = {1:4,1:4,[1 3],5};
for k = 1:numel(groups)
    group = groups{k};
    subsystem(sys,group,[350 105*k-70 540 105*k]);
    child = [sys '/' group];
    used = groupInputs{k};
    for j = 1:numel(used)
        label = inputs{used(j)};
        port(child,'In1',label,j,[30 50*j 60 50*j+16]);
        wire(sys,[label '/1'],sprintf('%s/%d',group,j));
    end
    switch k
        case 1
            trajectories(child);
        case 2
            positionScopes(child);
        case 3
            motionScopes(child);
        case 4
            sink(child,'IMU log','imu',[160 10 315 38]);
            wire(child,'IMU/1','IMU log/1');
            chart(child, 'Body axes', blockSource('channels'), ...
                [160 65 310 135], false);
            wire(child,'IMU/1','Body axes/1');
            timeScope(child,'Accelerometer','m/s²','Body axes/1',{'X','Y','Z'},35);
            timeScope(child,'Gyroscope','rad/s','Body axes/2',{'X','Y','Z'},160);
    end
    set_param(child,'ContentPreviewEnabled','off');
end
set_param(sys,'ContentPreviewEnabled','off','BackgroundColor','lightBlue');
end

function trajectories(sys)
add_block('simulink/Sources/Digital Clock',[sys '/Time'],'SampleTime','cfg.dt','Position',[30 253 70 278]);
add_block('simulink/Sources/Constant',[sys '/Origin and period'],'Value', ...
    '[data.truth(1,2:4),data.turnPeriod]','Position',[25 300 115 328]);
chart(sys, 'East and north in metres', blockSource('tracks'), ...
    [170 90 340 260], false);
sources = {'Truth','INS','Fused','GPS','Time','Origin and period'};
for k = 1:6
    wire(sys,[sources{k} '/1'],sprintf('East and north in metres/%d',k));
end
% The library saves native XY Graph channel pairings and colours in the model.
library = 'ins_gnss_xy_views';
if ~bdIsLoaded(library)
    load_system(fullfile(fileparts(mfilename('fullpath')),'blocks',[library '.slx']));
    cleanup = onCleanup(@() close_system(library,0)); %#ok<NASGU>
end
xyGraph(sys,'First revolution',1,{'INS','Truth','INS-GPS'},38);
xyGraph(sys,'Full trajectory',2,{'GPS','Truth','INS-GPS'},250);
end

function xyGraph(sys,label,portNumber,solutions,y)
split = [label ' channels'];
add_block('simulink/Signal Routing/Demux',[sys '/' split],'Outputs','6', ...
    'Position',[420 y 425 y+157],'ShowName','off');
wire(sys,sprintf('East and north in metres/%d',portNumber),[split '/1']);
path = [sys '/' label];
add_block(['ins_gnss_xy_views/' label],path,'CopyOption','nolink','Position',[690 y 800 y+157]);
axesNames = {'East','North'};
for j = 1:3
    for a = 1:2
        k = 2*(j-1)+a;
        name = sprintf('%s %s (m)',solutions{j},axesNames{a});
        set_param(wire(sys,sprintf('%s/%d',split,k),sprintf('%s/%d',label,k)),'Name',name);
    end
end
end

function positionScopes(sys)
chart(sys, 'Position comparisons', blockSource('compare'), ...
    [160 48 330 175], false);
sources = {'Truth','INS','Fused','GPS'};
for k = 1:4
    wire(sys,[sources{k} '/1'],sprintf('Position comparisons/%d',k));
end
timeScope(sys,'Horizontal error','m','Position comparisons/1',{'INS','INS-GPS'},35);
timeScope(sys,'Height','m','Position comparisons/2',{'GPS','Truth','INS-GPS'},190);
end

function motionScopes(sys)
chart(sys, 'Velocity and Euler angles', blockSource('motion'), ...
    [160 126 330 438], false);
wire(sys,'Truth/1','Velocity and Euler angles/1');
wire(sys,'Fused/1','Velocity and Euler angles/2');
names = {'North velocity','East velocity','Down velocity','Roll','Pitch','Heading'};
for k = 1:6
    unit = 'm/s'; if k>3, unit = 'deg'; end
    timeScope(sys,names{k},unit,sprintf('Velocity and Euler angles/%d',k),{'Truth','INS-GPS'},(k-1)*100+25);
end
end

function timeScope(sys,label,unit,source,channels,y)
split = [label ' channels'];
add_block('simulink/Signal Routing/Demux',[sys '/' split],'Outputs',num2str(numel(channels)), ...
    'Position',[415 y 420 y+62],'ShowName','off');
wire(sys,source,[split '/1']);
path = [sys '/' label];
add_block('simulink/Sinks/Scope',path,'NumInputPorts',num2str(numel(channels)), ...
    'Position',[660 y 745 y+62]);
for k = 1:numel(channels)
    line = wire(sys,sprintf('%s/%d',split,k),sprintf('%s/%d',label,k));
    set_param(line,'Name',[channels{k} ' ' label]);
end
sc = get_param(path,'ScopeConfiguration');
sc.ShowLegend = true; sc.AxesScaling = 'Auto'; sc.ShowTimeAxisLabel = true;
sc.Title = label; sc.YLabel = [label ' (' unit ')'];
if strcmp(label,'Height')
    prefs = jsondecode(get_param(path,'GraphicalSettings'));
    prefs.GraphicalSettings.Style.Style.Marker = {'.','none','none'};
    prefs.GraphicalSettings.Style.Style.LineStyle = {'none','-','-'};
    set_param(path,'GraphicalSettings',jsonencode(prefs));
end
end

function strapdown(parent,label,pos)
equations(parent,label,pos,'propagate',{'x','imu'},{'xp'},{
    '3.3.19-35  Midpoint rates',    'midpoint', 'advanceBody', 'ω_ie, ω_en, g at the midpoint', 'Evaluate Earth rate, transport rate and gravity at the midpoint.';
    '3.3.18  Velocity',            'velocity', '', 'dv/dt = C_nb f + g − (2ω_ie + ω_en) × v', 'Combine specific force, gravity and rotation terms.';
    '3.3.38  Position quaternion', 'position', '', 'dq_en/dt = q_en ⊗ [0,ω_en] / 2', 'Advance the position quaternion using the transport rate.';
    '3.3.39  Height',              'height',   '', 'dh/dt = −v_D', 'Reverse the sign of down velocity to obtain climb rate.';
    '3.3.43  Attitude quaternion', 'attitude', 'advanceBody', '2 dq_nb/dt = q_nb ⊗ Ω_body − Ω_nav ⊗ q_nb', 'Integrate body and navigation frame rotation rates.';
    '3.6.7  Bias and state vector','assemble', '', 'b_next = exp(−βΔt) b', 'Apply exponential decay to the estimated gyro bias.'});
end

function equations(parent,label,pos,file,inputs,outputs,stages)
% The standalone solver and the editable MATLAB Function blocks use the
% same named functions. Wire inputs by their names in the function header.
subsystem(parent,label,pos);
sys = [parent '/' label];
signals = struct();
for j = 1:numel(inputs)
    arg = inputs{j};
    port(sys,'In1',arg,j,[20 50*j 50 50*j+16]);
    signals.(arg) = [arg '/1'];
end
src = fileread(fullfile(fileparts(mfilename('fullpath')),'+thesisen',[file '.m']));
starts = regexp(src,'(?m)^function[ \t]','start');
ends = [starts(2:end)-1 numel(src)];
parts = arrayfun(@(first,last) src(first:last),starts,ends,'UniformOutput',false);
for j = 1:size(stages,1)
    block = stages{j,1};
    code = stageSource(parts,stages{j,2});
    signature = regexp(code,'^function\s+([^=]+?)\s*=\s*\w+\(([^)]*)\)','tokens','once');
    args = regexp(signature{2},'\w+','match');
    results = regexp(signature{1},'\w+','match');
    if ~isempty(stages{j,3})
        code = [code newline newline stageSource(parts,stages{j,3})]; %#ok<AGROW>
    end
    row = (j-1)*100;
    chart(sys,block,string(code),[220 30+row 420 92+row],ismember('par',args));
    set_param([sys '/' block],'Description',strjoin(stages(j,4:5),newline));
    args = args(~strcmp(args,'par'));
    for n = 1:numel(args)
        wire(sys,signals.(args{n}),sprintf('%s/%d',block,n));
    end
    for n = 1:numel(results)
        signals.(results{n}) = sprintf('%s/%d',block,n);
    end
end
for j = 1:numel(outputs)
    arg = outputs{j};
    port(sys,'Out1',arg,j,[620 50*j 650 50*j+16]);
    wire(sys,signals.(arg),[arg '/1']);
end
Simulink.BlockDiagram.arrangeSystem(sys);
% A separate formula key prevents crossing signal lines from covering the math.
blocks = get_param(sys,'Blocks');
positions = cell2mat(get_param(strcat([sys '/'],blocks(:)),'Position'));
top = min(positions(:,2));
key = cell(size(stages,1),1);
for j = 1:numel(key)
    number = strtok(stages{j,1});
    key{j} = [number '    ' stages{j,4} '    |    ' stages{j,5}];
end
note = Simulink.Annotation(sys,strjoin(key,newline));
note.Position = [32 top-24*numel(key)-20];
note.FontSize = 12;
set_param(sys,'ContentPreviewEnabled','off');
end

function code = stageSource(parts,fun)
pattern = ['^function\s+[^\n]*=\s*' fun '\('];
matches = ~cellfun(@isempty,regexp(parts,pattern,'once'));
assert(nnz(matches)==1,'Expected one definition of %s.',fun);
code = strtrim(parts{matches});
end

function source(sys,label,variable,pos)
add_block('simulink/Sources/From Workspace',[sys '/' label],'VariableName',variable, ...
    'SampleTime','cfg.dt','Interpolate','off','OutputAfterFinalValue','Holding final value','Position',pos);
end

function sink(sys,label,variable,pos)
add_block('simulink/Sinks/To Workspace',[sys '/' label],'VariableName',variable, ...
    'SaveFormat','Timeseries','MaxDataPoints','inf','Position',pos);
end

function subsystem(sys,label,pos)
path = [sys '/' label];
add_block('built-in/Subsystem',path,'Position',pos);
end

function port(sys,type,label,num,pos)
add_block(['simulink/Ports & Subsystems/' type],[sys '/' label], ...
    'Port',num2str(num),'Position',pos);
end

function delay(sys,label,ic,pos)
add_block('simulink/Discrete/Unit Delay',[sys '/' label], ...
    'InitialCondition',ic,'SampleTime','cfg.dt','Position',pos);
end

function code = blockSource(name)
    % Embed the readable MATLAB file in the block when rebuilding the model.
    folder = fileparts(mfilename('fullpath'));
    file = fullfile(folder, '+thesisen', '+blockCode', [name '.m']);
    code = string(strtrim(fileread(file)));
end

function chart(sys,label,lines,pos,hasParameter)
path = [sys '/' label];
add_block('simulink/User-Defined Functions/MATLAB Function',path,'Position',pos);
root = sfroot;
c = root.find('-isa','Stateflow.EMChart','Path',path);
c.Script = char(join(lines,newline));
if hasParameter
    d = c.find('-isa','Stateflow.Data','Name','par');
    d.Scope = 'Parameter';
end
end

function line = wire(sys,src,dst)
line = add_line(sys,src,dst,'autorouting','smart');
end
