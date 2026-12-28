classdef Experiment
    % Dialog values are saved in the SLX. Read them at model initialization.
    methods (Static)
        function cfg = defaults()
            % Start with the matched case, keeping the scripted baseline independent.
            cfg = thesis_config_en();
            cfg.estimateGyroBias = true;
            cfg.filterBeta = cfg.gyroBeta;
            cfg.filterDrive = cfg.gyroDrive;
        end

        function addBlock(model,pos)
            path = [model '/Experiment settings'];
            add_block('built-in/Subsystem',path,'Position',pos, ...
                'BackgroundColor','[0.91, 0.95, 0.98]');
            m = Simulink.Mask.create(path);
            m.Type = 'INS GNSS thesis';
            m.Description = sprintf(['Set the sensor and filter independently. Click OK, then Run.\n' ...
                'Use β > 0 and √N ≥ 0. Enter √N directly (0.00008 or 8e-5) or use sqrt(0.00032).']);
            tabs = m.addDialogControl('tabcontainer','settingsTabs');
            groups = {'gyro','Gyro β and √N';'flight','Flight';'imu','IMU';'gps','GPS';'filter','Advanced filter'};
            for j = 1:size(groups,1)
                tab = tabs.addDialogControl('tab',groups{j,1});
                tab.Prompt = groups{j,2};
                if strcmp(groups{j,1},'gyro')
                    sensor = tab.addDialogControl('group','gyroSensor');
                    sensor.Prompt = 'Sensor drift in the simulated IMU (model 2)';
                    estimator = tab.addDialogControl('group','gyroEstimator');
                    estimator.Prompt = 'Drift assumed by the Kalman filter';
                end
            end
            cfg = thesisen.Experiment.defaults();
            fields = {
                'gyroSensor','sensorModel','Sensor model (1 = white noise, 2 = white noise + drift)';
                'gyroSensor','gyroBeta','Sensor decay rate β [1/s]';
                'gyroSensor','gyroDrive','Sensor driving noise √N [(rad/s)/√s]';
                'gyroEstimator','estimateGyroBias','Estimate gyro bias';
                'gyroEstimator','filterBeta','Filter decay rate β [1/s]';
                'gyroEstimator','filterDrive','Filter driving noise √N [(rad/s)/√s]';
                'flight','radius','Turn radius [m]';
                'flight','speed','Ground speed [m/s] (auto uses the turn period)';
                'flight','period','Turn period [s] (used only with auto speed)';
                'flight','duration','Flight duration [s]';
                'flight','rollDeg','Roll [deg] (constant or profile, e.g. [0 0; 5 -20; 10 0])';
                'flight','pitchDeg','Pitch [deg] (constant or profile, strictly between -90 and 90)';
                'flight','turnSign','Turn direction (-1 = left, 1 = right)';
                'flight','coordinated','Automatic bank for a coordinated turn (overrides roll)';
                'flight','dt','IMU time step [s] (must divide the GPS interval and duration)';
                'flight','seed','Random seed (nonnegative integer)';
                'imu','accelNoise','Accelerometer noise, SD of 1 s averages [m/s²]';
                'imu','gyroNoise','Gyro noise, SD of 1 s averages [rad/s]';
                'imu','noiseScale','Common IMU and GPS noise multiplier (0 = ideal)';
                'imu','imuFactor','IMU noise multiplier (white noise and drift)';
                'imu','accelBeta','Accelerometer bias decay rate β [1/s]';
                'imu','accelDrive','Accelerometer driving noise √N [(m/s²)/√s] (model 2)';
                'gps','gpsHz','GPS update rate [Hz]';
                'gps','gpsFactor','GPS noise multiplier';
                'gps','gpsHorizontalRms','Horizontal position RMS [m]';
                'gps','gpsHeightStd','Height SD [m]';
                'gps','gpsSpeedStd','Speed SD [m/s]';
                'gps','gpsAngleDeg','Course and elevation SD [deg]';
                'gps','outageStart','Outage start [s] (Inf for no outage)';
                'gps','outageEnd','Outage end [s] (reception resumes at this time)';
                'filter','paperF','Use the approximation in Eqs. (3.5.30-50) instead of ellipsoid derivatives';
                'filter','attStdDeg','Initial attitude SD [deg]';
                'filter','accelBias','Estimate accelerometer bias using the IMU tab settings'};
            cfg.gpsAngleDeg = rad2deg(cfg.gpsAngleStd);
            cfg.outageStart = cfg.gpsOutage(1);
            cfg.outageEnd = cfg.gpsOutage(2);
            for j = 1:size(fields,1)
                field = fields{j,2};
                args = {'Name',field,'Prompt',fields{j,3},'Container',fields{j,1}, ...
                        'Tunable','off','Evaluate','off'};
                if islogical(cfg.(field))
                    flag='off'; if cfg.(field), flag='on'; end
                    m.addParameter(args{:},'Type','checkbox','Value',flag);
                elseif strcmp(field,'sensorModel')
                    m.addParameter(args{:},'Type','popup','TypeOptions',{'1','2'},'Value','2');
                elseif strcmp(field,'speed')
                    m.addParameter(args{:},'Type','edit','Value','auto');
                elseif ismember(field,{'gyroDrive','filterDrive'}) && cfg.(field)==8e-5
                    m.addParameter(args{:},'Type','edit','Value','0.00008');
                else
                    m.addParameter(args{:},'Type','edit','Value',num2str(cfg.(field),16));
                end
            end
            m.Display = 'disp(thesisen.Experiment.gyroLabel(gcb))';
        end

        function label = gyroLabel(path)
            % Show both sets without evaluating mask strings
            sensor = sprintf('Sensor   β %s   √N %s',get_param(path,'gyroBeta'),get_param(path,'gyroDrive'));
            estimator = sprintf('Filter   β %s   √N %s',get_param(path,'filterBeta'),get_param(path,'filterDrive'));
            if strcmp(get_param(path,'sensorModel'),'1'),sensor='Sensor   White noise only';end
            if strcmp(get_param(path,'estimateGyroBias'),'off'),estimator='Filter   Bias estimation off';end
            label = sprintf('Double-click to edit settings\n\n%s\n\n%s\n\nR %s m   |   GPS %s m', ...
                sensor,estimator,get_param(path,'radius'),get_param(path,'gpsHorizontalRms'));
        end

        function cfg = read(model)
            cfg = thesis_config_en();
            path = [model '/Experiment settings'];
            names = get_param(path,'MaskNames');
            for j = 1:numel(names)
                name = names{j};
                literal = get_param(path,name);
                if ismember(name,{'gyroBeta','gyroDrive','filterBeta','filterDrive'})
                    cfg.(name) = thesisen.Experiment.readGyro(name,strtrim(literal));
                    continue
                end
                if ismember(name,{'paperF','coordinated','accelBias','estimateGyroBias'})
                    cfg.(name) = strcmp(literal,'on');
                    continue
                end
                if strcmp(name,'speed') && strcmpi(strtrim(literal),'auto')
                    cfg.speed = [];
                    continue
                end
                if ismember(name,{'rollDeg','pitchDeg'}) && startsWith(strtrim(literal),'[')
                    cfg.(name) = thesisen.Experiment.readRollTable(strtrim(literal));
                    continue
                end
                value = str2double(literal);
                assert(isreal(value) && ~isnan(value), ...
                    'Experiment settings: %s must be a numeric literal.',name);
                switch name
                    case 'gpsAngleDeg'
                        cfg.gpsAngleStd = deg2rad(value);
                    case 'outageStart'
                        cfg.gpsOutage(1) = value;
                    case 'outageEnd'
                        cfg.gpsOutage(2) = value;
                    otherwise
                        cfg.(name) = value;
                end
            end
        end

        function initialize(model)
            ws = get_param(model,'ModelWorkspace');
            if ws.getVariable('useScriptInputs')
                return  % SimulationInput already contains its own cfg, data and par.
            end
            cfg = thesisen.Experiment.read(model);
            if isequaln(cfg,ws.getVariable('cfg'))
                return
            end
            data = thesis_scenario_en(cfg);
            assignin(ws,'cfg',cfg);
            assignin(ws,'data',data);
            assignin(ws,'par',data.par);
        end
    end

    methods (Static, Access=private)
        function value = readGyro(name,literal)
            % Accept a scalar or one explicit square root, never arbitrary MATLAB code.
            side='Sensor';
            if startsWith(name,'filter'),side='Filter';end
            drive=endsWith(name,'Drive');
            rooted=drive && startsWith(literal,'sqrt(') && endsWith(literal,')');
            if rooted,literal=strtrim(literal(6:end-1));end
            number='^[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?$';
            value=NaN;
            if ~isempty(regexp(literal,number,'once')),value=str2double(literal);end
            if drive
                assert(isfinite(value) && value>=0,'thesis:DriveInput', ...
                    '%s driving noise √N must be finite and nonnegative. Try 8e-5 or sqrt(0.00032).',side);
                if rooted,value=sqrt(value);end
            else
                assert(isfinite(value) && value>0,'thesis:BetaInput', ...
                    '%s decay rate β must be finite and positive. Try 0.016.',side);
            end
        end

        function profile = readRollTable(literal)
            assert(endsWith(literal,']'),'Enclose the angle profile in square brackets.');
            rows = regexp(strtrim(literal(2:end-1)),';|\r?\n','split');
            profile = zeros(numel(rows),2);
            for k = 1:numel(rows)
                tokens = regexp(strtrim(rows{k}),'\s*,\s*|\s+','split');
                assert(numel(tokens)==2,'Enter a time in seconds and an angle in degrees in each profile row.');
                profile(k,:) = str2double(tokens);
            end
        end
    end
end
