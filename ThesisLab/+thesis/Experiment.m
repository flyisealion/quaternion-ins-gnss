classdef Experiment
    % Dialog values are saved in the SLX. Read them at model initialization.
    % 設定は SLX に保存し、シミュレーション開始時に読み直す。
    methods (Static)
        function cfg = defaults()
            % Start with the matched case, keeping the scripted baseline independent.
            % モデルは係数をそろえた条件で開始。比較用 thesis_config の基準条件は維持。
            cfg = thesis_config();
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
            m.Description = sprintf(['［OK］→［実行］で反映。センサと推定器には別々の値を指定できます。\n' ...
                'β は正の数、√N は 0 以上。例  0.00008、8e-5、sqrt(0.00032) 。数値はそのまま √N に使用します。']);
            tabs = m.addDialogControl('tabcontainer','settingsTabs');
            groups = {'gyro','ジャイロ β・√N';'flight','旋回条件';'imu','IMU';'gps','GPS精度';'filter','推定器の詳細'};
            for j = 1:size(groups,1)
                tab = tabs.addDialogControl('tab',groups{j,1});
                tab.Prompt = groups{j,2};
                if strcmp(groups{j,1},'gyro')
                    sensor = tab.addDialogControl('group','gyroSensor');
                    sensor.Prompt = 'センサ側  |  模擬IMUに加えるドリフト（モデル2）';
                    estimator = tab.addDialogControl('group','gyroEstimator');
                    estimator.Prompt = '推定器側  |  カルマンフィルタが仮定するドリフト';
                end
            end
            cfg = thesis.Experiment.defaults();
            fields = {
                'gyroSensor','sensorModel','モデル  1 = 白色雑音のみ、2 = 白色雑音＋ドリフト';
                'gyroSensor','gyroBeta','センサ側の減衰率 β [1/s]';
                'gyroSensor','gyroDrive','センサ側の駆動雑音 √N [(rad/s)/√s]';
                'gyroEstimator','estimateGyroBias','ジャイロバイアスを推定する（オフで推定器側の2値を無効化）';
                'gyroEstimator','filterBeta','推定器側の減衰率 β [1/s]';
                'gyroEstimator','filterDrive','推定器側の駆動雑音 √N [(rad/s)/√s]';
                'flight','radius','旋回半径 [m]';
                'flight','speed','進行速度（対地速度）[m/s]（auto は周期から算出）';
                'flight','period','1周の時間 [s]（進行速度が auto のとき）';
                'flight','duration','飛行時間 [s]';
                'flight','rollDeg','ロール角 [deg]（一定値、または [0 0; 5 -20; 10 0] のような時刻・角度表）';
                'flight','pitchDeg','ピッチ角 [deg]（一定値または [0 0; 10 5; 30 0]、±90°未満）';
                'flight','turnSign','旋回方向（-1 左、1 右）';
                'flight','coordinated','水平協調旋回のバンク角を自動計算（ロール入力より優先）';
                'flight','dt','IMU周期 [s]（GPS周期と飛行時間を割り切る値）';
                'flight','seed','乱数シード（非負整数）';
                'imu','accelNoise','加速度計の1秒平均の標準偏差 [m/s²]';
                'imu','gyroNoise','ジャイロの1秒平均の標準偏差 [rad/s]';
                'imu','noiseScale','模擬IMU・GPS共通の雑音倍率（0 = 無雑音）';
                'imu','imuFactor','IMUのみの雑音倍率（白色・ドリフト）';
                'imu','accelBeta','追加実験用の加速度バイアス β [1/s]';
                'imu','accelDrive','追加実験用の加速度バイアス √N [(m/s²)/√s]（モデル2）';
                'gps','gpsHz','GPS 更新周波数 [Hz]';
                'gps','gpsFactor','GPSのみの雑音倍率';
                'gps','gpsHorizontalRms','水平位置の距離RMS [m]';
                'gps','gpsHeightStd','高度の標準偏差 [m]';
                'gps','gpsSpeedStd','速さの標準偏差 [m/s]';
                'gps','gpsAngleDeg','速度方向の標準偏差 [deg]（方位・仰角）';
                'gps','outageStart','欠測開始 [s]（通常は Inf）';
                'gps','outageEnd','欠測終了 [s]（終了時刻で受信再開）';
                'filter','paperF','式 (3.5.30–50) の近似行列を使用（オフで楕円体の数値微分）';
                'filter','attStdDeg','初期姿勢の標準偏差 [deg]';
                'filter','accelBias','加速度バイアスも推定（IMUタブと同じ係数）'};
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
            m.Display = 'disp(thesis.Experiment.gyroLabel(gcb))';
        end

        function label = gyroLabel(path)
            % Show both sets without evaluating mask strings / 文字列を実行せず、両側の設定を表示。
            sensor = sprintf('センサ   β %s   √N %s',get_param(path,'gyroBeta'),get_param(path,'gyroDrive'));
            estimator = sprintf('推定器   β %s   √N %s',get_param(path,'filterBeta'),get_param(path,'filterDrive'));
            if strcmp(get_param(path,'sensorModel'),'1'),sensor='センサ   白色雑音のみ';end
            if strcmp(get_param(path,'estimateGyroBias'),'off'),estimator='推定器   バイアス推定オフ';end
            label = sprintf('ジャイロ設定   |   ダブルクリック\n\n%s\n\n%s\n\nR %s m   |   GPS %s m', ...
                sensor,estimator,get_param(path,'radius'),get_param(path,'gpsHorizontalRms'));
        end

        function cfg = read(model)
            cfg = thesis_config();
            path = [model '/Experiment settings'];
            names = get_param(path,'MaskNames');
            for j = 1:numel(names)
                name = names{j};
                literal = get_param(path,name);
                if ismember(name,{'gyroBeta','gyroDrive','filterBeta','filterDrive'})
                    cfg.(name) = thesis.Experiment.readGyro(name,strtrim(literal));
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
                    cfg.(name) = thesis.Experiment.readRollTable(strtrim(literal));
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
            cfg = thesis.Experiment.read(model);
            if isequaln(cfg,ws.getVariable('cfg'))
                return
            end
            data = thesis_scenario(cfg);
            assignin(ws,'cfg',cfg);
            assignin(ws,'data',data);
            assignin(ws,'par',data.par);
        end
    end

    methods (Static, Access=private)
        function value = readGyro(name,literal)
            % Accept a scalar or one explicit square root, never arbitrary MATLAB code.
            % √N は数値を直接指定するか、1個の非負数に対する平方根だけを指定する。
            side='センサ側';
            if startsWith(name,'filter'),side='推定器側';end
            drive=endsWith(name,'Drive');
            rooted=drive && startsWith(literal,'sqrt(') && endsWith(literal,')');
            if rooted,literal=strtrim(literal(6:end-1));end
            number='^[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)(?:[eE][+-]?[0-9]+)?$';
            value=NaN;
            if ~isempty(regexp(literal,number,'once')),value=str2double(literal);end
            if drive
                assert(isfinite(value) && value>=0,'thesis:DriveInput', ...
                    'ジャイロ β・√N の%s √N は 0 以上の有限値を入力してください。例  8e-5、sqrt(0.00032)',side);
                if rooted,value=sqrt(value);end
            else
                assert(isfinite(value) && value>0,'thesis:BetaInput', ...
                    'ジャイロ β・√N の%s β は 0 より大きい有限値を入力してください。例  0.016',side);
            end
        end

        function profile = readRollTable(literal)
            assert(endsWith(literal,']'),'傾斜角の表は [ ] で囲んでください。');
            rows = regexp(strtrim(literal(2:end-1)),';|\r?\n','split');
            profile = zeros(numel(rows),2);
            for k = 1:numel(rows)
                tokens = regexp(strtrim(rows{k}),'\s*,\s*|\s+','split');
                assert(numel(tokens)==2,'傾斜角の各行には時刻 [s] と角度 [deg] を入力してください。');
                profile(k,:) = str2double(tokens);
            end
        end
    end
end
