function cfg = thesis_config()
% Chapter 4 horizontal turn. SI units, angles in radians.
cfg.dt = 0.01;
cfg.duration = 600;
cfg.radius = 100;
cfg.period = 120;
cfg.speed = [];                  % [] = derive ground speed from period（空欄なら周期から対地速度を計算）
cfg.rollDeg = 0;                 % constant angle or [time_s, deg] rows（一定角または時刻・ロール角の表）
cfg.origin = [deg2rad(35+2570/3600), deg2rad(139+2750/3600), 0];
cfg.seed = 2007;
cfg.sensorModel = 2;             % 1 = white noise, 2 = additional gyro drift
cfg.estimateGyroBias = false;    % 4.2 baseline / 4.3 extension
cfg.accelNoise = 1e-3;           % standard deviations of 1 s averages
cfg.gyroNoise = 1e-3;
cfg.gyroBeta = 0.016;            % 1/s, simulated sensor
cfg.gyroDrive = 0.00008;         % (rad/s)/sqrt(s)
cfg.filterBeta = 0.1;            % 4.3.2 filter tuning
cfg.filterDrive = sqrt(0.00032);
cfg.gpsHorizontalRms = 20;       % horizontal radial RMS, metres
cfg.gpsHeightStd = 30;           % metres
cfg.gpsSpeedStd = 1;             % m/s
cfg.gpsAngleStd = deg2rad(5);    % course and elevation
cfg.noiseScale = 1;              % 0 = ideal input check, filter tuning unchanged
cfg.gpsOutage = [Inf Inf];       % optional interval [start, end), seconds

cfg.pitchDeg = 0;
cfg.coordinated = false; % 自動バンク角
cfg.turnSign = -1; % 左旋回
cfg.gpsHz = 1;
cfg.paperF = true; % 第3章の近似誤差モデル
cfg.imuFactor = 1; % 模擬値だけに掛ける倍率
cfg.gpsFactor = 1;
cfg.accelBias = false; % §3.6.4 の加速度バイアス拡張
cfg.accelBeta = 0.02;
cfg.accelDrive = 0; % 第4章では加速度ドリフトなし
cfg.attStdDeg = 2;
end
