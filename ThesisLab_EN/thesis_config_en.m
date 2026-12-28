function cfg = thesis_config_en()
% Chapter 4 horizontal turn. SI units, angles in radians.
cfg.dt = 0.01;
cfg.duration = 600;
cfg.radius = 100;
cfg.period = 120;
cfg.speed = [];                  % [] = derive ground speed from period
cfg.rollDeg = 0;                 % constant angle or [time_s, deg] rows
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
cfg.coordinated = false; % Automatic bank
cfg.turnSign = -1; % Left turn
cfg.gpsHz = 1;
cfg.paperF = true; % Chapter 3 error model
cfg.imuFactor = 1; % Scale simulated measurements only
cfg.gpsFactor = 1;
cfg.accelBias = false; % Section 3.6.4 accelerometer bias extension
cfg.accelBeta = 0.02;
cfg.accelDrive = 0; % No accelerometer drift in Chapter 4
cfg.attStdDeg = 2;
end
