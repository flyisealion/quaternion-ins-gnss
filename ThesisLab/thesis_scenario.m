function data = thesis_scenario(cfg)
% Independently generate ground truth and interval-midpoint IMU in NED.
% From Workspace matrices have simulation time in column one.
validateattributes(cfg.dt,{'double'},{'scalar','positive','finite','<=',1});
validateattributes(cfg.duration,{'double'},{'scalar','>=',1,'finite'});
validateattributes(cfg.radius,{'double'},{'scalar','positive','finite'});
validateattributes(cfg.noiseScale,{'double'},{'scalar','nonnegative','finite'});
assert(isscalar(cfg.sensorModel) && ismember(cfg.sensorModel,[1 2]),'sensorModel must be 1 or 2.');
for name = {'accelNoise','gyroNoise','gyroDrive','filterDrive','imuFactor','gpsFactor','accelDrive','attStdDeg','gpsHorizontalRms', ...
            'gpsHeightStd','gpsSpeedStd','gpsAngleStd'}
    validateattributes(cfg.(name{1}),{'double'},{'real','scalar','nonnegative','finite'},mfilename,name{1});
end
for name = {'gyroBeta','filterBeta','accelBeta'}
    validateattributes(cfg.(name{1}),{'double'},{'real','scalar','positive','finite'},mfilename,name{1});
end
validateattributes(cfg.seed,{'numeric'},{'real','scalar','integer','nonnegative','<=',2^32-1},mfilename,'seed');
validateattributes(cfg.gpsOutage,{'double'},{'real','vector','numel',2,'nonnegative'},mfilename,'gpsOutage');
assert(cfg.gpsOutage(1)<=cfg.gpsOutage(2),'GPS outage end must follow its start.');
% Default 1 Hz reproduces the paper. The Nav100 replay can also use 5 Hz.
% 論文の再現では既定の1 Hzとし、Nav100の再生試験では5 Hzも指定できる。
gpsHz = 1;
if isfield(cfg,'gpsHz'), gpsHz = cfg.gpsHz; end
validateattributes(gpsHz,{'double'},{'scalar','real','finite','positive'});
stride = round(1/(gpsHz*cfg.dt));
steps = round(cfg.duration/cfg.dt);
assert(abs(stride*cfg.dt*gpsHz-1)<1e-10 && abs(steps*cfg.dt-cfg.duration)<1e-9, ...
    'The GNSS interval and simulation duration must be integer multiples of dt.');
lat0 = cfg.origin(1); lon0 = cfg.origin(2); h = cfg.origin(3);
dt = cfg.dt;
tm = (0:2*steps)'*(dt/2);
if ~isfield(cfg,'speed') || isempty(cfg.speed)
    validateattributes(cfg.period,{'double'},{'scalar','real','positive','finite'},mfilename,'period');
    data.turnPeriod = cfg.period;
    w = -2*pi/cfg.period;
    speed = abs(w)*cfg.radius;
else
    validateattributes(cfg.speed,{'double'},{'scalar','real','positive','finite'},mfilename,'speed');
    speed = cfg.speed;
    w = -speed/cfg.radius;
    data.turnPeriod = 2*pi/abs(w);
end
assert(isscalar(cfg.turnSign) && ismember(cfg.turnSign,[-1 1]),'旋回方向は -1 または 1 です。');
w = cfg.turnSign*abs(w);
assert(abs(w)*dt<pi,'1ステップで半周以上回転します。刻みを小さくしてください。');
[~,~,g0] = thesis.Frames.earth(sin(lat0),h);
bank=cfg.rollDeg;
if cfg.coordinated, bank=rad2deg(atan2(speed*w,g0)); end
[roll,rollRate] = flightRoll(bank,tm);
[pitch,pitchRate] = flightRoll(cfg.pitchDeg,tm);
assert(all(abs(pitch)<pi/2),'ピッチ角は ±90° 未満に設定してください。');
cp=cos(pitch); sp=sin(pitch);
yaw = w*tm;
c = cos(yaw); s = sin(yaw);
cr = cos(roll); sr = sin(roll);
vn = speed*c; ve = speed*s;
% Solve the geodetic kinematics on a half-step grid independently from
% the estimator, whose position state is a quaternion.
lat = lat0+zeros(size(tm));
for k = 1:3
    [M,~,~] = thesis.Frames.earth(sin(lat),h);
    lat = lat0+cumtrapz(tm,vn./(M+h));
end
[M,N,g] = thesis.Frames.earth(sin(lat),h);
lonRate = ve./((N+h).*cos(lat));
lon = lon0+cumtrapz(tm,lonRate);
omega = 7.292115e-5;
wi = omega*[cos(lat) zeros(size(tm)) -sin(lat)];
wt = [ve./(N+h) -vn./(M+h) -lonRate.*sin(lat)];
v = [vn ve zeros(size(tm))];
dv = [-w*ve w*vn zeros(size(tm))];
fNed = dv+cross(2*wi+wt,v,2);
fNed(:,3) = fNed(:,3)-g;
fBody = turnToBody(fNed,c,s,cr,sr,cp,sp);
% Yaw is about NED down and roll is about body x. Include Earth and transport rates.
% 方位の回転軸はNEDの下向き、ロールの回転軸は機体の前方。地球自転と移動に伴う座標系の回転も含める。
navRate = wi+wt;
navRate(:,3) = navRate(:,3)+w;
% Inverse ZYX kinematics / 機体角速度にロール・ピッチの時間微分を含める
gyro = turnToBody(navRate,c,s,cr,sr,cp,sp)+[rollRate pitchRate.*cr -pitchRate.*sr];
ends = 1:2:numel(tm);
mids = [1,2:2:numel(tm)];
t = tm(ends);
n = numel(t);
data.truth = [t lat(ends) lon(ends) repmat(h,n,1) v(ends,:) ...
              atan2(sr(ends),cr(ends)) pitch(ends) atan2(s(ends),c(ends))];
% Always draw in the same order so paired model comparisons share noise.
rs = RandStream('mt19937ar','Seed',cfg.seed);
scale=cfg.imuFactor*cfg.noiseScale;
gpsScale=cfg.gpsFactor*cfg.noiseScale;
data.ideal=[t [0;repmat(dt,n-1,1)] fBody(mids,:) gyro(mids,:)];
white=scale/sqrt(dt)*[cfg.accelNoise*randn(rs,n,3) cfg.gyroNoise*randn(rs,n,3)];
data.white=[t white];
decay = exp(-cfg.gyroBeta*dt);
sd = cfg.gyroDrive*sqrt(-expm1(-2*cfg.gyroBeta*dt)/(2*cfg.gyroBeta));
drive = sd*randn(rs,n,3);
drive(1,:) = 0;
ra = RandStream('mt19937ar','Seed',mod(double(cfg.seed)+31891,2^32));
da = cfg.accelDrive*sqrt(-expm1(-2*cfg.accelBeta*dt)/(2*cfg.accelBeta))*randn(ra,n,3);
da(1,:)=0;
data.drive=[t scale*double(cfg.sensorModel==2)*[da drive]];
data.accelBias=filter(1,[1 -exp(-cfg.accelBeta*dt)],data.drive(:,2:4));
data.gyroBias=filter(1,[1 -decay],data.drive(:,5:7));
data.imu=[data.ideal(:,1:2),data.ideal(:,3:8)+white+[data.accelBias data.gyroBias]];
idx = (1:stride:n)';
fixT = t(idx);
nk = numel(idx);
sxy = cfg.gpsHorizontalRms/sqrt(2);
posNoise = randn(rs,nk,3).*[sxy sxy cfg.gpsHeightStd]*gpsScale;
trueFix = data.truth(idx,2:4);
[M,N,~] = thesis.Frames.earth(sin(trueFix(:,1)),h);
pos = trueFix+[posNoise(:,1)./(M+h) ...
               posNoise(:,2)./((N+h).*cos(trueFix(:,1))) posNoise(:,3)];
velNoise = randn(rs,nk,3).*[cfg.gpsSpeedStd cfg.gpsAngleStd cfg.gpsAngleStd]*gpsScale;
spd = speed+velNoise(:,1);
course = w*fixT+velNoise(:,2);
elev = velNoise(:,3);
vel = [spd.*cos(elev).*cos(course) spd.*cos(elev).*sin(course) -spd.*sin(elev)];
present = fixT<cfg.gpsOutage(1) | fixT>=cfg.gpsOutage(2);
assert(present(1),'The experiment needs a GNSS fix at initialization.');
idx = idx(present);
data.fix = [t zeros(n,7)];
data.fix(idx,2:8) = [ones(numel(idx),1) pos(present,:) vel(present,:)];
data.fix(1,2) = 2;  % consumed by initialization, never counted twice
qe = thesis.Frames.location(pos(1,1),pos(1,2));
qb0 = thesis.Frames.mul(thesis.Frames.rot([0;pitch(1);0]),thesis.Frames.rot([roll(1);0;0]));
data.x0 = [vel(1,:)';qe;pos(1,3);qb0;zeros(6,1)];
% P in the ECEF tangent space. Initial wander azimuth is defined as zero.
% GNSS lat/lon perturbations rotate the frame about east and polar axes.
east = [-sin(pos(1,2));cos(pos(1,2));0];
[m0,n0,~] = thesis.Frames.earth(sin(pos(1,1)),pos(1,3));
J = 6378137*[-east/(m0+pos(1,3)), ...
             [0;0;1]/((n0+pos(1,3))*cos(pos(1,1)))];
data.P0 = zeros(16);
data.P0(1:3,1:3) = diag([cfg.gpsSpeedStd, speed*cfg.gpsAngleStd, speed*cfg.gpsAngleStd].^2);
data.P0(4:6,4:6) = sxy^2*(J*J');
data.P0(7,7) = cfg.gpsHeightStd^2;
data.P0(8:10,8:10) = deg2rad(cfg.attStdDeg)^2*eye(3);
if cfg.estimateGyroBias
    data.P0(11:13,11:13) = eye(3)*cfg.filterDrive^2/(2*cfg.filterBeta);
end
if cfg.accelBias
    data.P0(14:16,14:16)=eye(3)*cfg.accelDrive^2/(2*cfg.accelBeta);
end
data.par = [cfg.accelNoise;cfg.gyroNoise;double(cfg.estimateGyroBias); ...
    cfg.filterBeta;cfg.filterDrive;sxy;cfg.gpsHeightStd;cfg.gpsSpeedStd;cfg.gpsAngleStd; ...
    double(cfg.paperF);double(cfg.accelBias);cfg.accelBeta;cfg.accelDrive;cfg.gyroBeta];
end

function b = turnToBody(g,c,s,cr,sr,cp,sp)
forward = c.*g(:,1)+s.*g(:,2);
right = -s.*g(:,1)+c.*g(:,2);
down = sp.*forward+cp.*g(:,3);
forward = cp.*forward-sp.*g(:,3);
b = [forward, cr.*right+sr.*down, -sr.*right+cr.*down];
end

function [angle,rate] = flightRoll(profile,t)
validateattributes(profile,{'double'},{'2d','real','finite','nonempty'},mfilename,'rollDeg');
rate = zeros(size(t));
if isscalar(profile)
    angle = repmat(deg2rad(profile),size(t));
    return
end
assert(size(profile,2)==2 && profile(1,1)==0 && all(diff(profile(:,1))>0), ...
    'ロール・ピッチは一定角 [deg]、または0秒から時刻が増加する [時刻(s), 角度(deg)] の表にしてください。');
times = profile(:,1);
angles = deg2rad(profile(:,2));
angle = repmat(angles(end),size(t));
% Join adjacent angles with a half cosine; the rate is zero at each knot.
% 隣接する指定角を余弦の半周期で結び、各指定時刻でロール角速度をゼロにする。
interval = discretize(t,[times;Inf]);
moving = t<times(end);
j = interval(moving);
span = times(j+1)-times(j);
phase = pi*(t(moving)-times(j))./span;
delta = angles(j+1)-angles(j);
angle(moving) = angles(j)+0.5*delta.*(1-cos(phase));
rate(moving) = 0.5*pi*delta.*sin(phase)./span;
end
