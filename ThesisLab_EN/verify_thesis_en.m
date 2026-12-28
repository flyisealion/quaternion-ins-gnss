function verify_thesis_en()
% Numerical acceptance tests
c=thesis_config_en();c.duration=120;c.noiseScale=0;
r=run_thesis_en(c,false);peak=max(hypot(r.insError(:,1),r.insError(:,2)));
assert(peak<0.02 && max(abs(r.insError(:,7:9)),[],'all')<1e-4);
assert(numel(r.nis)==120 && max(abs(r.fused(:,13:14)-1),[],'all')<1e-12);
fprintf('Ideal 120 s peak = %.9g m\n',peak)
c.duration=30;c.radius=200;c.speed=15;c.rollDeg=[0 0;5 -20;25 -20;30 0];c.pitchDeg=[0 3;5 8;25 8;30 3];
c.turnSign=1;c.gpsHz=5;c.gpsOutage=[10 20];
r=run_thesis_en(c,false);
assert(numel(r.nis)==100 && ~any(r.updateTime>=10 & r.updateTime<20) && any(r.updateTime==20));
assert(max(hypot(r.insError(:,1),r.insError(:,2)))<0.03 && max(abs(r.insError(:,7:9)),[],'all')<.002);
assert(abs(r.turnPeriod-2*pi*200/15)<1e-9);
assert(max(abs(rad2deg(r.truth(r.time==5,7:8))-[-20 8]))<1e-10);
fprintf('Bank and pitch profiles, 5 Hz GPS with outage, ideal peak = %.6g m\n',max(hypot(r.insError(:,1),r.insError(:,2))))
c.coordinated=true;c.pitchDeg=0;c.rollDeg=0;
s=thesis_scenario_en(c);[M,~,g]=thesisen.Frames.earth(sin(c.origin(1)),0);
v=c.speed;w=v/c.radius;O=7.292115e-5;phi=atan2(v*w,g);
b=thesisen.Frames.matrix(thesisen.Frames.rot([phi;0;0]));
assert(norm(s.imu(1,3:5)'-b'*[0;v*(w-2*O*sin(c.origin(1)));v^2/M-g])<1e-9);
assert(norm(s.imu(1,6:8)'-b'*[O*cos(c.origin(1));-v/M;w-O*sin(c.origin(1))])<1e-9);
c.duration=5;c.noiseScale=1;c.gpsFactor=0.8;c.imuFactor=1.2;
c.accelBias=true;c.accelDrive=1.5e-4;c.estimateGyroBias=true;c.filterDrive=c.gyroDrive;
c.paperF=false;
r=run_thesis_en(c,false);s=thesis_scenario_en(c);x=s.x0;P=s.P0;
for j=1:numel(r.time)
    u=s.imu(j,2:end)';
    P=thesisen.predictCov(x,P,u,s.par);x=thesisen.propagate(x,u,s.par);
    [x,P]=thesisen.correct(x,P,s.fix(j,2:end)',s.par);
    assert(norm(P-P','fro')<1e-10 && min(eig(P))>-1e-8);
    assert(norm(thesisen.Frames.output(x)-r.fused(j,:)')<1e-6);
end
assert(any(abs(r.fused(:,15:17))>0,'all'));
d=thesisen.Experiment.defaults();d.duration=3;d.speed=10;d.radius=90;d.rollDeg=-12;d.pitchDeg=6;
d.gyroNoise=0.003;d.gpsHorizontalRms=8;d.dt=.02;
m='INS_GNSS_ThesisLab_EN';b=[m '/Experiment settings'];
i=Simulink.SimulationInput(m);
i=i.setBlockParameter(b,'duration','3',b,'dt','0.02',b,'speed','10',b,'radius','90',b,'rollDeg','-12',b,'pitchDeg','6',b,'gyroNoise','0.003',b,'gpsHorizontalRms','8');
sim(i);u=evalin('base','thesisResultEN');q=run_thesis_en(d,false);
assert(numel(u.time)==151 && max(abs(q.fused-u.fused),[],'all')<1e-8);
assert(max(abs(q.imu-u.imu),[],'all')<1e-9 && numel(u.nis)==3);
fprintf('PASS: exact IMU, time-varying tilt, GPS outage, PSD, 16-state bias filter, mask and StopFcn.\n')
end
