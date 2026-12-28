function plotResults(r)
t = r.time; tr = r.truth;
valid = r.gps(:,1)>0;
origin = tr(1,1:3);
xy = localXY(tr,origin);
xyI = localXY(r.ins,origin);
xyF = localXY(r.fused,origin);
xyG = localXY(r.gps(valid,2:4),origin);
resultFigure('Horizontal turn',[80 80 960 560]);
tiledlayout(2,2,'TileSpacing','compact');
first = t<=r.turnPeriod;
nexttile; plot(xyI(first,2),xyI(first,1),'--',xy(first,2),xy(first,1),'k', ...
    xyF(first,2),xyF(first,1)); axis equal; grid on;
title('First revolution'); xlabel('East (m)'); ylabel('North (m)'); legend('INS','Truth','INS/GPS');
nexttile; plot(xyG(:,2),xyG(:,1),'.','Color',[.7 .7 .7]); hold on;
plot(xy(:,2),xy(:,1),'k',xyF(:,2),xyF(:,1)); axis equal; grid on;
title('Full trajectory'); xlabel('East (m)'); ylabel('North (m)'); legend('GPS','Truth','INS/GPS');
nexttile; semilogy(t,max(hypot(r.insError(:,1),r.insError(:,2)),1e-8),'--', ...
    t,max(hypot(r.fusedError(:,1),r.fusedError(:,2)),1e-8)); grid on;
xlabel('Time (s)'); ylabel('Horizontal error (m)'); legend('INS','INS/GPS');
nexttile; plot(t(valid),r.gps(valid,4),'.','Color',[.7 .7 .7]); hold on;
plot(t,tr(:,3),'k',t,r.fused(:,3)); grid on;
xlabel('Time (s)'); ylabel('Height (m)'); legend('GPS','Truth','INS/GPS');
resultFigure('Velocity and attitude',[100 90 960 640]);
tiledlayout(3,2,'TileSpacing','compact');
vel = {'North','East','Down'}; att = {'Roll','Pitch','Heading'};
for j = 1:3
    nexttile; plot(t,tr(:,3+j),'k',t,r.fused(:,3+j)); grid on;
    xlabel('Time (s)'); ylabel([vel{j} ' (m/s)']); legend('Truth','INS/GPS');
    nexttile; plot(t,rad2deg(tr(:,6+j)),'k',t,rad2deg(r.fused(:,6+j))); grid on;
    xlabel('Time (s)'); ylabel([att{j} ' (deg)']); legend('Truth','INS/GPS');
end
resultFigure('IMU measurements',[120 100 900 560]);
tiledlayout(2,1,'TileSpacing','compact');
nexttile; plot(t,r.imu(:,1:3)); grid on; title('Accelerometer');
xlabel('Time (s)'); ylabel('Specific force (m/s²)'); legend('X','Y','Z');
nexttile; plot(t,r.imu(:,4:6)); grid on; title('Gyroscope');
xlabel('Time (s)'); ylabel('Angular rate (rad/s)'); legend('X','Y','Z');
resultFigure('Filter diagnostics',[135 110 990 610]);
tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
% Keep the two settings with the results
c=r.config;
sensor=sprintf('Sensor   β = %.6g   √N = %.6g',c.gyroBeta,c.gyroDrive);
estimator=sprintf('Filter   β = %.6g   √N = %.6g',c.filterBeta,c.filterDrive);
if c.sensorModel==1,sensor='Sensor   White noise only';end
if ~c.estimateGyroBias,estimator='Filter   Bias estimation off';end
sgtitle([sensor '      |      ' estimator],'Interpreter','none','FontSize',12);
nexttile;plot(r.updateTime,r.nis,'.','Color',[0 .42 .46]);hold on;
yline(6,'k--');yline(1.237344,'r:');yline(14.449375,'r:');grid on;
title(sprintf('NIS   |   Mean %.2f   /   In 95%% interval %.1f%%',r.meanNIS,100*r.within95));xlabel('Time (s)');
nexttile;plot(r.updateTime,r.innovation(:,4:6)./max(r.innovationStd(:,4:6),eps),'.');grid on;
title('Standardized position residuals');legend('N','E','Height');xlabel('Time (s)');
nexttile;plot(t,1e3*(r.fused(:,10:12)-r.trueGyroBias));grid on;title('Gyro bias estimation error');ylabel('mrad/s');xlabel('Time (s)');legend('X','Y','Z');
nexttile;plot(t,1e3*r.posteriorStd(:,11:13));grid on;title('Posterior gyro bias standard deviation');ylabel('mrad/s');xlabel('Time (s)');legend('X','Y','Z');
end

function xy = localXY(y,origin)
[north,east] = thesisen.offsetNE(y(:,1),y(:,2),origin(1),origin(2),origin(3));
xy = [north east];
end

function resultFigure(label,pos)
tag = ['INS_GNSS_ThesisLab_EN.' matlab.lang.makeValidName(label)];
fig = findall(groot,'Type','figure','Tag',tag);
if isempty(fig)
    fig = figure('Name',['ThesisLab EN | ' label],'NumberTitle','off','Tag',tag, ...
        'Position',pos,'Color','w');
else
    clf(fig);
    set(groot,'CurrentFigure',fig);
end
end
