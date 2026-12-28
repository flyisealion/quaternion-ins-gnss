function result = evaluateRun(out,cfg,data,showPlots)
t = out.truth.Time(:);
truth = samples(out.truth);
ins = samples(out.ins);
fused = samples(out.fused);
gps = samples(out.gps);
imu = samples(out.imu);
audit = samples(out.updates);
updates=audit(:,1:2);
assert(max(abs(imu-data.imu(1:numel(t),2:8)),[],'all')<1e-9,'The simulated IMU differs from the independent reference.');
assert(~isempty(t) && numel(t)<=size(data.truth,1) && max(abs(t-data.truth(1:numel(t),1)))<1e-8, ...
    'Logged solution times differ from scenario times.');
valid = gps(:,1)>0;
assert(isequal(updates(:,1)>0,gps(:,1)==1),'Unexpected GNSS update timing.');
assert(all(isfinite([fused(:);ins(:);updates(:)])),'Non-finite navigation output.');
errIns = errors(ins,truth);
errFused = errors(fused,truth);
errGps = errors([gps(valid,2:7) nan(nnz(valid),3)],truth(valid,:));
metrics = array2table([rmsMetrics(errGps);rmsMetrics(errIns(valid,:)); ...
    rmsMetrics(errFused(valid,:))],'RowNames',{'GPS','INS','INS_GPS'}, ...
    'VariableNames',{'Horizontal_m','Height_m','Velocity3D_mps','Roll_deg','Pitch_deg','Heading_deg'});
result = struct('config',cfg,'time',t,'turnPeriod',data.turnPeriod,'imu',imu(:,2:7), ...
    'truth',truth,'ins',ins,'fused',fused,'gps',gps, ...
    'updates',updates,'trueGyroBias',data.gyroBias(1:numel(t),:),'insError',errIns, ...
    'fusedError',errFused,'metrics',metrics);
use=updates(:,1)>0;
result.innovation=audit(use,3:8);
result.innovationStd=audit(use,9:14);
result.posteriorStd=audit(:,15:30);
result.updateTime=t(use);
result.nis=updates(use,2);
result.trueAccelBias=data.accelBias(1:numel(t),:);
result.idealIMU=data.ideal(1:numel(t),3:8);
result.allRMSE=array2table([rmsMetrics(errIns);rmsMetrics(errFused)],'RowNames',{'INS','INS_GPS'}, ...
    'VariableNames',metrics.Properties.VariableNames);
result.meanNIS=mean(result.nis);
result.within95=mean(result.nis>=1.237344 & result.nis<=14.449375);
fprintf('GPS-epoch RMSE (%d fixes including initialization, %d filter updates)\n', ...
    nnz(valid),nnz(updates(:,1)));
disp(metrics);
if showPlots
    thesisen.plotResults(result);
end
end

function a = samples(ts)
if ts.IsTimeFirst
    a = reshape(ts.Data,numel(ts.Time),[]);
else
    a = reshape(ts.Data,[],numel(ts.Time))';
end
end

function e = errors(y,truth)
e = y(:,1:9)-truth;
[e(:,1),e(:,2)] = thesisen.offsetNE(y(:,1),y(:,2),truth(:,1),truth(:,2),truth(:,3));
e(:,7:9) = rad2deg(atan2(sin(e(:,7:9)),cos(e(:,7:9))));
end

function v = rmsMetrics(e)
v = sqrt(mean([sum(e(:,1:2).^2,2),e(:,3).^2,sum(e(:,4:6).^2,2),e(:,7:9).^2],1));
end
