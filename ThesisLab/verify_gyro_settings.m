function verify_gyro_settings()
% Simulate changes to the mask, including InitFcn and StopFcn.
% 設定マスクから1項目ずつ変え、実際のIMU入力と推定結果を照合する。
model='INS_GNSS_ThesisLab';
load_system(model);
block=[model '/Experiment settings'];
% Each row starts with the same trajectory, GPS, seed and white noise.
% 毎回同じ軌道・GPS・乱数系列を使用。モデルに保存した値を上書きしない。
rows={'0.016','8e-5','0.016','0.00008';
      '0.1','8e-5','0.016','0.00008';
      '0.016','0.00016','0.016','0.00008';
      '0.016','8e-5','0.1','0.00008';
      '0.016','8e-5','0.016','sqrt(0.00032)';
      '0.016','8e-5','0.1','sqrt(0.00032)';
      '0.016','8e-5','0.016','0.00008'};
expect=[.016 8e-5 .016 8e-5;.1 8e-5 .016 8e-5;.016 16e-5 .016 8e-5; ...
    .016 8e-5 .1 8e-5;.016 8e-5 .016 sqrt(.00032);.016 8e-5 .1 sqrt(.00032);.016 8e-5 .016 8e-5];
for k=1:size(rows,1)
    in=Simulink.SimulationInput(model);
    in=in.setBlockParameter(block,'duration','12',block,'seed','2007', ...
        block,'sensorModel','2',block,'estimateGyroBias','on', ...
        block,'gyroBeta',rows{k,1},block,'gyroDrive',rows{k,2}, ...
        block,'filterBeta',rows{k,3},block,'filterDrive',rows{k,4});
    sim(in);
    r=evalin('base','thesisResult'); c=r.config;
    actual=[c.gyroBeta c.gyroDrive c.filterBeta c.filterDrive];
    assert(all(abs(actual-expect(k,:))<1e-14) && numel(r.nis)==12);
    assert(c.sensorModel==2 && c.estimateGyroBias);
    assert(max(abs(r.posteriorStd(1,11:13)-actual(4)/sqrt(2*actual(3))))<1e-12);
    if k==1,base=r;continue;end
    assert(isequal(r.gps,base.gps) && isequal(r.truth,base.truth));
    imuDelta=max(abs(r.imu-base.imu),[],'all');
    navDelta=max(abs(r.fused-base.fused),[],'all');
    if k==2 || k==3
        assert(imuDelta>1e-9 && navDelta>1e-9);
        assert(isequal(r.imu(:,1:3),base.imu(:,1:3)));
        if k==3,assert(max(abs(r.trueGyroBias-2*base.trueGyroBias),[],'all')<1e-12);end
    elseif k==7
        assert(imuDelta==0 && navDelta<1e-10);
    else
        assert(imuDelta==0 && navDelta>1e-9);
        assert(isequal(r.trueGyroBias,base.trueGyroBias) && isequal(r.ins,base.ins));
    end
    fprintf('Case %d, max IMU difference %.6g, max navigation difference %.6g\n',k,imuDelta,navDelta);
end
fprintf('PASS: four independent gyro parameters, matched restore, mask, plots and StopFcn.\n');
end
