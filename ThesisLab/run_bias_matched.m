function result = run_bias_matched(seed,showPlots)
% Run Simulink with matched gyro model / センサモデル2の特性に推定係数を合わせる。
% run_bias_matched() は既存のモデルとマスクの保存値を変更しない。
c=thesis_config();
if nargin>=1 && ~isempty(seed),c.seed=seed;end
if nargin<2,showPlots=true;end
c.sensorModel=2;
c.estimateGyroBias=true;
c.filterBeta=c.gyroBeta;
c.filterDrive=c.gyroDrive;
result=run_thesis(c,showPlots);
end
