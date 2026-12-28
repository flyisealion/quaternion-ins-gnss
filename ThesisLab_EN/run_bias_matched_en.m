function result = run_bias_matched_en(seed,showPlots)
% Run Simulink with matched gyro model
c=thesis_config_en();
if nargin>=1 && ~isempty(seed),c.seed=seed;end
if nargin<2,showPlots=true;end
c.sensorModel=2;
c.estimateGyroBias=true;
c.filterBeta=c.gyroBeta;
c.filterDrive=c.gyroDrive;
result=run_thesis_en(c,showPlots);
end
