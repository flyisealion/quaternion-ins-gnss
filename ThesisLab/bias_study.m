function runs = bias_study(group,seeds,folder)
% Paired replays of the actual block functions / 第4章のブロック関数を同一入力で再生
% bias_study("factors"); bias_study("fixed"); bias_study("sensor"); bias_study("discrete");
% bias_study("validation"); bias_study("decimal"); bias_study("heading");
if nargin<1, group="factors"; end
group=string(group);
if nargin<2 || isempty(seeds)
    seeds=2007:2009;
    if any(group==["validation","heading","decimal"]),seeds=3001:3012;end
end
if nargin<3,folder=fullfile(fileparts(mfilename('fullpath')),'results','bias');end
if ~isfolder(folder),mkdir(folder);end
validateattributes(seeds,{'numeric'},{'nonempty','vector','integer','nonnegative','finite','<=',2^32-1});
assert(numel(unique(seeds))==numel(seeds));
c=thesis_config(); c.sensorModel=2; c.estimateGyroBias=true;
if group=="sensor", c.gyroDrive=8e-4; end
L=c.gyroBeta; H=.1; s=c.gyroDrive; h=sqrt(.00032);
p=s^2/(2*L); q=h^2/(2*H);
% Each row sets estimation, beta, sqrt(N), per-axis P0, paper F.
% 各行は推定の有無、β、√N、初期バイアス分散（1軸）、論文のF近似。
labels=["off","sec432","matched","betaOnly","driveOnly","smallP","largeP","zeroP","decimal","ellipsoid","matchedZeroP"];
options=[0 H h 0 1;1 H h q 1;1 L s p 1;1 L h h^2/(2*L) 1;1 H s s^2/(2*H) 1; ...
    1 H h p 1;1 L s q 1;1 H h 0 1;1 H .00032 .00032^2/(2*H) 1;1 H h q 0;1 L s 0 1];
switch group
    case "factors",cases=1:numel(labels);
    case "fixed"
        % Compare each beta and drive combination at a common starting variance.
        % 初期分散をそれぞれ固定し、β と √N の全組合せを補完する。
        labels=["slowHighSmall","fastLowSmall","slowHighLarge","fastLowLarge"];
        options=[1 L h p 1;1 H s p 1;1 L h q 1;1 H s q 1];
        cases=1:4;
    case "validation",cases=[1 3 11];
    case "decimal",cases=9;
    case "sensor",cases=[1 2 3 9];
    case "discrete"
        labels=["eulerSec","eulerMatched","stepBiasLarge","stepBiasSmall"];
        options=[1 H h q 1;1 L s p 1;1 H h q 1;1 H h p 1];cases=1:4;
    case "heading"
        labels="heading2deg"; options=[1 L s p 1]; cases=1;
    otherwise,error('Unknown study group.');
end
runs=table;
for seed=seeds(:)'
    c.seed=seed; d=thesis_scenario(c);
    measured=[];
    if group=="heading"
        % Additional independent, synthetic heading sensor, 1 Hz. No reuse of GPS velocity.
        % GPS速度とは独立に、機首方位の模擬観測を1 Hzで生成する。初期時刻は使わない。
        stream=RandStream('mt19937ar','Seed',mod(double(seed)+82003,2^32));
        angle=d.truth(d.fix(:,2)>0,10);
        measured=angle+deg2rad(2)*randn(stream,size(angle));
    end
    for k=cases
        start=tic;
        [row,trace]=replay(d,options(k,:),measured,group=="discrete",startsWith(labels(k),"stepBias"));
        row=addvars(row,seed,labels(k),c.gyroDrive,'Before',1,'NewVariableNames',{'Seed','Case','SensorDrive'});
        if isempty(runs),runs=row;else,runs=[runs;row];end %#ok<AGROW>
        if group=="factors" && seed==2007
            writetable(trace,fullfile(folder,"trace_"+labels(k)+".csv"));
        end
        writetable(runs,fullfile(folder,group+".csv"));
        fprintf('%d %-14s H %.4f V %.4f Yaw %.4f (%.1f s)\n',seed,labels(k), ...
            row.Horizontal_m,row.Velocity3D_mps,row.Heading_deg,toc(start));
    end
end
end

function [row,trace]=replay(d,opt,measured,euler,stepBias)
x=d.x0; P=d.P0; P(11:13,11:13)=opt(4)*eye(3);
par=d.par; par(3:5)=opt(1:3)';par(10)=opt(5);
idx=find(d.fix(:,2)>0); n=numel(idx); assert(numel(idx)==601 && idx(1)==1);
y=zeros(n,17);y(1,:)=thesis.Frames.output(x)';
pre=zeros(n,1);pre(1)=y(1,9);
diagLog=zeros(n,4);diagLog(1,:)=[NaN sqrt(P(10,10)) sqrt(P(13,13)) 0];
biasSum=0; imu=d.imu; fixes=d.fix; bg=d.gyroBias;
j=1;
for i=2:size(imu,1)
    u=imu(i,2:8)';
    if euler
        % (2.5.4)-(2.5.5) with Q_sample = Q_continuous / dt.
        % 前進オイラーの比較。stepBiasはバイアスだけを標本分散と仮定する感度試験。
        [~,F,Q]=thesis.predictCov(x,P,u,par);
        dt=u(1);Phi=eye(16)+dt*F;
        if stepBias,Q(11:13,11:13)=Q(11:13,11:13)*dt;end
        P=Phi*P*Phi'+dt*Q;
        P=(P+P')/2;
    else
        P=thesis.predictCov(x,P,u,par);
    end
    x=thesis.propagate(x,u,par);
    if fixes(i,2)==1
        j=j+1;
        b=thesis.Frames.output(x);pre(j)=b(9);
        [x,P,stats]=thesis.correct(x,P,fixes(i,2:8)',par);
        if ~isempty(measured)
            [x,P]=bias_heading_fix(x,P,measured(j),deg2rad(2));
        end
        y(j,:)=thesis.Frames.output(x)';
        diagLog(j,:)=[stats(2) sqrt(P(10,10)) sqrt(P(13,13)) x(15)-b(12)];
    end
    biasSum=biasSum+sum((x(13:15)-bg(i,:)').^2);
end
assert(j==n && all(isfinite(y),'all'));
tr=d.truth(idx,2:10);e=y(:,1:9)-tr;
[e(:,1),e(:,2)]=thesis.offsetNE(y(:,1),y(:,2),tr(:,1),tr(:,2),tr(:,3));
wrap=@(z) rad2deg(atan2(sin(z),cos(z)));
e(:,7:9)=wrap(e(:,7:9));
jump=wrap(y(:,9)-pre);
drift=[0;wrap(pre(2:end)-y(1:end-1,9)-diff(tr(:,9)))];
assert(max(abs(wrap(deg2rad(diff(e(:,9))-jump(2:end)-drift(2:end)))))<1e-9);
t=d.truth(idx,1);
trace=array2table([t hypot(e(:,1),e(:,2)) e(:,3) vecnorm(e(:,4:6),2,2) e(:,7:9) ...
    wrap(pre-tr(:,9)) jump drift bg(idx,3) y(:,12) diagLog(:,1) rad2deg(diagLog(:,2)) diagLog(:,3:4)], ...
    'VariableNames',{'Time_s','Horizontal_m','Height_m','Velocity3D_mps','Roll_deg','Pitch_deg','Heading_deg',...
    'PriorHeading_deg','Correction_deg','PropagationError_deg','TrueZ_radps','EstimatedZ_radps', ...
    'NIS','DownRotationStd_deg','ZBiasStd_radps','CorrectionZ_radps'});
rms0=@(z) sqrt(mean(z.^2,1));
row=array2table([opt rms0(trace{:,2:7}) mean(trace.NIS(2:end)) sqrt(biasSum/size(imu,1)) ...
    rms0([jump(2:end) drift(2:end)]) rms0(y(:,12)-bg(idx,3)) max(abs(jump))], ...
    'VariableNames',{'Estimate','Beta','FilterDrive','BiasP0','PaperF','Horizontal_m','Height_m', ...
    'Velocity3D_mps','Roll_deg','Pitch_deg','Heading_deg','NIS','GyroBias3D_radps', ...
    'CorrectionRMS_deg','PropagationRMS_deg','ZBiasRMSE_radps','MaxCorrection_deg'});
end
