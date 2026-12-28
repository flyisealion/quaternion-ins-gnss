function [runs,summary] = compare_thesis_en(seeds,c,folder)
% Paired simulations of chapter 4
if nargin<2 || isempty(c),c=thesis_config_en();end
if nargin<1 || isempty(seeds),seeds=c.seed;end
if nargin<3,folder=fullfile(fileparts(mfilename('fullpath')),'results','comparison');end
validateattributes(seeds,{'numeric'},{'nonempty','vector','integer','nonnegative','finite','<=',2^32-1});
assert(numel(unique(seeds))==numel(seeds),'Use distinct random seeds.');
if ~exist(folder,'dir'),mkdir(folder);end
labels=["M1_white";"M2_drift";"M2_sec432";"M2_matched"];
c.accelBias=false;c.accelDrive=0;
runs=table;
for i=1:numel(seeds)
    for k=1:4
        a=c;a.seed=seeds(i);a.sensorModel=min(2,k);a.estimateGyroBias=(k>=3);
        a.filterBeta=0.1;a.filterDrive=sqrt(0.00032);
        if k==4,a.filterBeta=a.gyroBeta;a.filterDrive=a.gyroDrive;end
        r=run_thesis_en(a,false);
        if k==1
            seedGPS=r.gps; seedTruth=r.truth;
            % Save observations from the same seed as the four solution histories.
            if i==1, gps=seedGPS; tr=seedTruth; t=r.time; end
        else
            assert(isequal(seedGPS,r.gps) && isequal(seedTruth,r.truth),'Truth or GPS differs across cases.');
        end
        if k==2,measure=r.imu;end
        if k>=3,assert(isequal(measure,r.imu),'IMU input differs across cases.');end
        row=r.metrics('INS_GPS',:);row.Properties.RowNames={};
        row=addvars(row,a.seed,labels(k),'Before',1,'NewVariableNames',{'Seed','Case'});
        row.GPS_m=r.metrics{'GPS','Horizontal_m'};row.INS_m=r.metrics{'INS','Horizontal_m'};
        row.NIS=r.meanNIS;row.Cover95=r.within95;row.Updates=numel(r.nis);
        row.GyroBias3D_radps=sqrt(mean(sum((r.fused(:,10:12)-r.trueGyroBias).^2,2)));
        if isempty(runs),runs=row;else,runs=[runs;row];end %#ok<AGROW>
        if i==1
            dist(:,k)=hypot(r.fusedError(:,1),r.fusedError(:,2)); %#ok<AGROW>
            ang(:,k)=r.fusedError(:,9); %#ok<AGROW>
            alt(:,k)=r.fusedError(:,3); %#ok<AGROW>
            vel(:,k)=vecnorm(r.fusedError(:,4:6),2,2); %#ok<AGROW>
            record(k).time=t;record(k).config=a;record(k).solution=r.fused; %#ok<AGROW>
            record(k).ins=r.ins;record(k).error=r.fusedError;record(k).nis=r.nis;
        end
    end
end
summary=table(labels,'VariableNames',{'Case'});
for name=["Horizontal_m","Height_m","Velocity3D_mps","Heading_deg","NIS"]
    v=reshape(runs.(name),4,[]);
    summary.("Mean_"+name)=mean(v,2);
    if numel(seeds)>1,summary.("SD_"+name)=std(v,0,2);end
end
writetable(runs,fullfile(folder,'runs.csv'));writetable(summary,fullfile(folder,'summary.csv'));
save(fullfile(folder,'firstSeed.mat'),'record','tr','gps','seeds','c','labels')
f=figure('Color','w','Name','Chapter 4','NumberTitle','off','Position',[50 50 1130 715],'Visible','off');
cleanup=onCleanup(@() close(f));
tiledlayout(2,2,'Padding','compact','TileSpacing','compact');
titles={'Horizontal position error  [m]','Height error  [m]','Velocity error magnitude  [m/s]','Heading error  [deg]'};
Y={dist,alt,vel,ang};sel=1:max(1,round(.2/c.dt)):numel(t);
for j=1:4
    ax=nexttile; colororder(ax,[.16 .42 .78;.85 .32 .08;.51 .26 .68;.00 .52 .41]);
    plot(t(sel),Y{j}(sel,:),'LineWidth',1);grid on;box off;title(titles{j});xlabel('Time  [s]');
    if j==1,lg=legend({'Model 1','Model 2','Model 2 + Sec. 4.3.2','Model 2 + matched parameters'},'NumColumns',4);lg.Layout.Tile='south';end
end
sgtitle(sprintf('INS/GPS   |   Chapter 4 comparison     R = %g m     V = %.3f m/s     seed = %d',c.radius,2*pi*c.radius/r.turnPeriod,seeds(1)));
exportgraphics(f,fullfile(folder,'comparison.png'),'Resolution',155);
disp(summary)
end
