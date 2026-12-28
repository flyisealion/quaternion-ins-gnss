function stats = allan_thesis_en(c,folder)
% Chapter 4 stationary test
if nargin<1 || isempty(c),c=thesis_config_en();end
if nargin<2,folder=fullfile(fileparts(mfilename('fullpath')),'results','stationary');end
if ~exist(folder,'dir'),mkdir(folder);end
dt=c.dt; n=round(3600/dt);
assert(dt>0 && dt<=1 && c.gyroBeta>0 && c.gyroDrive>=0);
rs=RandStream('mt19937ar','Seed',c.seed);
amp=c.noiseScale*c.imuFactor;
white=amp*c.gyroNoise/sqrt(dt)*randn(rs,n,1);
rho=exp(-c.gyroBeta*dt);
varB=(amp*c.gyroDrive)^2/(2*c.gyroBeta);
drive=sqrt(varB*(-expm1(-2*c.gyroBeta*dt)))*randn(rs,n,1);
drive(1)=sqrt(varB)*randn(rs);
b=filter(1,[1 -rho],drive);
y=[white white+b];
% Non-overlapping windows
m=unique(round(logspace(0,log10(100/dt),53)))';
tau=m*dt;adev=zeros(numel(m),2);theory=zeros(numel(m),2);
for k=1:numel(m)
    q=m(k); groups=floor(n/q);
    avg=reshape(mean(reshape(y(1:q*groups,:),q,groups,2),1),groups,2);
    adev(k,:)=sqrt(mean(diff(avg,1,1).^2,1)/2);
    % OU mean variance and lag-one covariance
    j=1:q-1;
    A=varB*(q+2*sum((q-j).*rho.^j))/q^2;
    B=varB*rho*(sum(rho.^(0:q-1))/q)^2;
    W=(amp*c.gyroNoise)^2/tau(k);
    theory(k,:)=[sqrt(W),sqrt(max(0,W+A-B))];
end
stats=table(tau,adev(:,1),adev(:,2),theory(:,1),theory(:,2), ...
    'VariableNames',{'tau_s','white_radps','drift_radps','expected_white_radps','expected_drift_radps'});
writetable(stats,fullfile(folder,'allan.csv'));
f=figure('Color','w','Visible','off','Position',[120 100 870 500]);cleanup=onCleanup(@() close(f));
ax=axes(f);colororder(ax,[.13 .34 .66;.02 .54 .45;.13 .34 .66;.02 .54 .45]);
loglog(tau,adev,'o','MarkerSize',4);hold on; loglog(tau,theory,'-','LineWidth',1.5);
grid on;box off;
title(sprintf('Stationary gyro   |   1 hour, %g Hz, one axis    seed = %d',1/dt,c.seed));
xlabel('Averaging time  \tau  [s]');ylabel('Allan deviation  [rad/s]');
legend('Model 1 simulation','Model 2 simulation','White noise theory','White noise and drift theory','Location','southwest');
exportgraphics(f,fullfile(folder,'allan.png'),'Resolution',145);
end
