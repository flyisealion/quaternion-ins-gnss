function plot_thesis_turn_en(folder)
% Compare figure 4.6 to 4.14
if nargin==0,folder=fullfile(fileparts(mfilename('fullpath')),'results','comparison');end
s=load(fullfile(folder,'firstSeed.mat'));
t=s.record(1).time; tr=s.tr; g=s.gps; origin=tr(1,1:3);
if isempty(s.c.speed),period=s.c.period;else,period=2*pi*s.c.radius/s.c.speed;end
first=t<=period; allT=true(size(t)); gps=g(:,1)>0;
f=figure('Color','w','Position',[40 40 1130 740],'Visible','off');
cleanup=onCleanup(@() close(f));
tiledlayout(2,3,'TileSpacing','compact','Padding','compact');
C=[.09 .36 .70;.84 .28 .06;.54 .28 .68;.0 .5 .40];
titles={'First turn  |  INS only','Full run  |  INS/GPS','Full run  |  Bias estimation'};
pairs={1:2,1:2,2:4};
for j=1:3
    mask=allT;if j==1,mask=first;end
    ax=nexttile(j);hold(ax,'on');
    if j==2,curve(g(:,2:4),gps,origin,[.72 .76 .8],'GPS','.');end
    for k=pairs{j}
        a=s.record(k).solution;if j==1,a=s.record(k).ins;end
        curve(a,mask,origin,C(k,:),char(s.labels(k)),'-');
    end
    curve(tr,mask,origin,[.08 .14 .2],'Truth','--');
    axis equal;grid on;title(titles{j});xlabel('East  [m]');ylabel('North  [m]');
    legend('Location','southoutside','Interpreter','none','NumColumns',2,'FontSize',8);
    ax=nexttile(j+3);hold(ax,'on');
    if j==2,plot(t(gps),g(gps,4),'.','Color',[.72 .76 .8]);end
    for k=pairs{j}
        a=s.record(k).solution;if j==1,a=s.record(k).ins;end
        plot(t(mask),a(mask,3),'Color',C(k,:),'LineWidth',1.05);
    end
    plot(t(mask),tr(mask,3),'--','Color',[.08 .14 .2],'LineWidth',1.3);
    grid on;box off;axis tight;xlabel('Time  [s]');ylabel('Height  [m]');
end
sgtitle(sprintf('Chapter 4    Position and height    |    Radius %g m    Period %.2f s    seed = %d',s.c.radius,period,s.seeds(1)));
exportgraphics(f,fullfile(folder,'turn.png'),'Resolution',144);
end
function curve(y,mask,org,col,lbl,style)
[n,e]=thesisen.offsetNE(y(mask,1),y(mask,2),org(1),org(2),org(3));
plot(e,n,style,'Color',col,'DisplayName',lbl,'LineWidth',1.05);
end
