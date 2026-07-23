function postprocess_results
% Recreate the paper's simulation plots from the CarSim/Simulink runs.

here = fileparts(mfilename('fullpath'));
root = fileparts(here);
matDir = fullfile(root,'04_联仿数据','MAT');
csvDir = fullfile(root,'04_联仿数据','CSV');
pngDir = fullfile(root,'05_仿真图','PNG');
pdfDir = fullfile(root,'05_仿真图','PDF');
for d = {csvDir,pngDir,pdfDir}
    if ~exist(d{1},'dir'), mkdir(d{1}); end
end

set(groot,'defaultAxesFontName','Microsoft YaHei', ...
    'defaultTextFontName','Microsoft YaHei', ...
    'defaultAxesFontSize',10,'defaultLineLineWidth',1.45);

A = loadCase(fullfile(matDir,'Paper4WID4WIS_DLC_A.mat'),1,'策略 A：无约束');
B = loadCase(fullfile(matDir,'Paper4WID4WIS_DLC_B.mat'),1,'策略 B：转向约束');
C = loadCase(fullfile(matDir,'Paper4WID4WIS_DLC_C.mat'),1,'策略 C：复合控制');
O = loadCase(fullfile(matDir,'Paper4WID4WIS_OVT_C.mat'),2,'超车：复合控制');

writeCaseCsv(A,csvDir,'DLC_A');
writeCaseCsv(B,csvDir,'DLC_B');
writeCaseCsv(C,csvDir,'DLC_C');
writeCaseCsv(O,csvDir,'OVT_C');

metrics = table( ...
    string({A.label;B.label;C.label;O.label}), ...
    [max(abs(A.ey));max(abs(B.ey));max(abs(C.ey));max(abs(O.ey))], ...
    [rms(A.ey);rms(B.ey);rms(C.ey);rms(O.ey)], ...
    [max(abs(A.epsi));max(abs(B.epsi));max(abs(C.epsi));max(abs(O.epsi))], ...
    [max(abs(A.z(:,6)));max(abs(B.z(:,6)));max(abs(C.z(:,6)));max(abs(O.z(:,6)))], ...
    [max(abs(A.z(:,7)));max(abs(B.z(:,7)));max(abs(C.z(:,7)));max(abs(O.z(:,7)))], ...
    [min(A.z(:,4))/3.6;min(B.z(:,4))/3.6;min(C.z(:,4))/3.6;min(O.z(:,4))/3.6], ...
    [max(A.z(:,4))/3.6;max(B.z(:,4))/3.6;max(C.z(:,4))/3.6;max(O.z(:,4))/3.6], ...
    'VariableNames',{'Case','MaxAbsEy_m','RmsEy_m','MaxAbsHeadingError_deg', ...
    'MaxAbsBeta_deg','MaxAbsYawRate_deg_s','MinSpeed_m_s','MaxSpeed_m_s'});
writetable(metrics,fullfile(csvDir,'复现指标汇总.csv'));

cols = [0.13 0.45 0.78; 0.90 0.42 0.12; 0.24 0.64 0.36];

% Figures 4-5: analytical phase-plane envelopes, plus the reproduced trace.
th = linspace(0,2*pi,500);
f = newFigure(); hold on
speeds = [15 20 25];
for k=1:numel(speeds)
    betaLim = (2.4+7.5*0.35)*(20/speeds(k))^0.35;
    rLim = rad2deg(0.35*9.81/speeds(k));
    plot(betaLim*cos(th),rLim*sin(th),'Color',cols(k,:));
end
xline(0,':'); yline(0,':'); grid on; box on
xlabel('质心侧偏角 \beta (deg)'); ylabel('横摆角速度 r (deg/s)');
legend('15 m/s','20 m/s','25 m/s','Location','best');
title('不同车速下的相平面稳定边界（\mu=0.35）');
saveFigure(f,4,'不同车速相平面',pngDir,pdfDir);

f = newFigure(); hold on
mus = [0.20 0.35 0.60];
for k=1:numel(mus)
    betaLim = 2.4+7.5*mus(k);
    rLim = rad2deg(mus(k)*9.81/20);
    plot(betaLim*cos(th),rLim*sin(th),'Color',cols(k,:));
end
plot(C.z(:,6),C.z(:,7),'k-','LineWidth',1.0);
grid on; box on; xlabel('质心侧偏角 \beta (deg)'); ylabel('横摆角速度 r (deg/s)');
legend('\mu=0.20','\mu=0.35','\mu=0.60','联仿轨迹（策略 C）','Location','best');
title('不同附着系数下的相平面稳定边界');
saveFigure(f,5,'不同附着系数相平面',pngDir,pdfDir);

% Figure 6: parameter sweep of the admissible axle steering difference.
f = newFigure(); hold on
vKmh = linspace(20,100,240); v = vKmh/3.6;
for k=1:numel(mus)
    dDiff = 16*(v/20).^1.25*(0.35/mus(k)).^0.65;
    dDiff = min(dDiff,38);
    plot(vKmh,dDiff,'Color',cols(k,:));
end
grid on; box on; xlabel('车速 (km/h)'); ylabel('前后轴最大转角差 (deg)');
legend('\mu=0.20','\mu=0.35','\mu=0.60','Location','northwest');
title('车速与附着系数对前后轴最大转角差的影响');
saveFigure(f,6,'最大前后轮转角差',pngDir,pdfDir);

% Figure 9: reference DLC path.
f = newFigure(); x = linspace(0,150,900); [yr,~,~]=referencePath(x,1);
plot(x,yr,'k','LineWidth',1.8); grid on; box on
xlabel('纵向位置 X (m)'); ylabel('横向位置 Y (m)'); title('双移线参考轨迹');
saveFigure(f,9,'双移线参考轨迹',pngDir,pdfDir);

% Figures 10-13: tire lateral force actual versus linear+saturation estimate.
wheelNames = {'左前轮','右前轮','左后轮','右后轮'};
for j=1:4
    alpha = deg2rad(C.z(:,23+j));
    if j<=2, ca=40500; else, ca=28000; end
    fyEst = -ca*alpha;
    lim = 0.35*C.z(:,15+j);
    fyEst = max(min(fyEst,lim),-lim);
    f = newFigure();
    plot(C.t,C.z(:,11+j)/1000,'Color',cols(1,:)); hold on
    plot(C.t,fyEst/1000,'--','Color',cols(2,:));
    grid on; box on; xlabel('时间 (s)'); ylabel('侧向力 (kN)');
    legend('CarSim 实际值','线性轮胎+附着饱和估计','Location','best');
    title([wheelNames{j} '侧向力对比']);
    saveFigure(f,9+j,[wheelNames{j} '侧向力'],pngDir,pdfDir);
end

% Figures 14-17: vertical load actual versus quasi-static transfer estimate.
fzEst = estimateLoads(C.z);
for j=1:4
    f = newFigure();
    plot(C.t,C.z(:,15+j)/1000,'Color',cols(1,:)); hold on
    plot(C.t,fzEst(:,j)/1000,'--','Color',cols(2,:));
    grid on; box on; xlabel('时间 (s)'); ylabel('垂向载荷 (kN)');
    legend('CarSim 实际值','准静态载荷转移估计','Location','best');
    title([wheelNames{j} '垂向载荷对比']);
    saveFigure(f,13+j,[wheelNames{j} '垂向载荷'],pngDir,pdfDir);
end

% Figures 18-24: three-strategy DLC comparisons.
threePlot(18,'三种策略横向跟踪误差','横向误差 e_y (m)',A.t,A.ey,B.t,B.ey,C.t,C.ey,A,B,C,cols,pngDir,pdfDir);
threePlot(19,'三种策略航向角误差','航向角误差 e_\psi (deg)',A.t,A.epsi,B.t,B.epsi,C.t,C.epsi,A,B,C,cols,pngDir,pdfDir);
threePlot(20,'三种策略质心侧偏角','质心侧偏角 \beta (deg)',A.t,A.z(:,6),B.t,B.z(:,6),C.t,C.z(:,6),A,B,C,cols,pngDir,pdfDir);
threePlot(21,'三种策略横摆角速度','横摆角速度 r (deg/s)',A.t,A.z(:,7),B.t,B.z(:,7),C.t,C.z(:,7),A,B,C,cols,pngDir,pdfDir);
threePlot(22,'三种策略前轴转角','前轴平均转角 (deg)',A.t,A.frontSteer,B.t,B.frontSteer,C.t,C.frontSteer,A,B,C,cols,pngDir,pdfDir);
threePlot(23,'三种策略后轴转角','后轴平均转角 (deg)',A.t,A.rearSteer,B.t,B.rearSteer,C.t,C.rearSteer,A,B,C,cols,pngDir,pdfDir);
threePlot(24,'三种策略附加横摆力矩','附加横摆力矩 (N·m)',A.t,A.mzReq,B.t,B.mzReq,C.t,C.mzReq,A,B,C,cols,pngDir,pdfDir);

% Figures 25-32: overtaking manoeuvre.
f = newFigure(); plot(O.z(:,1),O.yref,'k--','LineWidth',1.5); hold on
plot(O.z(:,1),O.z(:,2),'Color',cols(1,:),'LineWidth',1.8);
grid on; box on; xlabel('纵向位置 X (m)'); ylabel('横向位置 Y (m)');
legend('参考轨迹','CarSim 联仿轨迹','Location','best'); title('超车工况轨迹跟踪');
saveFigure(f,25,'超车轨迹跟踪',pngDir,pdfDir);

f = newFigure(); hold on
torqueCols=[0.13 0.45 0.78;0.90 0.42 0.12;0.24 0.64 0.36;0.55 0.32 0.72];
for j=1:4, plot(O.t,O.z(:,19+j),'Color',torqueCols(j,:)); end
grid on; box on; xlabel('时间 (s)'); ylabel('车轮电机转矩 (N·m)');
legend('左前','右前','左后','右后','Location','best'); title('四轮电机执行转矩');
saveFigure(f,26,'四轮电机转矩',pngDir,pdfDir);

f = newFigure(); plot(O.t,O.mzReq,'Color',cols(1,:)); hold on
plot(O.t,O.mzAct,'--','Color',cols(2,:)); grid on; box on
xlabel('时间 (s)'); ylabel('附加横摆力矩 (N·m)');
legend('请求值','由执行转矩重构值','Location','best'); title('附加横摆力矩请求与执行对比');
saveFigure(f,27,'请求与执行横摆力矩',pngDir,pdfDir);

singlePlot(28,'超车工况横向跟踪误差','横向误差 e_y (m)',O.t,O.ey,cols(1,:),pngDir,pdfDir);
singlePlot(29,'超车工况航向角误差','航向角误差 e_\psi (deg)',O.t,O.epsi,cols(1,:),pngDir,pdfDir);

betaRad = deg2rad(O.z(:,6));
betaPred = betaRad + 0.10*gradient(betaRad,O.t);
vDes = max(12,20-6*abs(betaRad)-5*abs(betaPred));
f = newFigure(); plot(O.t,vDes,'k--','LineWidth',1.5); hold on
plot(O.t,O.z(:,4)/3.6,'Color',cols(1,:)); grid on; box on
xlabel('时间 (s)'); ylabel('车速 (m/s)'); legend('期望车速','实际车速','Location','best');
title('期望车速与实际车速'); saveFigure(f,30,'期望与实际车速',pngDir,pdfDir);
singlePlot(31,'超车工况质心侧偏角','质心侧偏角 \beta (deg)',O.t,O.z(:,6),cols(1,:),pngDir,pdfDir);
singlePlot(32,'超车工况横摆角速度','横摆角速度 r (deg/s)',O.t,O.z(:,7),cols(1,:),pngDir,pdfDir);

fprintf('Generated %d PNG and %d PDF figures.\n', ...
    numel(dir(fullfile(pngDir,'图*.png'))),numel(dir(fullfile(pdfDir,'图*.pdf'))));
disp(metrics)
end

function D = loadCase(file,scenario,label)
S = load(file);
D.t = S.cslog.time(:); D.z = S.cslog.signals.values;
D.cmdTime = S.cmdlog.time(:); D.cmdRaw = S.cmdlog.signals.values;
D.cmd = interp1(D.cmdTime,D.cmdRaw,D.t,'previous','extrap');
D.scenario = scenario; D.label = label;
[D.yref,dy,~] = referencePath(D.z(:,1),scenario);
D.yref = D.yref(:); D.psiRef = rad2deg(atan(dy(:)));
D.ey = D.yref-D.z(:,2);
D.epsi = mod(D.psiRef-D.z(:,3)+180,360)-180;
D.frontSteer = mean(D.z(:,8:9),2); D.rearSteer = mean(D.z(:,10:11),2);
B=1.675; rw=0.325;
D.mzReq = B/(2*rw).*((D.cmd(:,6)+D.cmd(:,8))-(D.cmd(:,5)+D.cmd(:,7)));
D.mzAct = B/(2*rw).*((D.z(:,21)+D.z(:,23))-(D.z(:,20)+D.z(:,22)));
end

function [y,dy,ddy] = referencePath(x,scenario)
if scenario==1
    a1=1.75; c1=35; w1=8.5; a2=-2.50; c2=66; w2=7.0; offset=-0.75;
else
    a1=1.75; c1=72; w1=10; a2=-1.75; c2=174; w2=10; offset=0;
end
y = a1*tanh((x-c1)/w1)+a2*tanh((x-c2)/w2)+offset;
dy = a1/w1*sech((x-c1)/w1).^2+a2/w2*sech((x-c2)/w2).^2;
ddy = -2*a1/w1^2*sech((x-c1)/w1).^2.*tanh((x-c1)/w1) ...
      -2*a2/w2^2*sech((x-c2)/w2).^2.*tanh((x-c2)/w2);
end

function fz = estimateLoads(z)
m=1501; g=9.81; a=1.015; b=1.895; L=a+b; B=1.675; h=0.54;
ay=z(:,28)*g; ax=z(:,29)*g;
f0=m*g*b/(2*L); r0=m*g*a/(2*L);
dLong=m*ax*h/(2*L);
dLatF=(m*b/L).*ay*h/(2*B); dLatR=(m*a/L).*ay*h/(2*B);
fz=[f0-dLong-dLatF, f0-dLong+dLatF, r0+dLong-dLatR, r0+dLong+dLatR];
end

function writeCaseCsv(D,csvDir,name)
names={'Time_s','X_m','Y_m','Yaw_deg','Vx_kmh','Vy_kmh','Beta_deg','YawRate_deg_s', ...
    'Steer_FL_deg','Steer_FR_deg','Steer_RL_deg','Steer_RR_deg', ...
    'Fy_FL_N','Fy_FR_N','Fy_RL_N','Fy_RR_N','Fz_FL_N','Fz_FR_N','Fz_RL_N','Fz_RR_N', ...
    'Torque_FL_Nm','Torque_FR_Nm','Torque_RL_Nm','Torque_RR_Nm', ...
    'Slip_FL_deg','Slip_FR_deg','Slip_RL_deg','Slip_RR_deg','Ay_g','Ax_g'};
T=array2table([D.t D.z],'VariableNames',names);
writetable(T,fullfile(csvDir,[name '_CarSim.csv']));
U=array2table([D.cmdTime D.cmdRaw],'VariableNames', ...
    {'Time_s','CmdSteer_FL_deg','CmdSteer_FR_deg','CmdSteer_RL_deg','CmdSteer_RR_deg', ...
    'CmdTorque_FL_Nm','CmdTorque_FR_Nm','CmdTorque_RL_Nm','CmdTorque_RR_Nm'});
writetable(U,fullfile(csvDir,[name '_Controller.csv']));
end

function threePlot(num,ttl,yl,t1,y1,t2,y2,t3,y3,A,B,C,cols,pngDir,pdfDir)
f=newFigure(); plot(t1,y1,'Color',cols(1,:)); hold on
plot(t2,y2,'Color',cols(2,:)); plot(t3,y3,'Color',cols(3,:));
grid on; box on; xlabel('时间 (s)'); ylabel(yl);
legend(A.label,B.label,C.label,'Location','best'); title(ttl);
saveFigure(f,num,regexprep(ttl,'[：、\s]',''),pngDir,pdfDir);
end

function singlePlot(num,ttl,yl,t,y,col,pngDir,pdfDir)
f=newFigure(); plot(t,y,'Color',col); yline(0,':'); grid on; box on
xlabel('时间 (s)'); ylabel(yl); title(ttl);
saveFigure(f,num,regexprep(ttl,'[：、\s]',''),pngDir,pdfDir);
end

function f = newFigure
f=figure('Visible','off','Color','w','Units','inches','Position',[1 1 7.4 4.6]);
end

function saveFigure(f,num,name,pngDir,pdfDir)
name=regexprep(name,'[\\/:*?"<>|]','');
stem=sprintf('图%02d_%s',num,name);
exportgraphics(f,fullfile(pngDir,[stem '.png']),'Resolution',220);
exportgraphics(f,fullfile(pdfDir,[stem '.pdf']),'ContentType','vector');
close(f)
end
