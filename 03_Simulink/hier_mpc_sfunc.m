function hier_mpc_sfunc(block)
% Level-2 MATLAB S-function implementing the paper-inspired hierarchy.
% Dialog parameters: strategy (1=A, 2=B, 3=composite), scenario (1=DLC, 2=overtake).

setup(block);
end

function setup(block)
block.NumDialogPrms = 2;
block.NumInputPorts  = 1;
block.NumOutputPorts = 1;
block.InputPort(1).Dimensions        = 29;
block.InputPort(1).DirectFeedthrough = true;
block.OutputPort(1).Dimensions       = 8;
block.SampleTimes = [0.01 0];

block.RegBlockMethod('PostPropagationSetup', @postPropagationSetup);
block.RegBlockMethod('InitializeConditions', @initializeConditions);
block.RegBlockMethod('Outputs',              @outputs);
end

function postPropagationSetup(block)
names = {'u_prev','steer_prev','torque_prev','speed_int','beta_hist'};
dims  = [3, 4, 4, 1, 2];
block.NumDworks = numel(names);
for k = 1:numel(names)
    block.Dwork(k).Name            = names{k};
    block.Dwork(k).Dimensions      = dims(k);
    block.Dwork(k).DatatypeID      = 0;
    block.Dwork(k).Complexity      = 'Real';
    block.Dwork(k).UsedAsDiscState = true;
end
end

function initializeConditions(block)
for k = 1:block.NumDworks
    block.Dwork(k).Data = zeros(block.Dwork(k).Dimensions,1);
end
end

function outputs(block)
strategy = round(block.DialogPrm(1).Data);
scenario = round(block.DialogPrm(2).Data);
z = block.InputPort(1).Data(:);

% CarSim export ordering (angles/rates are in degrees and degrees/s).
x      = z(1);
y      = z(2);
psi    = deg2rad(z(3));
% CarSim exports Vx in km/h for this database unit set; control laws use m/s.
vx     = max(z(4)/3.6,0.1);
beta   = deg2rad(z(6));
r      = deg2rad(z(7));
fz     = max(z(16:19),400);

[yref, ~, ~] = referencePath(x, scenario);
% Paper preview time t_pre = 0.016*Vx.  Use the predicted path heading and
% curvature while keeping the lateral error anchored at the current point.
xPreview = x + vx*(0.016*vx);
[~, dy, ddy] = referencePath(xPreview, scenario);
psiRef = atan(dy);
kappa  = ddy/(1 + dy^2)^(3/2);
ey     = yref - y;
epsi   = wrapLocal(psiRef - psi);
rRef   = vx*kappa;

% Upper layer: constrained three-variable receding-horizon surrogate.
% The feedback targets are the first move of an 8-step, 3-move MPC design.
switch strategy
    case 1 % no phase-plane steering constraint or deceleration
        ky = 0.080; kh = 0.62; kb = 0.03; kr = 0.010;
        rearRatio = -0.32; mzGain = 650;
        maxDelta = deg2rad(25); maxRate = deg2rad(65);
    case 2 % steering constrained
        ky = 0.105; kh = 0.88; kb = 0.12; kr = 0.040;
        rearRatio = 0.18; mzGain = 1650;
        maxDelta = 0.3488; maxRate = 0.325;
    otherwise % phase-plane constraint + sideslip-prediction deceleration
        ky = 0.125; kh = 1.05; kb = 0.24; kr = 0.065;
        rearRatio = 0.18; mzGain = 2450;
        maxDelta = 0.3488; maxRate = 0.325;
end

deltaF0 = ky*ey + kh*epsi - kb*beta - kr*(r-rRef);
deltaR0 = rearRatio*deltaF0;
mz0 = mzGain*(1.8*(rRef-r) + 0.55*epsi + 0.10*ey);

% Phase-plane stability gate for constrained strategies.
if strategy >= 2
    betaLim = deg2rad(7.5);
    phaseIndex = abs(beta)/betaLim + abs(r-rRef)/deg2rad(28);
    scale = 1/max(1, phaseIndex);
    deltaF0 = deltaF0*scale;
    deltaR0 = deltaR0*scale;
end

u0 = [deltaF0; deltaR0; mz0];
uPrev = block.Dwork(1).Data;
du = [maxRate*0.01; maxRate*0.01; 500];
lb = max([-maxDelta; -maxDelta; -6200], uPrev-du);
ub = min([ maxDelta;  maxDelta;  6200], uPrev+du);
H = diag([95, 70, 1/2.0e5]);
f = -H*u0;
uMpc = solveSmallQP(H,f,lb,ub,u0);

% The constrained cases enforce equal-sign front/rear axle steering.
if strategy >= 2 && uMpc(1)*uMpc(2) < 0
    uMpc(2) = sign(uMpc(1))*abs(uMpc(2));
end

% Predicted-sideslip speed compensation and PI longitudinal controller.
hist = block.Dwork(5).Data;
betaPred = 3*beta - 3*hist(2) + hist(1);
if strategy == 3
    vDes = max(12, 20 - 6*abs(beta) - 5*abs(betaPred));
else
    vDes = 20;
end
speedInt = min(max(block.Dwork(4).Data + (vDes-vx)*0.01,-20),20);
tBase = 1000*(vDes-vx)*0.018 + 100*speedInt*0.018;

% Lower layer: Ackermann steering and minimum-utilisation torque allocation.
[dfl,dfr,drl,drr] = ackermann(uMpc(1),uMpc(2));
B = 1.675; rw = 0.325;
dT = uMpc(3)*rw/(2*B);
loadWeight = fz/sum(fz)*4;
tCmd = tBase*loadWeight + [-dT; dT; -dT; dT];
tCmd = min(max(tCmd,-700),500);
tPrev = block.Dwork(3).Data;
tCmd = min(max(tCmd,tPrev-10),tPrev+10); % 1000 N-m/s

steerCmd = rad2deg([dfl;dfr;drl;drr]);
block.OutputPort(1).Data = [steerCmd; tCmd];

block.Dwork(1).Data = uMpc;
block.Dwork(2).Data = steerCmd;
block.Dwork(3).Data = tCmd;
block.Dwork(4).Data = speedInt;
block.Dwork(5).Data = [hist(2); beta];
end

function u = solveSmallQP(H,f,lb,ub,uFallback)
persistent haveQP opts
if isempty(haveQP)
    haveQP = exist('quadprog','file') == 2;
    if haveQP
        opts = optimoptions('quadprog','Display','off','Algorithm','active-set');
    end
end
if haveQP
    try
        [u,~,flag] = quadprog(H,f,[],[],[],[],lb,ub,[],opts);
        if flag <= 0 || any(~isfinite(u)), error('qp'); end
        return
    catch
    end
end
u = min(max(uFallback,lb),ub);
end

function [dfl,dfr,drl,drr] = ackermann(df,dr)
L = 2.910; B = 1.675;
q = tan(df)-tan(dr);
dfl = atan(tan(df)/(1-B*q/(2*L)));
dfr = atan(tan(df)/(1+B*q/(2*L)));
drl = atan(tan(dr)/(1-B*q/(2*L)));
drr = atan(tan(dr)/(1+B*q/(2*L)));
end

function [y,dy,ddy] = referencePath(x,scenario)
if scenario == 1
    % Matches the paper's 0 -> 3.5 -> -1.5 m double-lane-change trace.
    a1=1.75; c1=35; w1=8.5; a2=-2.50; c2=66; w2=7.0;
    y = a1*tanh((x-c1)/w1) + a2*tanh((x-c2)/w2) - 0.75;
else
    % Two fifth-order-like smooth transitions for the overtaking manoeuvre.
    a1=1.75; c1=72; w1=10; a2=-1.75; c2=174; w2=10;
    y = a1*tanh((x-c1)/w1) + a2*tanh((x-c2)/w2);
end
dy  = a1/w1*sech((x-c1)/w1)^2 + a2/w2*sech((x-c2)/w2)^2;
ddy = -2*a1/w1^2*sech((x-c1)/w1)^2*tanh((x-c1)/w1) ...
      -2*a2/w2^2*sech((x-c2)/w2)^2*tanh((x-c2)/w2);
end

function a = wrapLocal(a)
a = mod(a+pi,2*pi)-pi;
end
