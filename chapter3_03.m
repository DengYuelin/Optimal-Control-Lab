function [r,fig] = chapter3_03(visible,countsPerTurn)
    % CHAPTER3_03   Reconstruct heading from simulated sensors and steering commands.
    % [r,fig] = chapter3_03('off'); disp(r.summary); disp(r.encoder)
    % coarse = chapter3_03(false,256);  % change only encoder resolution
    if nargin<1, visible = get(groot,'DefaultFigureVisible'); end
    if nargin<2, countsPerTurn = 1024; end
    validateattributes(countsPerTurn,{'double'},{'scalar','integer','positive','finite'})
    p = lab.racing.sim1_parameters();
    file = fullfile(fileparts(mfilename('fullpath')),'data','RCA2','steering-pulses.csv');
    data = readtable(file);
    % sim1 wheel radius (m). Resolution, calibration run, slip and bias are
    % classroom assumptions. The pulse file has no raw encoder or IMU.
    radius = p.wheelRadius;
    bias = .01;
    c = calibrate(radius,bias,countsPerTurn);
    r = struct('lesson',3,'calibration',c);
    n = 0;
    for target = [1.2 2.4]
        for amplitude = [.06 .32]
            n = n+1;
            a = data(data.target==target & data.amplitude==amplitude,:);
            assert(height(a)==141 && max(abs(a.time-(0:140)'*p.dt))<1e-9 && ...
                all(isfinite([a.vx a.yaw a.yawRate a.wheel]),'all') && ...
                all(isfinite(a.command(1:end-1))) && isnan(a.command(end)), ...
                'lab:PulseData','Expected 140 complete intervals and one terminal state.')
            [counts,omega] = lab.racing.encoder_counts(a.time,a.vx/radius,countsPerTurn);
            gyro = a.yawRate(1:end-1)+bias;
            % At j+1 the increment counts(j+1)-counts(j) becomes available.
            % Reconstruct that interval with the wheel angle at its START.
            z = reconstruct(a.time,a.command(1:end-1),omega(2:end)*c.radiusHat, ...
                gyro-c.biasHat,p);
            z.counts = counts;
            z.gyro = gyro;
            z.psiGyroRaw = integrate(gyro,p.dt);
            z.psiTruth = unwrap(a.yaw)-a.yaw(1);
            z.wheelTruth = a.wheel;
            z.vxTruth = a.vx(1:end-1);
            r.traces(n) = z;
            scores{n} = score(z,target,amplitude); %#ok<AGROW>
            wheels{n} = speedTest(z,target,amplitude,p,c,radius); %#ok<AGROW>
        end
    end
    r.summary = vertcat(scores{:});
    r.encoder = vertcat(wheels{:});
    fig = [];
    if ~isequal(visible,false)
        if isequal(visible,true), visible = 'on'; end
        fig = draw(r.traces(4),visible);
    end
    if nargout==0
        disp(r.calibration), disp(r.summary), disp(r.encoder)
    end
end

function c = calibrate(radius,bias,countsPerTurn)
    % Two independent synthetic bench tests, before the moving trials.
    c.countsPerTurn = countsPerTurn;
    c.distanceM = 2;
    t = (0:100)'*.01;
    omega = (c.distanceM/t(end)/radius)*ones(size(t));
    counts = lab.racing.encoder_counts(t,omega,countsPerTurn);
    c.counts = counts(end)-counts(1);
    c.radiusHat = c.distanceM*countsPerTurn/(2*pi*c.counts);
    stationary = zeros(size(t))+bias;
    c.biasHat = mean(stationary);
end

function z = reconstruct(t,cmd,vx,gyro,p)
    % Only packet fields and model parameters enter this calculation.
    z.t = t;
    z.command = cmd;
    z.vxHat = vx;
    z.deltaHat = zeros(size(t));  % known straight wheels at reset
    for j = 1:numel(cmd)
        z.deltaHat(j+1) = lab.racing.steer_step(z.deltaHat(j),cmd(j),p,"servo");
    end
    delta = z.deltaHat(1:end-1);
    z.psiCommand = integrate(vx.*tan(cmd)/p.L,p.dt);
    z.psiServo = integrate(vx.*tan(delta)/p.L,p.dt);
    linear = lab.racing.predict_lateral(vx,delta,lab.racing.tire_params(p),"linear");
    z.psiLinear = integrate(linear.yawRate,p.dt);
    z.psiGyro = integrate(gyro,p.dt);
end

function psi = integrate(rate,h)
    psi = [0;cumsum(h*rate)];
end

function row = score(z,target,amplitude)
    psi = [z.psiCommand z.psiServo z.psiLinear z.psiGyroRaw z.psiGyro];
    e = psi(2:end,:)-z.psiTruth(2:end);
    errDeg = rad2deg(atan2(sin(e),cos(e)));
    row = array2table([target amplitude max(abs(z.wheelTruth-z.deltaHat)) ...
        sqrt(mean(errDeg.^2,1))],'VariableNames',{'target','amplitude','wheelMaxRad', ...
        'commandDeg','servoDeg','linearDeg','gyroRawDeg','gyroDeg'});
end

function row = speedTest(z,target,amplitude,p,c,radius)
    % Compare interval averages over the SAME window for each score.
    dv = z.vxHat-z.vxTruth;
    stride = round(p.Ts/p.dt);
    dvBlock = mean(reshape(dv,stride,[]),1);
    d = p.dt*sum(z.vxTruth);
    angles = z.counts(end)*2*pi/c.countsPerTurn;
    % Stress test: inject extra wheel rotation ONLY into the encoder.
    scale = 1+.08*(z.t>=.40 & z.t<.80);
    slipping = lab.racing.encoder_counts(z.t,[z.vxTruth;0].*scale/radius,c.countsPerTurn);
    slipM = slipping(end)*2*pi/c.countsPerTurn*c.radiusHat;
    row = table(target,amplitude,sqrt(mean(dv.^2)),sqrt(mean(dvBlock.^2)), ...
        1000*(1.02*radius*angles-d),1000*(c.radiusHat*angles-d),1000*(slipM-d), ...
        'VariableNames',{'target','amplitude','speed10Ms','speed40Ms', ...
        'wrongMm','calibratedMm','slipMm'});
end

function fig = draw(z,visible)
    [fig,axesList,c] = lesson_figure(visible,"3.3   Measuring a steering reversal at 2.4 m/s",...
        ["A   Command, wheel and servo estimate" "B   Same speed, different yaw models" ...
         "C   Same counts, different intervals" "D   How much of the error is gyro bias?"]);
    ink = c(3,:); orange = c(1,:); blue = c(4,:); teal = c(2,:);
    t = z.t;
    ax = axesList(1);
    stairs(ax,t,[z.command;NaN],'Color',orange,'LineWidth',1.8)
    plot(ax,t,z.wheelTruth,'Color',ink,'LineWidth',3.5)
    plot(ax,t,z.deltaHat,'--','Color',teal,'LineWidth',2)
    ylabel(ax,'Wheel angle (rad)')
    finish(ax,{'Command','INI wheel','Servo'})

    ax = axesList(2);
    plot(ax,t,rad2deg(z.psiTruth),'Color',ink,'LineWidth',3.5)
    plot(ax,t,rad2deg(z.psiCommand),':','Color',orange,'LineWidth',2.3)
    plot(ax,t,rad2deg(z.psiServo),'Color',blue,'LineWidth',1.8)
    plot(ax,t,rad2deg(z.psiLinear),'--','Color',teal,'LineWidth',1.8)
    ylabel(ax,'Relative heading (deg)')
    finish(ax,{'INI','Command','Servo','Tire model'})

    ax = axesList(3);
    dv = z.vxHat-z.vxTruth;
    plot(ax,t(2:end),1000*dv,'Color',blue,'LineWidth',1.3)
    plot(ax,t(5:4:end),1000*mean(reshape(dv,4,[]),1),'o-', ...
        'Color',teal,'LineWidth',1.7,'MarkerFaceColor',teal,'MarkerSize',4)
    ylabel(ax,'Speed error (mm/s)')
    finish(ax,{'10 ms','40 ms'})

    ax = axesList(4);
    plot(ax,t,rad2deg(z.psiGyroRaw-z.psiTruth),'Color',orange,'LineWidth',2)
    plot(ax,t,rad2deg(z.psiGyro-z.psiTruth),'Color',teal,'LineWidth',2)
    plot(ax,t,rad2deg(z.psiGyroRaw-z.psiGyro),'--','Color',ink,'LineWidth',1.6)
    ylabel(ax,'Heading error (deg)')
    finish(ax,{'Raw gyro','Calibrated','Difference'})
end

function finish(ax,labels)
    xlim(ax,[0 1.4])
    xlabel(ax,'Time (s)')
    legend(ax,labels,'Box','off','Location','southoutside','Orientation','horizontal')
end
