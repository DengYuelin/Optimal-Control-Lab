function p = scenario()
    % SCENARIO   Lesson 2.1, sim1 geometry, ideal actuators and the RCA2 centreline.
    % Distances in metres, angles in radians, time in seconds. Left is positive.
    p.L = 0.256;
    p.lr = 0.12137;
    p.length = 0.41;
    p.width = 0.19;
    p.steer = [-0.466 0.434];
    p.accel = [-10 10];
    p.dt = 0.01;
    p.Ts = 0.04;
    p.s0 = 24;
    p.grid = (28:0.1:44)';
    p.speeds = [1.2 2.4];
    p.pid = [16 0.8 1.6];      % steering [Kp Ki Kd] on -ey
    p.pi = [5 1];               % speed [Kp Ki] on vRef-v

    root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
    folder = fullfile(root,'data','RCA2');
    raw = readmatrix(fullfile(folder,'centerline.csv'));
    % The CSV runs against the grid heading. Put s=0 at the start projection.
    xy = flipud(raw(:,1:2));
    start = [-14.878229 8.393228];   % RCA2.yaml, first starting position
    d = circshift(xy,-1)-xy;
    u = max(0,min(1,sum((start-xy).*d,2)./sum(d.^2,2)));
    [~,i] = min(sum((xy+u.*d-start).^2,2));
    ds = vecnorm(d,2,2);
    s = [0;cumsum(ds(1:end-1))];
    [s,order] = sort(mod(s-s(i)-u(i)*ds(i),sum(ds)));
    keep = s>22 & s<46;            % padding on both sides of the exercise
    p.s = s(keep);
    p.xy = xy(order(keep),:);
    p.ds = diff(p.s);
    p.tan = diff(p.xy)./p.ds;
    % Lesson 2.5 uses a continuous heading at a shared polyline vertex.
    p.midS = p.s(1:end-1)+p.ds/2;
    p.midYaw = unwrap(atan2(p.tan(:,2),p.tan(:,1)));
    p.first = find(p.s<=p.s0,1,'last');
    t = p.tan(p.first,:);
    rear = p.xy(p.first,:)+(p.s0-p.s(p.first))*t;
    p.x0 = [rear atan2(t(2),t(1)) 0];

    % Each occupied pixel represents a 5 cm square, lower left origin in YAML.
    p.cell = 0.05;
    p.origin = [-24.252060 -8.117816];
    mask = flipud(imread(fullfile(folder,'RCA2.png')));
    p.wall = double(mask(:,:,1)) <= 0.35*double(max(mask(:)));
    [iy,ix] = find(p.wall);
    blocks = p.origin+p.cell*([ix iy]-0.5);
    nearby = all(blocks>=min(p.xy)-2 & blocks<=max(p.xy)+2,2);
    p.blocks = blocks(nearby,:);
end
