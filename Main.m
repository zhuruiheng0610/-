% Main.m - 解决碰撞检测问题

PARKING_SPOT_LENGTH = 6.0;
PARKING_SPOT_WIDTH = 2.5;
ROAD_WIDTH = 6.0;

ObstLine = [];
road_length = 25.0;

ObstLine = [ObstLine; -road_length/2, ROAD_WIDTH, road_length/2, ROAD_WIDTH];
ObstLine = [ObstLine; -road_length/2, 0, -PARKING_SPOT_WIDTH/2, 0];
ObstLine = [ObstLine; PARKING_SPOT_WIDTH/2, 0, road_length/2, 0];
ObstLine = [ObstLine; -PARKING_SPOT_WIDTH/2, 0, -PARKING_SPOT_WIDTH/2, -PARKING_SPOT_LENGTH];
ObstLine = [ObstLine; PARKING_SPOT_WIDTH/2, 0, PARKING_SPOT_WIDTH/2, -PARKING_SPOT_LENGTH];
ObstLine = [ObstLine; -PARKING_SPOT_WIDTH/2, -PARKING_SPOT_LENGTH, PARKING_SPOT_WIDTH/2, -PARKING_SPOT_LENGTH];
ObstLine = [ObstLine; -road_length/2, 0, -road_length/2, ROAD_WIDTH];
ObstLine = [ObstLine; road_length/2, 0, road_length/2, ROAD_WIDTH];

ObstList = [];
for i = 1:size(ObstLine, 1)
    x1 = ObstLine(i, 1);
    y1 = ObstLine(i, 2);
    x2 = ObstLine(i, 3);
    y2 = ObstLine(i, 4);
    seg_length = sqrt((x2-x1)^2 + (y2-y1)^2);
    num_points = max(2, ceil(seg_length / 0.5));
    for j = 0:num_points-1
        t = j / (num_points - 1);
        px = x1 + t * (x2 - x1);
        py = y1 + t * (y2 - y1);
        ObstList = [ObstList; px, py];
    end
end

ObstInfo.ObstList = ObstList;
ObstInfo.ObstLine = ObstLine;

Vehicle.WB = 2.89;
Vehicle.W  = 1.92;
Vehicle.LF = 3.787;
Vehicle.LB = 1.01;
Vehicle.MAX_STEER = 0.6;
Vehicle.MIN_CIRCLE = Vehicle.WB/tan(Vehicle.MAX_STEER);

% 变半径RS（仅倒车阶段启用，具体逻辑在 HybridAStar.m 内）
% 约束关系：kappa = tan(delta)/WB，R = WB/tan(|delta|)
Vehicle.RS_VAR_RMAX_FACTOR = 2.0;  % R_max = factor * R_min
Vehicle.RS_VAR_STEP = 0.25;        % 半径倍率步长：0.25 -> 1,1.25,1.5,1.75,2 倍

% 速度优化配置
Configure.MOTION_RESOLUTION = 0.12;
Configure.N_STEER = 12.0;
Configure.EXTEND_AREA = 5.0;
Configure.XY_GRID_RESOLUTION = 0.5;
Configure.YAW_GRID_RESOLUTION = deg2rad(3.0);

Configure.MINX = min(ObstList(:,1))-Configure.EXTEND_AREA;
Configure.MAXX = max(ObstList(:,1))+Configure.EXTEND_AREA;
Configure.MINY = min(ObstList(:,2))-Configure.EXTEND_AREA;
Configure.MAXY = max(ObstList(:,2))+Configure.EXTEND_AREA;
Configure.MINYAW = -pi-0.01;
Configure.MAXYAW = pi;

% 最低代价
Configure.SB_COST = 1;
Configure.BACK_COST = 3;
Configure.STEER_CHANGE_COST = 1;
Configure.STEER_COST = 1;
Configure.H_COST = 1;

% 姿态优先：对齐车位纵向中心线切向方向（由 ObstLine 推断）
Configure.YAW_ALIGN_COST = 50;
% 安全间隙（软惩罚）：车体轮廓到障碍线/边线的最小距离
Configure.D_SAFE = 0.18;
% 使用“线性间隙惩罚”时的权重（越大越不贴边）
Configure.CLEARANCE_COST = 120;
% 倒车阶段的硬约束：仅当间隙极小（接触级别）时拒绝，避免搜索无解
Configure.D_HARD = 0.05;

% 起终点设置：保持原始横向居中，适当向车库后部移动，保证前方留有更大余量
StartState = [-5.0, ROAD_WIDTH/2, 0];
EndState   = [0.05, -4.3, pi/2];

% 车位纵向中心线参考航向（与“车头朝上”的 EndState(3) 方向保持一致）
Vehicle.SLOT_YAW = inferSlotCenterlineYawFromObstLine(ObstLine, EndState(3));

fprintf('=========================================\n');
fprintf('混合A*垂直自动泊车 - 规划与性能\n');
fprintf('=========================================\n');
fprintf('起点: (-5.0, %.1f, 0°)\n', ROAD_WIDTH/2);
fprintf('终点: (0, -4.0, 90°)\n');
fprintf('=========================================\n');
fprintf('开始规划...\n');

tic;
[x,y,th,~,~] = HybridAStar(StartState,EndState,Vehicle,Configure,ObstInfo);
elapsed_time = toc;
[x,y,th,~,~] = HybridAStar(StartState,EndState,Vehicle,Configure,ObstInfo);

% ── 加在这里 ──────────────────────────────────────────
if ~isempty(x)
    % 计算每步方向
    n = length(x);
    step_dir = zeros(1, n-1);
    for i = 1:n-1
        dx = x(i+1)-x(i);
        dy = y(i+1)-y(i);
        step_dir(i) = sign(dx*cos(th(i)) + dy*sin(th(i)));
    end

    % 找换向点
    if n >= 3
        changes = find(step_dir(1:end-1) ~= step_dir(2:end));
    else
        changes = [];
    end
    fprintf('换向点位置（路径索引）: ');
    disp(changes);
    fprintf('路径总点数: %d\n', n);

    % 画出前进段（蓝）和倒车段（红），区分显示
    figure(8); clf;
    hold on;
    i = 1;
    while i < n
        if step_dir(i) > 0
            color = 'b';
        else
            color = 'r';
        end
        j = i;
        while j < n-1 && step_dir(j) == step_dir(i)
            j = j+1;
        end
        plot(x(i:j+1), y(i:j+1), color, 'LineWidth', 2);
        i = j+1;
    end
    plot(x(1),y(1),'go','MarkerSize',12,'MarkerFaceColor','g');
    plot(x(end),y(end),'ro','MarkerSize',12,'MarkerFaceColor','r');
    axis equal; grid on;
    xlabel('X [m]'); ylabel('Y [m]');
    title('蓝=前进段  红=倒车段');
end

% ──────────────────────────────────────────────────────

if isempty(x)
    fprintf('\n========================================\n');
    fprintf('规划失败，耗时: %.2f秒\n', elapsed_time);
    fprintf('========================================\n');
    
    figure('Position', [100, 100, 1400, 900]);
    for i = 1:size(ObstLine, 1)
        plot([ObstLine(i,1), ObstLine(i,3)], [ObstLine(i,2), ObstLine(i,4)], 'k-', 'LineWidth', 2);
        hold on;
    end
    plot(StartState(1), StartState(2), 'go', 'MarkerSize', 15, 'LineWidth', 3, 'MarkerFaceColor', 'g');
    plot(EndState(1), EndState(2), 'ro', 'MarkerSize', 15, 'LineWidth', 3, 'MarkerFaceColor', 'r');
    
    [vehx_start, vehy_start] = getVehTran(StartState(1), StartState(2), StartState(3), Vehicle);
    [vehx_end, vehy_end] = getVehTran(EndState(1), EndState(2), EndState(3), Vehicle);
    plot(vehx_start, vehy_start, 'g--', 'LineWidth', 2);
    plot(vehx_end, vehy_end, 'r--', 'LineWidth', 2);
    
    axis equal; grid on;
    xlabel('X [m]'); ylabel('Y [m]');
    title('失败');
    
else
    % 计算换向次数
    direction_changes = 0;
    prev_forward = true;
    for i = 2:length(x)
        dx = x(i) - x(i-1);
        dy = y(i) - y(i-1);
        curr_forward = (dx*cos(th(i-1)) + dy*sin(th(i-1))) > 0;
        if i > 2 && curr_forward ~= prev_forward
            direction_changes = direction_changes + 1;
        end
        prev_forward = curr_forward;
    end
    
    baseline_time = 165.57;
    speedup = baseline_time / elapsed_time;
    
    fprintf('\n========================================\n');
    fprintf('规划成功 - 性能统计\n');
    fprintf('========================================\n');
    fprintf('  耗时: %.2f秒 (基准: %.2f秒)\n', elapsed_time, baseline_time);
    fprintf('  速度提升: %.1fx\n', speedup);
    fprintf('  路径点数: %d (基准: 166)\n', length(x));
    fprintf('  路径长度: %.2f米 (基准: 16.50米)\n', sum(sqrt(diff(x).^2 + diff(y).^2)));
    fprintf('  换向次数: %d次 (基准: 3次)\n', direction_changes);
    fprintf('========================================\n');
    
    % 基于规划路径生成连续可变的前轮转角，并在倒车前平滑处理转向，
    % 同时计算路径曲率
    % ------------------------------------------------------------ %
    % 新增：对几何路径先做平滑化处理（x,y,th），以提高曲率连续性
    % ------------------------------------------------------------ %
    smooth_ds = 0.08; % 弧长重采样步长（米），点数可变化
    [x_s, y_s, th_s] = SmoothPathByArcSpline(x, y, th, smooth_ds, Vehicle, ObstInfo, Configure);
    if ~isempty(x_s)
        x = x_s; y = y_s; th = th_s;
    end

    [delta_continuous, dir, kappa_path] = ComputeSteerFromPath(x, y, th, Vehicle);
    
    % 将控制量放入 base 工作区，便于后续控制/绘图使用
    assignin('base','delta_continuous',delta_continuous);
    assignin('base','dir',dir);
    assignin('base','kappa_path',kappa_path);
    
    % 绘制前轮转角变化曲线（角度制）
    figure(2);
    clf;
    plot(rad2deg(delta_continuous), 'm-', 'LineWidth', 1.5);
    xlabel('路径离散点索引');
    ylabel('前轮转角 / °');
    title('前轮转角随路径变化曲线');
    grid on;
    
    % 绘制路径曲率变化曲线
    figure(3);
    clf;
    plot(kappa_path, 'b-', 'LineWidth', 1.5);
    xlabel('路径离散点索引');
    ylabel('曲率 \kappa / (1/m)');
    title('路径曲率随路径变化曲线');
    grid on;
    
    % 计算并绘制航向角变化曲线（角度制）
    yaw_deg = rad2deg(th);
    assignin('base','yaw_deg',yaw_deg);
    figure(4);
    clf;
    plot(yaw_deg, 'r-', 'LineWidth', 1.5);
    xlabel('路径离散点索引');
    ylabel('航向角 / °');
    title('航向角随路径变化曲线');
    grid on;
    
    % 绘制挡位变化曲线（dir: 1=前进档, -1=倒档）
    assignin('base','gear_path',dir);
    figure(5);
    clf;
    stairs(1:length(dir), dir, 'Color', [0.2 0.6 0.2], 'LineWidth', 1.5);
    xlabel('路径离散点索引');
    ylabel('挡位');
    title('挡位随路径变化曲线');
    set(gca, 'YTick', [-1, 1], 'YTickLabel', {'倒档', '前进档'});
    grid on;
    ylim([-1.5 1.5]);
    
    % 绘制路径轨迹点散点图
    figure(7);
    clf;
    plot(x, y, 'bo-', 'MarkerSize', 3, 'LineWidth', 1);
    axis equal;
    grid on;
    xlabel('X [m]');
    ylabel('Y [m]');
    title('路径轨迹点分布图');

    % ------------------------------------------------------------ %
    % 新增：绘制“车体轮廓到所有障碍线段”的最小距离曲线
    % ------------------------------------------------------------ %
    minDistToAllObs = zeros(1, length(x));
    for i = 1:length(x)
        [vx, vy] = getVehTran(x(i), y(i), th(i), Vehicle); % 5个点（首尾相同），取前4个作为四条边

        % 四条边：1-2, 2-3, 3-4, 4-1
        edges = [1 2; 2 3; 3 4; 4 1];
        dmin = inf;
        for e = 1:size(edges,1)
            a = [vx(edges(e,1)), vy(edges(e,1))];
            b = [vx(edges(e,2)), vy(edges(e,2))];
            for j = 1:size(ObstLine,1)
                c = [ObstLine(j,1), ObstLine(j,2)];
                d = [ObstLine(j,3), ObstLine(j,4)];
                dij = segmentSegmentDistance2D(a, b, c, d);
                if dij < dmin
                    dmin = dij;
                end
            end
        end
        minDistToAllObs(i) = dmin;
    end

    figure(9);
    clf;
    plot(minDistToAllObs, 'k-', 'LineWidth', 1.5);
    grid on;
    xlabel('路径离散点索引');
    ylabel('车体轮廓到所有障碍线最小距离 [m]');
    title('车体轮廓到所有障碍线的最小距离（随路径变化）');
    [dGlobalMin, idxMin] = min(minDistToAllObs);
    hold on;
    plot(idxMin, dGlobalMin, 'ro', 'MarkerSize', 8, 'LineWidth', 2);
    text(idxMin, dGlobalMin, sprintf('  min=%.3f@%d', dGlobalMin, idxMin), 'Color', 'r');
    
    fprintf('规划完成，正在生成动画...\n');
    hold on;
    VehicleAnimation(x,y,th,Configure,Vehicle,ObstInfo)
end

function [x,y] = getVehTran(x,y,theta,veh)
    W = veh.W;
    LF = veh.LF;
    LB = veh.LB;
    Cornerfl = [LF, W/2];
    Cornerfr = [LF, -W/2];
    Cornerrl = [-LB, W/2];
    Cornerrr = [-LB, -W/2];
    Pos = [x,y];
    dcm = angle2dcm(-theta, 0, 0);
    tvec = dcm*[Cornerfl';0]; tvec = tvec'; Cornerfl = tvec(1:2)+Pos;
    tvec = dcm*[Cornerfr';0]; tvec = tvec'; Cornerfr = tvec(1:2)+Pos;
    tvec = dcm*[Cornerrl';0]; tvec = tvec'; Cornerrl = tvec(1:2)+Pos;
    tvec = dcm*[Cornerrr';0]; tvec = tvec'; Cornerrr = tvec(1:2)+Pos;
    x = [Cornerfl(1),Cornerfr(1),Cornerrr(1),Cornerrl(1),Cornerfl(1)];
    y = [Cornerfl(2),Cornerfr(2),Cornerrr(2),Cornerrl(2),Cornerfl(2)];
end

% 计算2D中两条线段的最小距离（端点到端点、以及中间投影的最短距离）
function dist = segmentSegmentDistance2D(P1, P2, Q1, Q2)
    u = P2 - P1;
    v = Q2 - Q1;
    w = P1 - Q1;

    a = dot(u, u);
    b = dot(u, v);
    c = dot(v, v);
    d = dot(u, w);
    e = dot(v, w);

    % 处理退化为点的情况
    if a == 0 && c == 0
        dist = norm(P1 - Q1);
        return
    elseif a == 0
        t = clamp01(dot(v, w) / c);
        Qb = Q1 + t * v;
        dist = norm(P1 - Qb);
        return
    elseif c == 0
        s = clamp01(-dot(u, w) / a);
        Pb = P1 + s * u;
        dist = norm(Pb - Q1);
        return
    end

    D = a * c - b * b;
    sN = (b * e - c * d);
    tN = (a * e - b * d);

    if D == 0
        % u 与 v 近似平行
        s = 0;
        t = clamp01(tN / c);
    else
        s = sN / D;
        t = tN / D;
        s = clamp01(s);
        t = clamp01(t);
    end

    Pc = P1 + s * u;
    Qc = Q1 + t * v;
    dist = norm(Pc - Qc);
end

function y = clamp01(x)
    y = min(max(x, 0), 1);
end

% ------------------------------------------------------------ %
% 几何平滑：弧长参数化 + 每段用三次样条（cubic spline）重采样
% 目的：提高曲率/航向的连续性（点数可变化）
% ------------------------------------------------------------ %
function [x_s, y_s, th_s] = SmoothPathByArcSpline(x, y, th, ds, Vehicle, ObstInfo, Configure)
    n = numel(x);
    x_s = [];
    y_s = [];
    th_s = [];
    if n < 3
        return
    end
    if ds <= 0
        return
    end

    % 以原路径的前进/倒车段划分，避免跨换向点过度拉扯
    step_dir = zeros(1, n-1);
    for i = 1:n-1
        dx = x(i+1)-x(i);
        dy = y(i+1)-y(i);
        step_dir(i) = sign(dx*cos(th(i)) + dy*sin(th(i)));
        if step_dir(i) == 0
            step_dir(i) = 1; % 避免出现0导致分段紊乱
        end
    end
    changes = find(step_dir(1:end-1) ~= step_dir(2:end));

    seg_starts = [1, changes + 1];
    seg_ends   = [changes, n];

    % 弧长重采样并拼接
    x_s = [];
    y_s = [];
    th_s = [];

    for si = 1:numel(seg_starts)
        i1 = seg_starts(si);
        i2 = seg_ends(si);
        if i2 - i1 < 2
            continue
        end

        seg_x = x(i1:i2);
        seg_y = y(i1:i2);

        % 计算弧长参数
        seg_ds = hypot(diff(seg_x), diff(seg_y));
        s = [0, cumsum(seg_ds)];

        % 避免重复点导致 spline 失败
        eps_s = 1e-6;
        keep = [true, diff(s) > eps_s];
        seg_x = seg_x(keep);
        seg_y = seg_y(keep);
        s = s(keep);

        if numel(seg_x) < 3
            continue
        end

        s_end = s(end);
        numQuery = max(2, ceil(s_end / ds) + 1);
        s_query = linspace(0, s_end, numQuery);

        xq = spline(s, seg_x, s_query);
        yq = spline(s, seg_y, s_query);

        % 从几何导数重算航向 th(s)
        dx_ds = gradient(xq, s_query);
        dy_ds = gradient(yq, s_query);
        thq = atan2(dy_ds, dx_ds);
        thq = mod(thq + pi, 2*pi) - pi;

        % 拼接：避免重复首点
        if si == 1
            x_s = [x_s, xq];
            y_s = [y_s, yq];
            th_s = [th_s, thq];
        else
            x_s = [x_s, xq(2:end)];
            y_s = [y_s, yq(2:end)];
            th_s = [th_s, thq(2:end)];
        end
    end

    % 可行性校验：用更稀疏采样做碰撞检查，失败则回退
    if isempty(x_s)
        x_s = [];
        y_s = [];
        th_s = [];
        return
    end

    stride = 3; % 稍微稀疏一些，保证速度
    obstline = ObstInfo.ObstLine;
    veh = Vehicle;
    for k = 1:stride:numel(x_s)
        tvec = [x_s(k), y_s(k), th_s(k)];
        if VehicleCollisionCheck(tvec, obstline, veh)
            % 平滑后不可行：回退到原路径
            x_s = x;
            y_s = y;
            th_s = th;
            fprintf('[Smooth] collision after smoothing, fallback to original path.\n');
            return
        end
    end
end

% 从 ObstLine 推断车位纵向中心线的参考航向 slotYaw
% 假设：车位是轴对齐矩形（对称轴与短边垂直），并且在 ObstLine 中能找到该矩形的两条“长边”边界
function slotYaw = inferSlotCenterlineYawFromObstLine(ObstLine, desiredYaw)
    tolCoord = 1e-3;
    tolAng = 1e-6;

    if isempty(ObstLine) || size(ObstLine,2) ~= 4
        error('inferSlotCenterlineYawFromObstLine: ObstLine 输入异常');
    end

    x1 = ObstLine(:,1); y1 = ObstLine(:,2); x2 = ObstLine(:,3); y2 = ObstLine(:,4);
    dx = x2 - x1;
    dy = y2 - y1;

    % 垂直段：x 基本不变，y 变化显著
    isVert = (abs(dx) < tolAng) & (abs(dy) > tolAng);
    vertX  = (x1(isVert) + x2(isVert))/2;
    vertLen = abs(dy(isVert));

    % 水平段：y 基本不变，x 变化显著
    isHoriz = (abs(dy) < tolAng) & (abs(dx) > tolAng);
    horizY   = (y1(isHoriz) + y2(isHoriz))/2;
    horizLen = abs(dx(isHoriz));

    if numel(vertX) < 2 && numel(horizY) < 2
        error('inferSlotCenterlineYawFromObstLine: 无法从 ObstLine 推断车位矩形');
    end

    % 将 x/y 坐标聚类成几组“同一条墙”的值
    vertClusters = cluster1DmeanWeighted(vertX, vertLen, tolCoord);
    horizClusters = cluster1DmeanWeighted(horizY, horizLen, tolCoord);

    % 在每种方向下，找“两条最可能的平行墙”，用“最小分离距离”判断宽度
    vertSep = inf; vertBaseYaw = NaN;
    if numel(vertClusters.centers) >= 2
        [vertSep, vertBaseYaw] = pickMinSepPair(vertClusters.centers, vertClusters.weights, 'vert');
    end

    horizSep = inf; horizBaseYaw = NaN;
    if numel(horizClusters.centers) >= 2
        [horizSep, horizBaseYaw] = pickMinSepPair(horizClusters.centers, horizClusters.weights, 'horiz');
    end

    % 选择分离距离更小的那组作为“短边对应方向”
    if vertSep <= horizSep
        % 垂直长边 -> 中心线沿 y 方向
        baseYaw = pi/2;
    else
        % 水平长边 -> 中心线沿 x 方向
        baseYaw = 0;
    end

    slotYawCand1 = baseYaw;
    slotYawCand2 = mod(baseYaw + pi, 2*pi) - pi; % baseYaw+pi 归一化

    % 选择与 desiredYaw 更接近的方向，保证“车头朝上/朝向正确”
    if abs(mod(slotYawCand1 - desiredYaw + pi, 2*pi) - pi) < abs(mod(slotYawCand2 - desiredYaw + pi, 2*pi) - pi)
        slotYaw = slotYawCand1;
    else
        slotYaw = slotYawCand2;
    end

    slotYaw = mod(slotYaw + pi, 2*pi) - pi;
end

function clusters = cluster1DmeanWeighted(vals, weights, tol)
    if isempty(vals)
        clusters.centers = [];
        clusters.weights = [];
        return
    end

    [valsSorted, idx] = sort(vals(:));
    wSorted = weights(idx);

    centers = [];
    sumW = [];

    currCenter = valsSorted(1);
    currWsum = wSorted(1);

    for i = 2:numel(valsSorted)
        if abs(valsSorted(i) - currCenter) <= tol
            % 简单用当前中心点更新
            currWsum = currWsum + wSorted(i);
            currCenter = (currCenter*(currWsum - wSorted(i)) + valsSorted(i)*wSorted(i)) / currWsum;
        else
            centers(end+1,1) = currCenter; %#ok<AGROW>
            sumW(end+1,1) = currWsum; %#ok<AGROW>
            currCenter = valsSorted(i);
            currWsum = wSorted(i);
        end
    end

    centers(end+1,1) = currCenter;
    sumW(end+1,1) = currWsum;

    clusters.centers = centers(:).';
    clusters.weights = sumW(:).';
end

function [minSep, baseYaw] = pickMinSepPair(centers, weights, mode)
    % mode: 'vert' 或 'horiz' 仅用于返回一个基准 yaw（方向在后续用 desiredYaw 决定）
    baseYaw = NaN;
    minSep = inf;

    % 只在权重较大的“墙”之间找
    maxW = max(weights);
    keep = weights >= 0.4 * maxW;
    c = centers(keep);
    w = weights(keep);
    if numel(c) < 2
        c = centers; w = weights;
    end

    for i = 1:numel(c)
        for j = i+1:numel(c)
            sep = abs(c(j) - c(i));
            if sep < minSep && sep > 1e-3
                minSep = sep;
            end
        end
    end

    if strcmp(mode,'vert')
        baseYaw = pi/2;
    else
        baseYaw = 0;
    end
end
