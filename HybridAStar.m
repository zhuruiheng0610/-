% HybridAStar.m 文件（极简版 - 解决碰撞检测问题）
% 核心：RS路径能算出来但全部碰撞失败 → 碰撞检测太严格

function [x,y,th,D,delta] = HybridAStar(Start,End,Vehicle,Configure,ObstInfo)  
    veh = Vehicle;
    cfg = Configure; 
    
    costmap = GridAStar(ObstInfo.ObstList,End,Configure.XY_GRID_RESOLUTION,Configure);
    
    [xidx,yidx,thidx] = state2grid(Start,cfg);  
    StartIdx = [xidx,yidx,thidx];
    
    gres    = cfg.XY_GRID_RESOLUTION;
    yawres  = cfg.YAW_GRID_RESOLUTION;
    MAX_X   = ceil((cfg.MAXX-cfg.MINX)/gres);
    MAX_Y   = ceil((cfg.MAXY-cfg.MINY)/gres);
    MAX_YAW = ceil((cfg.MAXYAW-cfg.MINYAW)/yawres);
    
    % PathTab存储父节点信息，用于回溯最终路径：
    % [prev_xidx, prev_yidx, prev_yawidx, prev_x, prev_y, prev_yaw, prev_D, prev_delta, prev_rev_flag]
    PathTab = zeros(MAX_X, MAX_Y, MAX_YAW, 9);

    % Open/Close 节点格式：
    % [x, y, yaw, cost, xidx, yidx, yawidx, D, delta, rev_flag]
    % rev_flag: 0=尚未进入倒车；1=已发生第一次倒车（之后即使再前进也保持为1）
    Open  = [Start(1),Start(2),Start(3), 0, xidx, yidx, thidx, cfg.MOTION_RESOLUTION, 0, 0];
    Close = [];
    
    lastNode  = [];
    foundPath = 0;
    
    iteration = 0;
    max_iterations = 50000;
    
    while ~isempty(Open) && iteration < max_iterations
        iteration = iteration + 1;
        
        minIdx = findMinCostNode(Open, cfg, costmap);
        wknode = Open(minIdx, :);
        Open(minIdx, :) = [];
        
        idx = findNodeInTable(wknode,Close);
        if ~isempty(idx)
            Close(idx,:) = wknode;
        else
            Close = [Close;wknode];
        end 
        
        % RS连接：
        % 需求：仅在“第一次开始倒车之后”才启用（rev_flag==1），并持续使用变半径RS
        dist_to_goal = norm(wknode(1:2) - End(1:2));
        % 为了减少 RS 过早接管（导致平台/贴边），把阈值收紧
        if dist_to_goal < 5.0 && wknode(10) > 0
            path = canConnectToTarget(wknode,End,veh,cfg,ObstInfo);
            if  ~isempty(path)
                foundPath = 1;
                lastNode  = wknode;
                break
            end
        end
        
        % 节点扩展
        mres = cfg.MOTION_RESOLUTION;
        smax = veh.MAX_STEER;
        sres = smax/cfg.N_STEER;
        
        to_goal = [End(1)-wknode(1), End(2)-wknode(2)];
        curr_heading = [cos(wknode(3)), sin(wknode(3))];
        dot_product = dot(to_goal, curr_heading);
        
        % 倒车阶段：尽量少换向（只允许倒车扩展）且给更多转角微调空间
        if wknode(10) > 0
            D_list = [-mres];
            delta_list = -smax:sres:smax;
        else
            if dist_to_goal > 3.0
                if dot_product > 0
                    D_list = [mres, -mres];
                else
                    D_list = [-mres, mres];
                end
            else
                D_list = [-mres, mres];
            end
            
            if dist_to_goal > 5.0
                delta_list = [-smax, -smax/2, 0, smax/2, smax];
            else
                delta_list = -smax:sres:smax;
            end
        end
        
        for D = D_list
            for delta = delta_list
                tnode = CalcNextNode(wknode,D,delta,veh,cfg,ObstInfo);
                
                if isempty(tnode) || (~isempty(findNodeInTable(tnode,Close)))
                    continue
                end
                
                idx = findNodeInTable(tnode,Open);
                if ~isempty(idx)
                    exist_node = Open(idx,:);
                    if tnode(4) < exist_node(4)
                        Open(idx, :) = tnode;
                        PathTab(tnode(5), tnode(6),tnode(7),  :) = wknode([5,6,7,1,2,3,8,9,10]);
                    end
                else
                    Open = [Open; tnode];
                    PathTab(tnode(5), tnode(6), tnode(7), :) = wknode([5,6,7,1,2,3,8,9,10]);
                end
            end
        end
    end   
    
    [x,y,th,D,delta] = deal([]);
    if foundPath == 1
        [x,y,th,D,delta] = getFinalPath(StartIdx, lastNode, path,PathTab,veh,cfg);
    end
end

function path = canConnectToTarget(curNode,targetNode,Vehicle,Configure,ObstInfo)
    % curNode: [x,y,yaw,cost,xidx,yidx,yawidx,D,delta,rev_flag]
    % 需求：从“第一次开始倒车”之后保持启用变半径RS
    pvec = targetNode(1:3) - curNode(1:3);
    x = pvec(1);
    y = pvec(2);
    phi = curNode(3);
    phi = mod2pi(phi);
    
    dcm = angle2dcm(phi, 0, 0);
    tvec = dcm*[x; y ; 0];
    x = tvec(1);
    y = tvec(2);
    
    % 从第一次开始倒车后保持启用：用 rev_flag
    use_variable_rs = (curNode(10) > 0);

    % 保险：如果外部不小心在rev_flag=0时调用，则直接不连接
    if ~use_variable_rs
        path = [];
        return
    end

    % 变半径RS参数（用户需求）
    R_min  = Vehicle.MIN_CIRCLE;                 % 最小转向半径（由 MAX_STEER 决定）
    R_max  = Vehicle.RS_VAR_RMAX_FACTOR * R_min;  % 最大半径 = 倍数 * 最小半径
    step_factor = Vehicle.RS_VAR_STEP;            % 这里按“倍数步长”理解：0.25 -> 1,1.25,...,2

    % 为了让曲率范围可由转角限制体现：
    % kappa = tan(delta)/L，半径 R = L/tan(|delta|)
    % 当 R=R_max 时，对应 |delta| = atan(L/R_max)（较小转角）
    delta_min_mag = atan(Vehicle.WB / R_max);
    delta_max_mag = Vehicle.MAX_STEER;

    % 安全起见：若配置不一致（例如R_max过小导致delta_min>delta_max），则退化为固定RS
    if delta_min_mag > delta_max_mag
        use_variable_rs = false;
    end

    % 从第一次倒车后：从小曲率（大半径）到大曲率（小半径）扫描，找到可行即停止
    % 半径候选为倍率序列：{1, 1+step, ..., factor} * R_min
    path = [];
    factors = Vehicle.RS_VAR_RMAX_FACTOR : -step_factor : 1.0;
    for f = factors
        R = f * R_min;

        delta_mag = atan(Vehicle.WB / R);
        if delta_mag < delta_min_mag || delta_mag > delta_max_mag
            continue
        end

        cand = FindRSPath(x,y,pvec(3),Vehicle,R);
        pth = pathCollisionSparse(curNode(1:3), cand, Vehicle, Configure, ObstInfo.ObstLine);
        % 收紧末端航向误差阈值，避免“姿态还没到位就被RS接管”
        if ~isempty(pth) && abs(mod2pi(pth - Vehicle.SLOT_YAW)) <= deg2rad(15)
            % 同时要求：RS路径上的最小间隙也要满足 D_SAFE
            if isfield(Configure,'D_HARD') && isfinite(Configure.D_HARD)
                dminRS = pathMinClearanceSparse(curNode(1:3), cand, Vehicle, Configure, ObstInfo.ObstLine);
                if isfinite(dminRS) && dminRS < Configure.D_HARD
                    continue
                end
            end
            path = cand;
            break
        end
    end
end

function [xidx,yidx,thidx] = state2grid(State,cfg)
    x      = State(1);
    y      = State(2);
    theta  = State(3);
    gres   = cfg.XY_GRID_RESOLUTION;
    yawres = cfg.YAW_GRID_RESOLUTION;
    
    xidx   = ceil((x-cfg.MINX)/gres);
    yidx   = ceil((y-cfg.MINY)/gres);
    
    theta  = mod2pi(theta);
    thidx  = ceil((theta-cfg.MINYAW)/yawres);
    
    if (xidx <=0 || xidx > ceil((cfg.MAXX-cfg.MINX)/gres))||...
            (yidx <=0 || yidx > ceil((cfg.MAXY-cfg.MINY)/gres))
        [xidx,yidx,thidx]=deal([]);
    end
end

function idx = findMinCostNode(nodes, cfg, costmap)
    gres = cfg.XY_GRID_RESOLUTION;
    gn = nodes(:, 4);
    hn = zeros(size(nodes,1),1);
    
    for i = 1:length(hn)
        x      = nodes(i,1);
        y      = nodes(i,2);
        xIdx   = nodes(i,5);
        yIdx   = nodes(i,6);
        
        hcost  = cfg.H_COST*costmap(yIdx, xIdx);
        xshift = x - (gres*(xIdx-0.5)+cfg.MINX);
        yshift = y - (gres*(yIdx-0.5)+cfg.MINY);
        hn(i)  = hcost + cfg.H_COST*norm([xshift,yshift]);
    end
    
    [~, idx] = min(gn+hn);
end

function idx = findNodeInTable(wknode,Tab)
    if isempty(Tab)
        idx = [];
        return
    end
    idx = find(wknode(5) == Tab(:,5) & wknode(6) == Tab(:,6) & wknode(7) == Tab(:,7), 1);
end

function tnode = CalcNextNode(wknode,D,delta,veh,cfg,ObstInfo)
    px  = wknode(1);
    py  = wknode(2);
    pth = wknode(3);
    
    gres = cfg.XY_GRID_RESOLUTION;
    obstline = ObstInfo.ObstLine;
    
    nlist = floor(gres*1.5/cfg.MOTION_RESOLUTION)+1;

    % 记录轨迹采样上的最小间隙（用于软约束：避免“很近但不碰撞”）
    dminClear = inf;
    
    % 极其稀疏：碰撞检测仍可稀疏；但最小间隙用于软惩罚会更密
    dminFrozen = false;
    for idx = 1:nlist
        [px,py,pth] = VehicleDynamic(px,py,pth,D,delta,veh.WB);
        tvec = [px,py,pth];
        % 最小间隙软惩罚：每个采样点都更新（nlist 本身很小）
        if ~dminFrozen
            dminClear = min(dminClear, minDistVehicleToObstLine(tvec,obstline,veh));
            if dminClear <= 1e-6
                dminFrozen = true; % 如果已经出现“接触”，继续算也只会重复0，省点计算
            end
        end

        % 碰撞检测仍保持相对稀疏（避免过慢）
        if rem(idx,5) == 0
            isCollision = VehicleCollisionCheck(tvec,obstline,veh);
            if isCollision
                tnode = [];
                return;
            end
        end
    end
    
    tvec = [px,py,pth];
    isCollision = VehicleCollisionCheck(tvec,obstline,veh);
    if isCollision
        tnode = [];
        return;
    end

    % 终点采样也纳入一次最小距离统计（若前面已被冻结则不会改变）
    dminClear = min(dminClear, minDistVehicleToObstLine(tvec,obstline,veh));

    % ------------------------------------------------------------ %
    % 倒车阶段最小间隙硬约束：避免“很近但不碰撞”仍贴边
    % ------------------------------------------------------------ %
    if size(wknode,2) >= 10 && wknode(10) > 0 && isfield(cfg,'D_HARD') && ~isinf(dminClear)
        if dminClear < cfg.D_HARD
            tnode = [];
            return;
        end
    end
    
    [xidx,yidx,thidx] = state2grid([px,py,pth],cfg);
    if isempty(xidx)
        tnode = [];
        return;
    end
    
    prev_cost  = wknode(4);
    prev_Dir   = wknode(8);
    prev_Theta = wknode(9);
    
    if D > 0
        cost = prev_cost + gres*1.5;
    else
        cost = prev_cost + cfg.BACK_COST*gres*1.5;
    end
    
    if D ~= prev_Dir
        cost = cost + cfg.SB_COST;
    end
    
    cost = cost + cfg.STEER_COST*abs(delta);
    cost = cost + cfg.STEER_CHANGE_COST*abs(delta-prev_Theta);

    % ------------------------------------------------------------ %
    % 新增：姿态对齐代价（姿态优先，通用：对齐车辆航向到车位纵向中心线切向）
    % ------------------------------------------------------------ %
    if isfield(veh,'SLOT_YAW') && ~isnan(veh.SLOT_YAW) && isfield(cfg,'YAW_ALIGN_COST')
        yaw_err = mod2pi(pth - veh.SLOT_YAW);
        cost = cost + cfg.YAW_ALIGN_COST * (yaw_err^2);
    end

    % ------------------------------------------------------------ %
    % 新增：最小间隙软惩罚（通用：对齐到所有障碍线/边线）
    % ------------------------------------------------------------ %
    if isfield(cfg,'D_SAFE') && isfield(cfg,'CLEARANCE_COST') && ~isinf(dminClear)
        clear_pen = max(0, cfg.D_SAFE - dminClear);
        % 使用线性惩罚比平方更“有力”，避免代价项被STEER项淹没
        cost = cost + cfg.CLEARANCE_COST * clear_pen;
    end
    
    % rev_flag：一旦出现倒车（D<0）就置1，并在后续保持
    prev_rev = 0;
    if size(wknode,2) >= 10
        prev_rev = wknode(10);
    end
    rev_flag = prev_rev | (D < 0);

    tnode = [px,py,pth,cost,xidx,yidx,thidx,D,delta,rev_flag];
end

function [x,y,theta] = VehicleDynamic(x,y,theta,D,delta,L)
    x = x+D*cos(theta);
    y = y+D*sin(theta);
    theta = theta+D/L*tan(delta);
    theta = mod2pi(theta);
end

function v = mod2pi(x)
    v = rem(x,2*pi);
    if v < -pi
        v = v+2*pi;
    elseif v > pi
        v = v-2*pi;
    end
end

function [x,y,th,D,delta] = getFinalPath(StartIdx, lastNode, path,PathTab,veh,cfg) 
    node_x = lastNode(5:7);
    nodes = lastNode([5,6,7,1,2,3,8,9,10]);
    
    while ~isequal(node_x, StartIdx)
        node = PathTab(node_x(1),node_x(2),node_x(3),:);
        node = node(:)';
        nodes = [nodes; node];
        node_x = node(1:3);
    end
    
    nodes(end, :) = [];
    nodes = flip(nodes);
    
    if ~isempty(path) && isprop(path,'radius') && ~isnan(path.radius)
        rmin = path.radius;
    else
        rmin = veh.MIN_CIRCLE;
    end

    % RS段对应的转角幅值应与半径一致：delta = atan(WB/R)
    smax = min(veh.MAX_STEER, atan(veh.WB / rmin));
    mres = cfg.MOTION_RESOLUTION;
    gres = cfg.XY_GRID_RESOLUTION;
    
    nlist = floor(gres*1.5/cfg.MOTION_RESOLUTION)+1;
    
    x = [];
    y = [];
    th = [];
    D = [];
    delta = [];
    flag = 0;
    
    if size(nodes,1) >= 2
        for i = 1:size(nodes,1)-1
            tnode = nodes(i,:);
            ttnode = nodes(i+1,:);
            
            px = tnode(4);
            py = tnode(5);
            pth = tnode(6);
            
            cur_D = ttnode(7);
            cur_Delta = ttnode(8);
            
            x = [x, px];
            y = [y, py];
            th = [th, pth];
            D = [D, cur_D];
            delta = [delta, cur_Delta];
            
            for idx = 1:nlist
                [px,py,pth] = VehicleDynamic(px,py,pth,cur_D,cur_Delta,veh.WB);
                x = [x, px];
                y = [y, py];
                th = [th, pth];
                D = [D, cur_D];
                delta = [delta, cur_Delta];
            end
            
            if i ~= size(nodes,1)-1
                x(end) = [];
                y(end) = [];
                th(end) = [];
                D(end) = [];
                delta(end) = [];
            end
        end
    else
        flag = 1;
        tnode = nodes(1,:);
        px = tnode(4);
        py = tnode(5);
        pth = tnode(6);
        x = [x, px];
        y = [y, py];
        th = [th, pth];
    end
    
    types = path.type;
    t = rmin*path.t;
    u = rmin*path.u;
    v = rmin*path.v;
    w = rmin*path.w;
    segs = [t,u,v,w,rmin*path.x];
    
    for i = 1:5
        if segs(i) == 0
            continue
        end
        s = sign(segs(i));
        tdelta = calcSteerFromType(types(i), smax);
        
        if flag == 1
            D = [D, s*mres];
            delta = [delta, tdelta];
            flag = 0;
        end
        
        for idx = 1:round(abs(segs(i))/mres)                
            [px,py,pth] = VehicleDynamic(px,py,pth,s*mres,tdelta,veh.WB);
            x = [x, px];
            y = [y, py];
            th = [th, pth];
            D = [D, s*mres];
            delta = [delta, tdelta];         
        end
    end
end

function delta = calcSteerFromType(type, smax)
    switch type
        case 'S'
            delta = 0;
        case 'L'
            delta = smax;
        case 'R'
            delta = -smax;
        otherwise
            delta = 0;
    end
end

% 极其稀疏的RS路径碰撞检测
function pth = pathCollisionSparse(Start, path, veh, cfg, obstline)
    if isempty(path)
        pth = [];
        return
    end

    if isprop(path,'radius') && ~isnan(path.radius)
        rmin = path.radius;
    else
        rmin = veh.MIN_CIRCLE;
    end
    types = path.type;
    t = rmin*path.t;
    u = rmin*path.u;
    v = rmin*path.v;
    w = rmin*path.w;
    x = rmin*path.x;
    segs = [t,u,v,w,x];
    
    pvec = Start;
    for i = 1:5
        if segs(i) == 0
            continue
        end
        px = pvec(1);
        py = pvec(2);
        pth = pvec(3);
        
        s = sign(segs(i));
        mres = cfg.MOTION_RESOLUTION;
        D = s*mres;
        
        % RS段转角应与半径一致
        smax = min(veh.MAX_STEER, atan(veh.WB / rmin));
        delta = calcSteerFromType(types(i), smax);
        
        % 只检测每10步和终点
        num_steps = round(abs(segs(i))/mres);
        for idx = 1:num_steps              
            [px,py,pth] = VehicleDynamic(px,py,pth,D,delta,veh.WB);
            if rem(idx,3) == 0 || idx == num_steps
                tvec = [px,py,pth];
                if VehicleCollisionCheck(tvec,obstline,veh)
                    pth = [];
                    return
                end
            end
        end
        pvec = [px,py,pth];
    end
end

% 计算 RS 路径在稀疏采样点上的最小间隙（用于 RS 接管阶段的硬筛选）
function dmin = pathMinClearanceSparse(Start, path, veh, cfg, obstline)
    if isempty(path)
        dmin = inf;
        return
    end

    if isprop(path,'radius') && ~isnan(path.radius)
        rmin = path.radius;
    else
        rmin = veh.MIN_CIRCLE;
    end

    types = path.type;
    t = rmin*path.t;
    u = rmin*path.u;
    v = rmin*path.v;
    w = rmin*path.w;
    x = rmin*path.x;
    segs = [t,u,v,w,x];

    pvec = Start;
    dmin = inf;

    mres = cfg.MOTION_RESOLUTION;
    smax = min(veh.MAX_STEER, atan(veh.WB / rmin));

    for i = 1:5
        if segs(i) == 0
            continue
        end

        px = pvec(1);
        py = pvec(2);
        pth = pvec(3);

        s = sign(segs(i));
        D = s*mres;

        delta = calcSteerFromType(types(i), smax);

        num_steps = round(abs(segs(i))/mres);
        for idx = 1:num_steps
            [px,py,pth] = VehicleDynamic(px,py,pth,D,delta,veh.WB);
            % 每步都更新，避免漏掉“极小间隙”瞬间
            dmin = min(dmin, minDistVehicleToObstLine([px,py,pth], obstline, veh));
        end

        pvec = [px,py,pth];
    end
end

% 计算车辆矩形四条边到 ObstLine 中所有线段的最小距离
% pVec: [x,y,theta]，veh: 车辆参数
function dmin = minDistVehicleToObstLine(pVec, obstline, veh)
    W = veh.W;
    LF = veh.LF;
    LB = veh.LB;

    Pos = pVec(1:2);
    theta = pVec(3);
    dcm = angle2dcm(-theta, 0, 0);

    Cornerfl = dcm*[LF, W/2, 0]';
    Cornerfl = Cornerfl(1:2)'+Pos;
    Cornerfr = dcm*[LF, -W/2, 0]';
    Cornerfr = Cornerfr(1:2)'+Pos;
    Cornerrl = dcm*[-LB, W/2, 0]';
    Cornerrl = Cornerrl(1:2)'+Pos;
    Cornerrr = dcm*[-LB, -W/2, 0]';
    Cornerrr = Cornerrr(1:2)'+Pos;

    P1 = Cornerfl; P2 = Cornerfr; P3 = Cornerrr; P4 = Cornerrl;
    edges = [1 2; 2 3; 3 4; 4 1];
    pts = [P1; P2; P3; P4];

    dmin = inf;
    for ei = 1:size(edges,1)
        a = pts(edges(ei,1),:);
        b = pts(edges(ei,2),:);
        for j = 1:size(obstline,1)
            c = [obstline(j,1), obstline(j,2)];
            d = [obstline(j,3), obstline(j,4)];
            dij = segmentSegmentDistance2D(a, b, c, d);
            if dij < dmin
                dmin = dij;
            end
        end
    end
end

% 计算2D中两线段最短距离
function dist = segmentSegmentDistance2D(P1, P2, Q1, Q2)
    u = P2 - P1;
    v = Q2 - Q1;
    w = P1 - Q1;

    a = dot(u, u);
    b = dot(u, v);
    c = dot(v, v);
    d = dot(u, w);
    e = dot(v, w);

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
