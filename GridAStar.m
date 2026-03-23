% GridAStar.m 文件
% 这个文件实现了基于网格的A*算法，用于计算从任意网格点到目标点的最小代价（距离）
% 主要用于在混合A*算法中提供启发式函数（heuristic）

% 主函数：计算代价地图（costmap），每个格子的值表示从该点到目标点的最小代价
% 输入：obstlist - 障碍物点列表（每行一个[x,y]坐标）
%       goal - 目标点坐标 [gx, gy]
%       gres - 网格分辨率（每个格子的大小，单位：米）
%       cfg - 配置参数（用于获取地图边界）
% 输出：costmap - 代价地图矩阵，每个元素表示对应网格到目标点的最小代价
function costmap = GridAStar(obstlist,goal,gres,cfg)
    % 步骤1：使用配置参数中的边界来计算障碍物地图
    % 这样确保与HybridAStar使用相同的地图范围
    minx = cfg.MINX;
    miny = cfg.MINY;
    maxx = cfg.MAXX;
    maxy = cfg.MAXY;
    
    % 计算地图尺寸（与HybridAStar一致）
    xwidth = ceil((maxx - minx) / gres);
    ywidth = ceil((maxy - miny) / gres);
    
    % 初始化障碍物地图
    obmap = zeros(ywidth, xwidth);
    
    % 遍历每个网格，标记障碍物
    for i = 1:ywidth      % 遍历行
        for j = 1:xwidth  % 遍历列
            % 计算当前网格中心点的世界坐标
            ix = minx + (j - 0.5) * gres; % 网格中心的x坐标
            iy = miny + (i - 0.5) * gres; % 网格中心的y坐标
            
            % 使用knnsearch找到离当前网格中心最近的障碍物点的距离
            [~, D] = knnsearch(obstlist, [ix, iy]);
            
            % 如果最近距离小于阈值（0.5），则认为该网格被障碍物占据
            if D < 0.5
                obmap(i, j) = 1; % 标记为障碍物
            end
        end
    end
    
    % 步骤2：将目标点的世界坐标转换为网格坐标
    gx = goal(1); % 目标点的x坐标
    gy = goal(2); % 目标点的y坐标
    
    % 计算目标点所在的网格索引
    xidx = ceil((gx - minx) / gres);
    yidx = ceil((gy - miny) / gres);
    
    % 确保索引在有效范围内
    xidx = max(1, min(xidx, xwidth));
    yidx = max(1, min(yidx, ywidth));
    
    % 设置目标网格位置
    goalIdx = [yidx, xidx];
    
    % 步骤3：初始化代价地图，大小与障碍物地图相同，初始值为0
    costmap = zeros(size(obmap)); 
    
    % 步骤4：获取地图尺寸
    dim = size(obmap);     
    
    % 步骤5：遍历地图中的每个网格，计算到目标点的最小代价
    for i = 1:dim(1)        % 遍历行
        for j = 1:dim(2)    % 遍历列
            % 如果当前网格是障碍物，代价设为无穷大，跳过
            if obmap(i, j) == 1
                costmap(i, j) = inf;
                continue
            % 如果当前网格是目标点，代价为0（已经初始化为0），跳过
            elseif i == goalIdx(1) && j == goalIdx(2)
                continue
            end            
            
            % 当前网格作为起点
            start = [i, j];
            % 使用A*搜索算法计算从当前起点到目标点的最小代价
            cost = AStarSearch(start, goalIdx, obmap);
            % 将计算得到的代价存入代价地图
            costmap(i, j) = cost;
        end
    end    
end

% A*搜索算法：计算从起点到目标点的最小代价
% 输入：start - 起点网格坐标 [行, 列]
%       goal - 目标点网格坐标 [行, 列]
%       obmap - 障碍物地图（1表示障碍物，0表示空闲）
% 输出：cost - 从起点到目标点的最小代价
function cost = AStarSearch(start,goal,obmap)
    % 获取地图尺寸
    dim = size(obmap);
    
    % 初始化网格信息矩阵
    % Grids(i,j,1) - 父节点的行坐标
    % Grids(i,j,2) - 父节点的列坐标
    % Grids(i,j,3) - 启发式代价（到目标点的估计距离）
    % Grids(i,j,4) - 实际代价（从起点到当前点的距离）
    Grids = zeros(dim(1),dim(2),4);
    
    % 初始化所有网格的信息
    for i = 1:dim(1)
        for j = 1:dim(2)
            Grids(i,j,1) = i;  % 父节点行坐标初始化为自身
            Grids(i,j,2) = j;  % 父节点列坐标初始化为自身
            % 启发式代价：当前点到目标点的欧几里得距离
            Grids(i,j,3) = norm(([i,j]-goal));
            Grids(i,j,4) = inf; % 实际代价初始化为无穷大
        end
    end
    
    % 初始化开放列表（待探索节点），将起点加入
    Open = [start];
    % 设置起点的实际代价为0
    Grids(start(1),start(2),4) = 0;
    % 初始化关闭列表（已探索节点），为空
    Close = [];
    
    % A*主循环：当开放列表不为空时继续搜索
    while ~isempty(Open)
        % 从开放列表中弹出代价最小的节点作为当前工作节点
        [wknode,Open] = PopOpen(Open,Grids);
        % 更新当前节点的相邻节点信息
        [Grids,Open,Close] = Update(wknode,goal,obmap,Grids,Open,Close);
        % 将当前节点加入关闭列表
        Close(end+1,:) = wknode;
    end
    
    % 计算从起点到目标点的总代价 = 启发式代价 + 实际代价
    cost = Grids(goal(1),goal(2),3)+Grids(goal(1),goal(2),4);
end

% 更新函数：处理当前节点的相邻节点
% 输入：wknode - 当前工作节点 [行, 列]
%       goal - 目标点 [行, 列]
%       obmap - 障碍物地图
%       Grids - 网格信息矩阵
%       Open - 开放列表
%       Close - 关闭列表
% 输出：Grids - 更新后的网格信息矩阵
%       Open - 更新后的开放列表
%       Close - 更新后的关闭列表
function [Grids,Open,Close] = Update(wknode,goal,obmap,Grids,Open,Close)
    % 获取地图尺寸
    dim = size(obmap);
    
    % 遍历当前节点的8个相邻节点（包括对角线）
    for i = -1:1
        for j = -1:1
            % 计算相邻节点的坐标
            adjnode = wknode+[i,j];
            row = adjnode(1); % 相邻节点的行
            col = adjnode(2); % 相邻节点的列
            
            % 跳过当前节点自身
            if i == 0 && j == 0
                continue
            % 检查行索引是否越界
            elseif row < 1 || row > dim(1)
                continue
            % 检查列索引是否越界
            elseif col < 1 || col > dim(2)
                continue
            % 检查相邻节点是否为障碍物
            elseif obmap(row,col) == 1
                continue
            end
            
            % 计算从当前节点到相邻节点的临时代价
            tcost = Grids(wknode(1),wknode(2),4)+norm([i,j]);
            
            % 如果新计算的代价比已有的代价更小，则更新相邻节点的信息
            if Grids(row,col,4) > tcost
                % 更新父节点为当前节点
                Grids(row,col,1) = wknode(1);
                Grids(row,col,2) = wknode(2);
                % 更新实际代价
                Grids(row,col,4) = tcost;
                
                % 如果相邻节点不在开放列表中，且不是目标点，则加入开放列表
                if ~ismember(adjnode,Open,'rows') && ~isequal(adjnode,goal)
                    Open(end+1,:) = adjnode;
                end
                
                % 如果相邻节点在关闭列表中，则从关闭列表中移除（因为找到了更优路径）
                if isempty(Close)
                    % 关闭列表为空，不做操作
                elseif ismember(adjnode,Close,'rows')
                    [~,rIdx] = ismember(adjnode,Close,'rows');
                    Close(rIdx,:) = [];
                end
            end
        end
    end
end

% 弹出函数：从开放列表中弹出代价最小的节点
% 输入：Open - 开放列表（每行是一个节点坐标）
%       Grids - 网格信息矩阵
% 输出：wknode - 代价最小的节点
%       Open - 弹出节点后的开放列表
function [wknode,Open] = PopOpen(Open,Grids)
    % 初始化最小代价为无穷大
    mincost = inf;
    % 初始化最小代价节点的索引
    minidx = 1;
    
    % 遍历开放列表中的所有节点
    for i = 1:size(Open,1)
        node = Open(i,:);
        % 计算当前节点的总代价 = 启发式代价 + 实际代价
        tcost = Grids(node(1),node(2),3)+Grids(node(1),node(2),4);
        % 如果当前节点的总代价小于已知最小代价，则更新
        if tcost < mincost
            minidx = i;
            mincost = tcost;
        end
    end
    
    % 获取代价最小的节点
    wknode = Open(minidx,:);
    % 从开放列表中移除该节点
    Open(minidx,:) = [];
end
