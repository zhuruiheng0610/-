% FindRSPath.m 文件
% 这个文件实现了Reeds-Shepp路径规划算法，用于在已知起点和终点位置/姿态的情况下，计算最短的可行路径
% 路径由圆弧(Curve)和直线(Straight)段组成，共5种基本类型

% 主函数：计算从(0,0,0)到目标点(x,y,phi)的最短Reeds-Shepp路径
% 输入：x, y - 目标点的坐标；phi - 目标点的航向角；veh - 车辆参数结构体
% 输出：path - 路径结构体，包含路径类型和各段长度信息
function path = FindRSPath(x,y,phi,veh,varargin)
    % FindRSPath 支持可选指定RS曲线半径：
    %   path = FindRSPath(x,y,phi,veh)                -> 使用 veh.MIN_CIRCLE
    %   path = FindRSPath(x,y,phi,veh,rs_radius)      -> 使用 rs_radius
    if ~isempty(varargin)
        rs_radius = varargin{1};
    else
        rs_radius = veh.MIN_CIRCLE;
    end

    rmin = rs_radius; % RS曲线圆弧半径（米）
    x = x/rmin; % 归一化x坐标（以该半径为单位）
    y = y/rmin; % 归一化y坐标（以该半径为单位）
    
    % 尝试5种不同的Reeds-Shepp路径类型，找出可行的最短路径
    [isok1,path1] = CSC(x,y,phi);   % 类型1: 曲线-直线-曲线 (C-S-C)
    [isok2,path2] = CCC(x,y,phi);   % 类型2: 曲线-曲线-曲线 (C-C-C)
    [isok3,path3] = CCCC(x,y,phi);  % 类型3: 曲线-曲线-曲线-曲线 (C-C-C-C)
    [isok4,path4] = CCSC(x,y,phi);  % 类型4: 曲线-曲线-直线-曲线 (C-C-S-C)
    [isok5,path5] = CCSCC(x,y,phi); % 类型5: 曲线-曲线-直线-曲线-曲线 (C-C-S-C-C)
    
    % 收集所有路径类型的可行性状态
    isoks = [isok1, isok2, isok3, isok4, isok5];
    % 收集所有路径
    paths = {path1, path2, path3, path4, path5};
    
    % 初始化最短路径长度为无穷大
    Lmin = inf;
    path = []; % 默认：不可行
    
    % 遍历所有路径类型，找出可行的最短路径
    for i = 1:5
        if isoks(i) == true
            elem = paths{i}; % 获取当前路径
            % 如果当前路径长度小于已知最短长度，则更新最短路径
            if Lmin > elem.totalLength
                Lmin = elem.totalLength;
                path = elem;
            end
        end
    end

    % 记录该RS路径使用的半径，方便后续碰撞检测/轨迹生成一致使用
    if ~isempty(path)
        path.radius = rmin;
    end

%     PlotPath(path,veh); % 这行被注释掉了，可用于绘制路径
end

% 辅助函数：将角度归一化到[-π, π]区间
function v = mod2pi(x)
    v = rem(x,2*pi); % 取余数，使角度在[-2π, 2π]之间
    if v < -pi
        v = v+2*pi; % 如果小于-π，加2π使其在[-π, π]之间
    elseif v > pi
        v = v-2*pi; % 如果大于π，减2π使其在[-π, π]之间
    end
end

% 辅助函数：计算tau和omega参数，用于Reeds-Shepp路径计算
function [tau,omega] = tauOmega(u,v,xi,eta,phi)
    delta = mod2pi(u-v); % 计算u和v的差值并归一化
    A = sin(u)-sin(delta);
    B = cos(u)-cos(delta)-1;
    t1 = atan2(eta*A-xi*B,xi*A+eta*B); % 计算tau的候选值
    t2 = 2*(cos(delta)-2*cos(v)-2*cos(u))+3; % 判别式
    
    % 根据判别式的值确定tau
    if t2 < 0
        tau = mod2pi(t1+pi); % 如果判别式小于0，tau取t1+π
    else
        tau = mod2pi(t1); % 否则tau取t1
    end
    
    % 计算omega
    omega = mod2pi(tau-u+v-phi);
end

% 公式8.1: L+S+L+ 路径（左转+直线+左转）
function [isok,t,u,v] = LpSpLp(x,y,phi)
    % 将笛卡尔坐标转换为极坐标
    [t,u] = cart2pol(x-sin(phi),y-1+cos(phi));
    if t >= 0 % 如果t非负
        v = mod2pi(phi-t); % 计算v
        if v >= 0 % 如果v非负
            isok = true; % 路径可行
            return
        end
    end
    % 如果路径不可行，返回默认值
    isok = false;
    t = 0;
    u = 0;
    v = 0;
end

% 公式8.2: L+S+R+ 路径（左转+直线+右转）
function [isok,t,u,v] = LpSpRp(x,y,phi)
    [t1,u1] = cart2pol(x+sin(phi),y-1-cos(phi));
    if u1^2 >= 4 % 检查条件是否满足
        u = sqrt(u1^2-4); % 计算u
        theta = atan2(2,u); % 计算角度theta
        t = mod2pi(t1+theta); % 计算t
        v = mod2pi(t-phi); % 计算v
        if t >= 0 && v >= 0 % 检查t和v是否非负
            isok = true;
            return
        end
    end
    isok = false;
    t = 0;
    u = 0;
    v = 0;
end

% CSC类型路径规划函数：曲线-直线-曲线
function [isok,path] = CSC(x,y,phi)
    Lmin = inf; % 初始化最小路径长度为无穷大
    type = repmat('N',[1,5]); % 初始化路径类型为'NNNNN'
    path = RSPath(type,0,0,0,0,0); % 创建默认路径对象
    
    % 尝试L+S+L+路径（左转+直线+左转）
    [isok,t,u,v] = LpSpLp(x,y,phi);
    if isok
        L = abs(t)+abs(u)+abs(v); % 计算路径总长度
        if Lmin > L
            Lmin = L;
            % 创建RSPath对象，类型15对应L+S+L+
            path = RSPath(RSPath.Types(15,:),t,u,v,0,0);
        end
    end
    
    % timeflip变换：将路径反向，起点和终点互换
    [isok,t,u,v] = LpSpLp(-x,y,-phi); % timeflip
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(15,:),-t,-u,-v,0,0);
        end
    end
    
    % reflect变换：左右互换（左转变右转，右转变左转）
    [isok,t,u,v] = LpSpLp(x,-y,-phi); % reflect
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            % 类型16对应R+S+R+
            path = RSPath(RSPath.Types(16,:),t,u,v,0,0);
        end
    end
    
    % timeflip + reflect变换
    [isok,t,u,v] = LpSpLp(-x,-y,phi); % timeflp + reflect
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(16,:),-t,-u,-v,0,0);
        end
    end
    
    % 尝试L+S+R+路径（左转+直线+右转）
    [isok,t,u,v] = LpSpRp(x,y,phi);
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            % 类型13对应L+S+R+
            path = RSPath(RSPath.Types(13,:),t,u,v,0,0);
        end
    end
    
    [isok,t,u,v] = LpSpRp(-x,y,-phi); % timeflip
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(13,:),-t,-u,-v,0,0);
        end
    end
    
    [isok,t,u,v] = LpSpRp(x,-y,-phi); % reflect
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            % 类型14对应R+S+L+
            path = RSPath(RSPath.Types(14,:),t,u,v,0,0);
        end
    end
    
    [isok,t,u,v] = LpSpRp(-x,-y,phi); % timeflip + reflect
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(14,:),-t,-u,-v,0,0);
        end
    end
    
    % 如果没有找到可行路径，返回失败；否则返回成功
    if Lmin == inf
        isok = false;
    else
        isok = true;
    end
end

% 公式8.3/8.4: L+R-L- 路径（左转+右转+左转，第二段为反向）
function [isok,t,u,v] = LpRmL(x,y,phi)
    xi = x-sin(phi);
    eta = y-1+cos(phi);
    [theta,u1] = cart2pol(xi,eta);
    if u1 <= 4 % 检查条件是否满足
        u = -2*asin(u1/4); % 计算u
        t = mod2pi(theta+u/2+pi); % 计算t
        v = mod2pi(phi-t+u); % 计算v
        if t >= 0 && u <= 0 % 检查t和u的符号条件
            isok = true;
            return
        end
    end
    isok = false;
    t = 0;
    u = 0;
    v = 0;
end

% CCC类型路径规划函数：曲线-曲线-曲线
function [isok,path] = CCC(x,y,phi)
    Lmin = inf;
    type = repmat('N',[1,5]);
    path = RSPath(type,0,0,0,0,0);
    
    % 尝试L+R-L-路径
    [isok,t,u,v] = LpRmL(x,y,phi);
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            % 类型1对应L+R-L-
            path = RSPath(RSPath.Types(1,:),t,u,v,0,0);
        end
    end
    
    [isok,t,u,v] = LpRmL(-x,y,-phi); % timeflip
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(1,:),-t,-u,-v,0,0);
        end
    end
    
    [isok,t,u,v] = LpRmL(x,-y,-phi); % reflect
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            % 类型2对应R-L+R-
            path = RSPath(RSPath.Types(2,:),t,u,v,0,0);
        end
    end
    
    [isok,t,u,v] = LpRmL(-x,-y,phi); % timeflip + reflect
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(2,:),-t,-u,-v,0,0);
        end
    end
    
    % backwards: 考虑反向路径（从终点到起点）
    xb = x*cos(phi)+y*sin(phi);
    yb = x*sin(phi)-y*cos(phi);
    [isok,t,u,v] = LpRmL(xb,yb,phi);
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            % 注意：这里交换了t和v，因为路径反向
            path = RSPath(RSPath.Types(1,:),v,u,t,0,0);
        end
    end
    
    [isok,t,u,v] = LpRmL(-xb,yb,-phi); % timeflip
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(1,:),-v,-u,-t,0,0);
        end
    end
    
    [isok,t,u,v] = LpRmL(xb,-yb,-phi); % reflect
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(2,:),v,u,t,0,0);
        end
    end
    
    [isok,t,u,v] = LpRmL(-xb,-yb,phi); % timeflip + reflect
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(2,:),-v,-u,-t,0,0);
        end
    end
    
    if Lmin == inf
        isok = false;
    else
        isok = true;
    end
end

% 公式8.7: L+R+U-L-U-R- 路径（四段曲线路径）
function [isok,t,u,v] = LpRupLumRm(x,y,phi)
    xi = x+sin(phi);
    eta = y-1-cos(phi);
    rho = (2+sqrt(xi^2+eta^2))/4; % 计算rho参数
    if rho <= 1 % 检查条件是否满足
        u = acos(rho); % 计算u
        [t,v] = tauOmega(u,-u,xi,eta,phi); % 使用tauOmega函数计算t和v
        if t >= 0 && v <= 0 % 检查t和v的符号条件
            isok = true;
            return
        end
    end
    isok = false;
    t = 0;
    u = 0;
    v = 0;
end

% 公式8.8: L+R-U-L-U+R+ 路径（另一种四段曲线路径）
function [isok,t,u,v] = LpRumLumRp(x,y,phi)
    xi = x+sin(phi);
    eta = y-1-cos(phi);
    rho = (20-xi^2-eta^2)/16; % 计算rho参数
    if rho >= 0 && rho <= 1 % 检查条件是否满足
        u = -acos(rho); % 计算u
        if u >= pi/2 % 检查u的范围
            [t,v] = tauOmega(u,u,xi,eta,phi); % 使用tauOmega函数计算t和v
            if t >=0 && v >=0 % 检查t和v的符号条件
                isok = true;
                return
            end
        end
    end
    isok = false;
    t = 0;
    u = 0;
    v = 0;
end

% CCCC类型路径规划函数：曲线-曲线-曲线-曲线
function [isok,path] = CCCC(x,y,phi)
    Lmin = inf;
    type = repmat('N',[1,5]);
    path = RSPath(type,0,0,0,0,0);
    
    % 尝试L+R+U-L-U-R-路径
    [isok,t,u,v] = LpRupLumRm(x,y,phi);
    if isok
        L = abs(t)+2*abs(u)+abs(v); % 注意：u出现两次
        if Lmin > L
            Lmin = L;
            % 类型3对应L+R+U-L-U-R-
            path = RSPath(RSPath.Types(3,:),t,u,-u,v,0);
        end
    end
    
    [isok,t,u,v] = LpRupLumRm(-x,y,-phi); % timeflip
    if isok
        L = abs(t)+2*abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(3,:),-t,-u,u,-v,0);
        end
    end
    
    [isok,t,u,v] = LpRupLumRm(x,-y,-phi); % reflect
    if isok
        L = abs(t)+2*abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            % 类型4对应R-L-U+R+U+L-
            path = RSPath(RSPath.Types(4,:),t,u,-u,v,0);
        end
    end
    
    [isok,t,u,v] = LpRupLumRm(-x,-y,phi); % timeflip + reflect
    if isok
        L = abs(t)+2*abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(4,:),-t,-u,u,-v,0);
        end
    end
    
    % 尝试L+R-U-L-U+R+路径
    [isok,t,u,v] = LpRumLumRp(x,y,phi);
    if isok
        L = abs(t)+2*abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            % 类型3对应L+R-U-L-U+R+（注意u的符号不同）
            path = RSPath(RSPath.Types(3,:),t,u,u,v,0);
        end
    end
    
    [isok,t,u,v] = LpRumLumRp(-x,y,-phi); % timeflip
    if isok
        L = abs(t)+2*abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(3,:),-t,-u,-u,-v,0);
        end
    end
    
    [isok,t,u,v] = LpRumLumRp(x,-y,-phi); % reflect
    if isok
        L = abs(t)+2*abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            % 类型4对应R-L+U+R+U-L-
            path = RSPath(RSPath.Types(4,:),t,u,u,v,0);
        end
    end
    
    [isok,t,u,v] = LpRumLumRp(-x,-y,phi); % timeflip + reflect
    if isok
        L = abs(t)+2*abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(4,:),-t,-u,-u,-v,0);
        end
    end
    
    if Lmin == inf
        isok = false;
    else
        isok = true;
    end
end

% 公式8.9: L+R-S-L- 路径（曲线-曲线-直线-曲线）
function [isok,t,u,v] = LpRmSmLm(x,y,phi)
    xi = x-sin(phi);
    eta = y-1+cos(phi);
    [theta,rho] = cart2pol(xi,eta);
    if rho >= 2 % 检查条件是否满足
        r = sqrt(rho^2-4); % 计算r
        u = 2-r; % 计算u
        t = mod2pi(theta+atan2(r,-2)); % 计算t
        v = mod2pi(phi-pi/2-t); % 计算v
        if t >= 0 && u <= 0 && v <= 0 % 检查符号条件
            isok = true;
            return
        end
    end
    isok = false;
    t = 0;
    u = 0;
    v = 0;
end

% 公式8.10: L+R-S-R- 路径（曲线-曲线-直线-曲线，最后一段方向不同）
function [isok,t,u,v] = LpRmSmRm(x,y,phi)
    xi = x+sin(phi);
    eta = y-1-cos(phi);
    [theta,rho] = cart2pol(-eta,xi); % 注意坐标交换和符号
    if rho >= 2 % 检查条件是否满足
        t = theta; % t等于theta
        u = 2-rho; % 计算u
        v = mod2pi(t+pi/2-phi); % 计算v
        if t >= 0 && u <= 0 && v <= 0 % 检查符号条件
            isok = true;
            return
        end
    end
    isok = false;
    t = 0;
    u = 0;
    v = 0;
end

% CCSC类型路径规划函数：曲线-曲线-直线-曲线
function [isok,path] = CCSC(x,y,phi)
    Lmin = inf;
    type = repmat('N',[1,5]);
    path = RSPath(type,0,0,0,0,0);
    
    % 尝试L+R-S-L-路径
    [isok,t,u,v] = LpRmSmLm(x,y,phi);
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            % 类型5对应L+R-S-L-，注意第二段是固定角度-π/2（右转90度）
            path = RSPath(RSPath.Types(5,:),t,-pi/2,u,v,0);
        end
    end
    
    [isok,t,u,v] = LpRmSmLm(-x,y,-phi); % timeflip
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(5,:),-t,pi/2,-u,-v,0);
        end
    end
    
    [isok,t,u,v] = LpRmSmLm(x,-y,-phi); % reflect
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            % 类型6对应R-L-S-R-
            path = RSPath(RSPath.Types(6,:),t,-pi/2,u,v,0);
        end
    end
    
    [isok,t,u,v] = LpRmSmLm(-x,-y,phi); % timeflip + reflect
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(6,:),-t,pi/2,-u,-v,0);
        end
    end
    
    % 尝试L+R-S-R-路径
    [isok,t,u,v] = LpRmSmRm(x,y,phi);
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            % 类型9对应L+R-S-R-
            path = RSPath(RSPath.Types(9,:),t,-pi/2,u,v,0);
        end
    end
    
    [isok,t,u,v] = LpRmSmRm(-x,y,-phi); % timeflip
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(9,:),-t,pi/2,-u,-v,0);
        end
    end
    
    [isok,t,u,v] = LpRmSmRm(x,-y,-phi); % reflect
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            % 类型10对应R-L-S-L-
            path = RSPath(RSPath.Types(10,:),t,-pi/2,u,v,0);
        end
    end
    
    [isok,t,u,v] = LpRmSmRm(-x,-y,phi); % timeflip + reflect
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(10,:),-t,pi/2,-u,-v,0);
        end
    end
    
    % backwards: 考虑反向路径
    xb = x*cos(phi)+y*sin(phi);
    yb = x*sin(phi)-y*cos(phi);
    [isok,t,u,v] = LpRmSmLm(xb,yb,phi);
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            % 类型7对应L-S-R-L-，注意段顺序不同
            path = RSPath(RSPath.Types(7,:),v,u,-pi/2,t,0);
        end
    end
    
    [isok,t,u,v] = LpRmSmLm(-xb,yb,-phi); % timeflip
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(7,:),-v,-u,pi/2,-t,0);
        end
    end
    
    [isok,t,u,v] = LpRmSmLm(xb,-yb,-phi); % reflect
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            % 类型8对应R-S-L-R-
            path = RSPath(RSPath.Types(8,:),v,u,-pi/2,t,0);
        end
    end
    
    [isok,t,u,v] = LpRmSmLm(-xb,-yb,phi); % timeflip + reflect
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(8,:),-v,-u,pi/2,-t,0);
        end
    end
    
    % 尝试L+R-S-R-路径的反向版本
    [isok,t,u,v] = LpRmSmRm(xb,yb,phi);
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            % 类型11对应L-S-R-R-
            path = RSPath(RSPath.Types(11,:),v,u,-pi/2,t,0);
        end
    end
    
    [isok,t,u,v] = LpRmSmRm(-xb,yb,-phi); % timeflip
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(11,:),-v,-u,pi/2,-t,0);
        end
    end
    
    [isok,t,u,v] = LpRmSmRm(xb,-yb,-phi); % reflect
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            % 类型12对应R-S-L-L-
            path = RSPath(RSPath.Types(12,:),v,u,-pi/2,t,0);
        end
    end
    
    [isok,t,u,v] = LpRmSmRm(-xb,-yb,phi); % timeflip + reflect
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(12,:),-v,-u,pi/2,-t,0);
        end
    end
    
    if Lmin == inf
        isok = false;
    else
        isok = true;
    end
end

% 公式8.11: L+R-S-L-R+ 路径（曲线-曲线-直线-曲线-曲线）
function [isok,t,u,v] = LpRmSLmRp(x,y,phi)
    xi = x+sin(phi);
    eta = y-1-cos(phi);
    [~,rho] = cart2pol(xi,eta);
    if rho >= 2 % 检查条件是否满足
        u = 4-sqrt(rho^2-4); % 计算u
        if u <= 0 % 检查u的符号
            % 计算t
            t = mod2pi(atan2((4-u)*xi-2*eta,-2*xi+(u-4)*eta));
            v = mod2pi(t-phi); % 计算v
            if t >= 0 && v >= 0 % 检查符号条件
                isok = true;
                return
            end
        end
    end
    isok = false;
    t = 0;
    u = 0;
    v = 0;
end

% CCSCC类型路径规划函数：曲线-曲线-直线-曲线-曲线
function [isok,path] = CCSCC(x,y,phi)
    Lmin = inf;
    type = repmat('N',[1,5]);
    path = RSPath(type,0,0,0,0,0);
    
    % 尝试L+R-S-L-R+路径
    [isok,t,u,v] = LpRmSLmRp(x,y,phi);
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            % 类型17对应L+R-S-L-R+，包含两个-π/2的固定角度
            path = RSPath(RSPath.Types(17,:),t,-pi/2,u,-pi/2,v);
        end
    end
    
    % 注意：这里重复了相同的调用，应该是代码错误
    % 应该有不同的变换，但这里都用了相同的参数
    [isok,t,u,v] = LpRmSLmRp(x,y,phi); % timeflip
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(17,:),-t,pi/2,-u,pi/2,-v);
        end
    end
    
    [isok,t,u,v] = LpRmSLmRp(x,y,phi); % reflect
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            % 类型18对应R-L-S-R+L-
            path = RSPath(RSPath.Types(18,:),t,-pi/2,u,-pi/2,v);
        end
    end
    
    [isok,t,u,v] = LpRmSLmRp(x,y,phi); % timeflip + reflect
    if isok
        L = abs(t)+abs(u)+abs(v);
        if Lmin > L
            Lmin = L;
            path = RSPath(RSPath.Types(18,:),-t,pi/2,-u,pi/2,-v);
        end
    end
    
    if Lmin == inf
        isok = false;
    else
        isok = true;
    end
end

% 绘制路径函数（用于调试和可视化）
function PlotPath(path,veh)
    rmin = veh.MIN_CIRCLE; % 获取最小转弯半径
    type = path.type; % 路径类型字符串
    x = []; % 初始化x坐标数组
    y = []; % 初始化y坐标数组
    seg = [path.t,path.u,path.v,path.w,path.x]; % 获取各段长度
    pvec = [0,0,0]; % 当前位置和方向，初始为(0,0,0)
    
    for i = 1:5        
        if type(i) == 'S' % 如果是直线段
            theta = pvec(3); % 当前方向
            dl = rmin*seg(i); % 直线长度
            dvec = [dl*cos(theta), dl*sin(theta), 0]; % 位移向量
            % 生成直线上的点
            dx = pvec(1)+linspace(0,dvec(1));
            dy = pvec(2)+linspace(0,dvec(2));
            x = [x,dx];
            y = [y,dy];
            pvec = pvec+dvec; % 更新当前位置
            
        elseif type(i) == 'L' % 如果是左转圆弧
            theta = pvec(3); % 当前方向
            dtheta = seg(i); % 转角（弧度）
            % 计算圆心坐标
            cenx = pvec(1)-rmin*sin(theta);
            ceny = pvec(2)+rmin*cos(theta);
            % 生成圆弧上的点
            t = theta-pi/2+linspace(0,dtheta);
            dx = cenx+rmin*cos(t);
            dy = ceny+rmin*sin(t);
            x = [x,dx];
            y = [y,dy];
            theta = theta+dtheta; % 更新方向
            pvec = [dx(end),dy(end),theta]; % 更新当前位置和方向
            dl = dtheta; % 弧长
            
        elseif type(i) == 'R' % 如果是右转圆弧
            theta = pvec(3); % 当前方向
            dtheta = -seg(i); % 转角（弧度，注意右转为负）
            % 计算圆心坐标
            cenx = pvec(1)+rmin*sin(theta);
            ceny = pvec(2)-rmin*cos(theta);
            % 生成圆弧上的点
            t = theta+pi/2+linspace(0,dtheta);
            dx = cenx+rmin*cos(t);
            dy = ceny+rmin*sin(t);
            x = [x,dx];
            y = [y,dy];
            theta = theta+dtheta; % 更新方向
            pvec = [dx(end),dy(end),theta]; % 更新当前位置和方向
            dl = -dtheta; % 弧长（取正值）
            
        else
            % 对于其他类型（如'N'），不做任何操作
        end
        
        % 根据运动方向绘制不同颜色的路径
        if dl > 0 % 正向运动（前进）
            plot(dx,dy,'b');
        else % 反向运动（倒车）
            plot(dx,dy,'r');
        end
        hold on
    end
    
    axis equal % 设置坐标轴比例相等
    % 绘制起点和终点标记
    plot(0,0,'kx','LineWidth',2,'MarkerSize',10) % 起点
    plot(x(end),y(end),'ko', 'LineWidth',2,'MarkerSize',10) % 终点
    
    % 创建车辆标记
    veh = plot(x(1),y(1),'d','MarkerFaceColor','g','MarkerSize',10);
    
    % 以下代码被注释掉了，用于创建动画视频
    % writeVideo(videoFWriter,getframe);
    hold off
    pause(1)
    
    % 车辆沿路径移动的动画（被注释掉了）
    for k = 2:length(x)
        veh.XData = x(k);
        veh.YData = y(k);
        dl = norm([x(k)-x(k-1),y(k)-y(k-1)]);
        % writeVideo(videoFWriter,getframe);
        pause(dl)
    end    
end