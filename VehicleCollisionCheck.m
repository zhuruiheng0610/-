% VehicleCollisionCheck.m 文件
% 这个文件实现了车辆与障碍物的碰撞检测功能
% 使用分离轴定理(SAT)进行矩形（车辆）与线段（障碍物）的碰撞检测

% 主函数：检查车辆当前位置是否与障碍物线段发生碰撞
% 输入：pVec - 车辆状态向量 [x, y, theta]（车辆后轴中心点的位置和航向）
%       ObstLine - 障碍物线段数组，每行表示一条线段：[x1, y1, x2, y2]
%       Vehicle - 车辆参数结构体
% 输出：isCollision - 布尔值，true表示发生碰撞，false表示无碰撞
function isCollision = VehicleCollisionCheck(pVec,ObstLine,Vehicle)
    % 步骤1：从车辆参数中提取车辆尺寸
    W = Vehicle.W;      % 车辆宽度
    LF = Vehicle.LF;    % 车辆前悬长度（后轴中心到车辆前端的距离）
    LB = Vehicle.LB;    % 车辆后悬长度（后轴中心到车辆后端的距离）
    
    % 步骤2：定义车辆四个角点在车辆局部坐标系中的位置（相对于后轴中心）
    % 车辆局部坐标系：x轴指向车辆前方，y轴指向车辆左侧
    % 车辆后轴中心为原点(0,0)
    Cornerfl = [LF, W/2];   % 前左角点
    Cornerfr = [LF, -W/2];  % 前右角点
    Cornerrl = [-LB, W/2];  % 后左角点
    Cornerrr = [-LB, -W/2]; % 后右角点
    
    % 步骤3：获取车辆的全局位置和航向
    Pos = pVec(1:2);    % 车辆后轴中心的全局坐标 [x, y]
    theta = pVec(3);    % 车辆航向角（相对于全局x轴）
    
    % 步骤4：将车辆角点从局部坐标系转换到全局坐标系
    % 创建旋转矩阵（从全局坐标系旋转到局部坐标系，这里使用负theta）
    dcm = angle2dcm(-theta, 0, 0);
    
    % 转换前左角点
    tvec = dcm*[Cornerfl';0];  % 旋转到全局坐标系
    tvec = tvec';
    Cornerfl = tvec(1:2)+Pos;  % 加上平移分量
    
    % 转换前右角点
    tvec = dcm*[Cornerfr';0];
    tvec = tvec';
    Cornerfr = tvec(1:2)+Pos;
    
    % 转换后左角点
    tvec = dcm*[Cornerrl';0];
    tvec = tvec';
    Cornerrl = tvec(1:2)+Pos;
    
    % 转换后右角点
    tvec = dcm*[Cornerrr';0];
    tvec = tvec';
    Cornerrr = tvec(1:2)+Pos;
    
    % 步骤5：构建车辆矩形的四条边
    % 每条边由两个角点表示：[起点x, 起点y, 终点x, 终点y]
    Rect = [];
    Rect(end+1,:) = [Cornerfl, Cornerfr];  % 前边
    Rect(end+1,:) = [Cornerfr, Cornerrr];  % 右边
    Rect(end+1,:) = [Cornerrr, Cornerrl];  % 后边
    Rect(end+1,:) = [Cornerrl, Cornerfl];  % 左边
    
    % 步骤6：初始化碰撞标志为false
    isCollision = false;
    
    % 步骤7：遍历所有障碍物线段，检查是否与车辆矩形发生碰撞
    for i = 1:length(ObstLine)
        % 调用RectLineCollisionCheck函数检查当前障碍物线段与车辆矩形的碰撞
        isCollision = RectLineCollisionCheck(Rect, ObstLine(i,:));
        
        % 如果发生碰撞，立即返回true，无需检查其他障碍物
        if isCollision == true
            return
        end
    end
end

% 辅助函数1：检查矩形与线段是否碰撞
% 输入：Rect - 车辆矩形的四条边，每行：[x1, y1, x2, y2]
%       Line - 障碍物线段，格式：[x1, y1, x2, y2]
% 输出：isCollision - 布尔值，true表示发生碰撞，false表示无碰撞
function isCollision = RectLineCollisionCheck(Rect, Line)
    % 使用分离轴定理(SAT)进行碰撞检测
    % 首先以障碍物线段的方向为参考轴进行投影
    isCollision = SATCheckObj2Line(Rect, Line, Line);
    if isCollision == false
        return  % 如果在该轴上已经分离，则无碰撞
    else
        % 然后以车辆矩形的第一条边（前边）为参考轴进行投影
        isCollision = SATCheckObj2Line(Rect, Line, Rect(1,:));
        if isCollision == false
            return  % 如果在该轴上已经分离，则无碰撞
        else
            % 最后以车辆矩形的第二条边（右边）为参考轴进行投影
            isCollision = SATCheckObj2Line(Rect, Line, Rect(2,:));
            % 注意：对于矩形，只需要检查两条垂直的边即可
        end
    end
end

% 辅助函数2：分离轴定理检查物体与线段的碰撞
% 输入：Object - 物体的边集合（这里是矩形的四条边），每行：[x1, y1, x2, y2]
%       workLine - 工作线段（障碍物线段），格式：[x1, y1, x2, y2]
%       refLine - 参考线段（用于确定投影轴的方向），格式：[x1, y1, x2, y2]
% 输出：isCollision - 布尔值，true表示发生碰撞，false表示无碰撞
function isCollision = SATCheckObj2Line(Object, workLine, refLine)
    % 步骤1：计算参考线段的方向角，确定投影轴
    theta = atan2(refLine(4)-refLine(2), refLine(3)-refLine(1));
    
    % 步骤2：创建旋转矩阵，将坐标旋转到投影轴的坐标系
    dcm = angle2dcm(theta, 0, 0);
    
    % 步骤3：将工作线段（障碍物线段）的两个端点旋转到投影轴坐标系
    pStart = dcm*[workLine(1:2)'; 0];
    pEnd = dcm*[workLine(3:4)'; 0];
    
    % 步骤4：计算工作线段在投影轴坐标系下的投影范围（x和y方向）
    % 注意：在投影轴坐标系下，我们主要关注x坐标的投影范围
    LineMinx = min(pStart(1), pEnd(1));
    LineMaxx = max(pStart(1), pEnd(1));
    LineMiny = min(pStart(2), pEnd(2));
    LineMaxy = max(pStart(2), pEnd(2));
    
    % 步骤5：计算物体（车辆矩形）在投影轴坐标系下的投影范围
    dim = size(Object);
    % 初始化物体投影范围
    objLineMinx = inf;
    objLineMaxx = 0;
    objLineMiny = inf;
    objLineMaxy = 0;
    
    % 遍历物体的每条边，计算投影范围
    for i = 1:dim(1)
        % 将物体边的起点旋转到投影轴坐标系
        objpStart = dcm*[Object(i,1:2) 0]';
        % 将物体边的终点旋转到投影轴坐标系
        objpEnd = dcm*[Object(i,3:4) 0]';
        
        % 更新物体在投影轴坐标系下的x和y方向的范围
        objLineMinx = min([objLineMinx, objpStart(1), objpEnd(1)]);
        objLineMaxx = max([objLineMaxx, objpStart(1), objpEnd(1)]);
        objLineMiny = min([objLineMiny, objpStart(2), objpEnd(2)]);
        objLineMaxy = max([objLineMaxy, objpStart(2), objpEnd(2)]);
    end
    
    % 步骤6：检查投影是否重叠（分离轴定理的核心）
    % 如果两个投影在任何轴上都不重叠，则物体不碰撞
    isCollision = true;
    
    % 检查x轴方向的投影是否分离
    if LineMinx > objLineMaxx || LineMaxx < objLineMinx || ...
            LineMiny > objLineMaxy || LineMaxy < objLineMiny
        isCollision = false;  % 投影分离，无碰撞
        return
    end
    % 如果所有检查都通过，则投影重叠，存在碰撞可能
end

% 算法原理说明：
% 1. 分离轴定理(SAT)用于检测两个凸多边形是否碰撞
% 2. 对于矩形和线段的检测，只需要检查三个轴：
%    - 线段的方向轴
%    - 矩形的两个垂直边方向轴
% 3. 将两个物体投影到每个轴上，如果存在一个轴上投影不重叠，则物体不碰撞
% 4. 如果所有轴上的投影都重叠，则物体碰撞