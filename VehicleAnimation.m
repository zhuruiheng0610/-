% VehicleAnimation.m 文件（优化版本）
% 这个文件实现了车辆沿规划路径运动的动画功能，并将动画保存为视频文件
% 优化：修复图例线型与图像不一致的问题

% 主函数：生成车辆沿路径运动的动画
% 输入：x, y, theta - 路径点的坐标和航向角数组（后轴中心）
%       cfg - 配置参数结构体
%       veh - 车辆参数结构体
%       ObstInfo - 障碍物信息结构体
% 输出：无直接输出，但会生成动画窗口和视频文件
function VehicleAnimation(x,y,theta,cfg,veh, ObstInfo)
    % 步骤1：获取屏幕尺寸并创建全屏图形窗口（复用 figure(1)，避免产生空白figure）
    sz=get(0,'screensize');  % 获取当前屏幕的尺寸 [左, 下, 宽, 高]
    figure(1);
    clf;
    set(gcf,'outerposition',sz);  % 设置为全屏图形窗口
    
    % 步骤2：创建视频写入对象，用于保存动画为MP4文件
    videoFWriter = VideoWriter('Parking_Optimized.mp4','MPEG-4');  % 创建视频文件
    open(videoFWriter);  % 打开视频文件准备写入
    
    % 步骤3：绘制障碍物线段（停车场场景）
    ObstLine = ObstInfo.ObstLine;  % 获取障碍物线段列表
    
    % 绘制所有障碍物线段
    for i = 1:size(ObstLine, 1)
        x1 = ObstLine(i, 1);
        y1 = ObstLine(i, 2);
        x2 = ObstLine(i, 3);
        y2 = ObstLine(i, 4);
        h_obst = plot([x1, x2], [y1, y2], 'k-', 'LineWidth', 2);  % 黑色实线，线宽2
        hold on  % 保持当前图形
    end
    
    % 步骤4：设置图形属性
    axis equal  % 设置坐标轴比例相等，确保图形不变形
    xlim([cfg.MINX,cfg.MAXX]);  % 设置x轴范围
    ylim([cfg.MINY,cfg.MAXY]);  % 设置y轴范围
    grid on  % 显示网格
    xlabel('X [m]', 'FontSize', 12);  % x轴标签
    ylabel('Y [m]', 'FontSize', 12);  % y轴标签
    title('Automatic Parking - Reverse Parking (T-shape) [Optimized]', 'FontSize', 14, 'FontWeight', 'bold');  % 图形标题
    
    % 步骤5：绘制规划路径（后轴中点轨迹）- 使用蓝色虚线
    h_path = plot(x, y, 'b--', 'LineWidth', 2);  % 蓝色虚线路径（线宽2）
    
    % 步骤6：标记起点和终点
    h_start = plot(x(1), y(1), 'go', 'MarkerSize', 15, 'LineWidth', 3, 'MarkerFaceColor', 'g');  % 起点：绿色圆圈
    h_goal = plot(x(end), y(end), 'ro', 'MarkerSize', 15, 'LineWidth', 3, 'MarkerFaceColor', 'r');  % 终点：红色圆圈
    text(x(1), y(1)+0.8, 'START', 'FontSize', 12, 'Color', 'g', 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
    text(x(end), y(end)-0.8, 'GOAL', 'FontSize', 12, 'Color', 'r', 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
    
    % 步骤7：初始化车辆位置和方向（路径的起点）
    px = x(1);     % 路径起点的x坐标（后轴中心）
    py = y(1);     % 路径起点的y坐标（后轴中心）
    pth = theta(1);% 路径起点的航向角
    
    % 获取车辆在起点的轮廓坐标
    [vehx,vehy] = getVehTran(px,py,pth,veh);
    
    % 步骤8：绘制初始车辆轮廓（仅边线）和车辆后轴中心点
    h_veh = plot(vehx,vehy,'b-','LineWidth',1.5);  % 只绘制轮廓线，不填充颜色
    h_center = plot(px,py,'bx','MarkerSize',12,'LineWidth',3);  % 蓝色十字标记车辆后轴中心点
    
    % 步骤9：添加实时轨迹线（后轴中点的运动轨迹）
    % 初始化轨迹为起点
    h_traj = plot(px, py, 'm-', 'LineWidth', 2.5);  % 洋红色实线，表示已走过的轨迹
    
    % 避免车辆轮廓对象出现在图例中
    set(h_veh, 'HandleVisibility','off');
    
    % 图例：不再单独显示车辆轮廓，只显示轨迹与关键点
    lgd = legend([h_obst, h_path, h_traj, h_start, h_goal, h_center], ...
        {'障碍物', '规划路径', '实时轨迹', '起点', '终点', '后轴中心'}, ...
        'Location', 'best', 'FontSize', 10);
    set(lgd,'AutoUpdate','off');
    
    % 步骤10：捕获第一帧图像并写入视频
    img = getframe(gcf);  % 获取当前图形窗口的帧
    writeVideo(videoFWriter,img);  % 将帧写入视频文件
    
    % 步骤11：动画循环，沿着路径移动车辆
    % 初始化轨迹数组
    traj_x = px;
    traj_y = py;
    
    % 设定姿态采样步长，使得整个路径上绘制大约40个静态姿态
    pose_step = max(3, round(length(theta)/40));
    
    for i = 2:length(theta)  % 从路径的第二个点开始
        % 更新车辆位置和方向
        px = x(i);
        py = y(i);
        pth = theta(i);
        
        % 更新轨迹数组
        traj_x = [traj_x, px];
        traj_y = [traj_y, py];
        
        % 计算车辆在新位置的轮廓坐标
        [vehx,vehy] = getVehTran(px,py,pth,veh);
        
        % 更新车辆轮廓图形数据
        h_veh.XData = vehx;  % 更新车辆轮廓的x坐标
        h_veh.YData = vehy;  % 更新车辆轮廓的y坐标
        
        % 更新车辆后轴中心点标记
        h_center.XData = px;    % 更新标记的x坐标
        h_center.YData = py;    % 更新标记的y坐标
        
        % 更新实时轨迹线
        h_traj.XData = traj_x;  % 更新轨迹的x坐标
        h_traj.YData = traj_y;  % 更新轨迹的y坐标
        
        % 间隔一定步长，额外绘制当前时刻的车辆位置（静态姿态，仅边线）
        if mod(i, pose_step) == 0 || i == length(theta)
            [snapx,snapy] = getVehTran(px,py,pth,veh);
            plot(snapx,snapy,'Color',[0.5 0.5 0.5],'LineWidth',0.5);
        end
        
        % 捕获当前帧并写入视频
        img = getframe(gcf);  % 获取更新后的图形帧
        writeVideo(videoFWriter,img);  % 写入视频文件
        
        % pause(0.005)  % 这行被注释掉了，用于控制动画播放速度
        % 取消注释pause语句可以使动画播放更慢，便于观察
    end
    
    % 步骤12：完成动画，关闭视频文件
    close(videoFWriter);  % 关闭视频写入对象，确保视频文件被正确保存
    fprintf('动画完成！视频已保存为 Parking_Optimized.mp4\n');
end

% 辅助函数：计算车辆在给定位置和方向下的轮廓坐标
% 输入：x, y - 车辆后轴中心的全局坐标
%       theta - 车辆航向角（弧度）
%       veh - 车辆参数结构体
% 输出：x, y - 车辆轮廓的闭合多边形坐标（5个点，首尾相同）
function [x,y] = getVehTran(x,y,theta,veh)
    % 步骤1：从车辆参数中提取尺寸信息
    W = veh.W;      % 车辆宽度
    LF = veh.LF;    % 车辆前悬长度（后轴中心到车辆前端的距离）
    LB = veh.LB;    % 车辆后悬长度（后轴中心到车辆后端的距离）
    
    % 步骤2：定义车辆四个角点在车辆局部坐标系中的位置
    % 局部坐标系：原点在后轴中心，x轴指向车辆前方，y轴指向车辆左侧
    Cornerfl = [LF, W/2];   % 前左角点
    Cornerfr = [LF, -W/2];  % 前右角点
    Cornerrl = [-LB, W/2];  % 后左角点
    Cornerrr = [-LB, -W/2]; % 后右角点
    
    % 步骤3：获取车辆后轴中心的全局位置
    Pos = [x,y];  % 全局坐标
    
    % 步骤4：将角点从局部坐标系转换到全局坐标系
    % 创建旋转矩阵（从全局坐标系旋转到局部坐标系，使用负theta）
    dcm = angle2dcm(-theta, 0, 0);
    
    % 转换前左角点
    tvec = dcm*[Cornerfl';0];  % 旋转到全局方向
    tvec = tvec';              % 转置为行向量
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
    
    % 步骤5：构建车辆轮廓的闭合多边形坐标
    % 按顺序连接：前左→前右→后右→后左→前左（闭合）
    % 注意：这里重用了输入变量名x,y，但在函数内部这是局部变量
    x = [Cornerfl(1),Cornerfr(1),Cornerrr(1),Cornerrl(1),Cornerfl(1)];
    y = [Cornerfl(2),Cornerfr(2),Cornerrr(2),Cornerrl(2),Cornerfl(2)];
end

% 代码功能总结：
% 1. 创建全屏动画窗口，设置合适的坐标系范围
% 2. 绘制障碍物线段（停车场场景）
% 3. 绘制规划路径（后轴中点的蓝色虚线轨迹）
% 4. 标记起点和终点
% 5. 初始化车辆位置并绘制车辆轮廓
% 6. 通过循环更新车辆位置，生成动画效果
% 7. 绘制实时轨迹（后轴中点走过的洋红色实线轨迹）
% 8. 将动画保存为视频文件，便于后续查看和演示
% 9. 修复图例线型不一致问题：使用实际图形对象句柄创建图例
% 
% 优化内容：
% 1. 使用图形对象句柄创建图例，确保图例线型与实际图像完全一致
% 2. 视频文件名改为Parking_Optimized.mp4以区分优化版本
