% RSPath.m 文件
% 这个文件定义了一个Matlab类：RSPath，用于表示Reeds-Shepp路径
% Reeds-Shepp路径是车辆运动规划中常用的一种路径模型，由圆弧(Curve)和直线(Straight)段组成

% 类定义开始
classdef RSPath
    % 常量属性（Constant properties）：所有RSPath对象共享的常量数据
    properties (Constant)
        % Types - Reeds-Shepp路径类型矩阵
        % 这是一个18×5的字符矩阵，每一行代表一种路径类型
        % 每行包含5个字符，分别表示路径的5段：
        %   'L' - 左转（Left turn），顺时针圆弧
        %   'R' - 右转（Right turn），逆时针圆弧
        %   'S' - 直线（Straight line）
        %   'N' - 无（None），表示该段不存在
        % 这18种类型是Reeds-Shepp理论中证明的所有可能的最短路径类型
        Types = [   
            'L', 'R', 'L', 'N', 'N' ;           % 类型1：L+R-L- (左转+右转+左转)
            'R', 'L', 'R', 'N', 'N' ;           % 类型2：R+L-R- (右转+左转+右转)
            'L', 'R', 'L', 'R', 'N' ;           % 类型3：L+R+U-L-U-R- (四段曲线)
            'R', 'L', 'R', 'L', 'N' ;           % 类型4：R+L+U-R-U-L- (四段曲线)
            'L', 'R', 'S', 'L', 'N' ;           % 类型5：L+R-S-L- (曲线-曲线-直线-曲线)
            'R', 'L', 'S', 'R', 'N' ;           % 类型6：R+L-S-R- (曲线-曲线-直线-曲线)
            'L', 'S', 'R', 'L', 'N' ;           % 类型7：L-S-R-L- (直线-曲线-曲线)
            'R', 'S', 'L', 'R', 'N' ;           % 类型8：R-S-L-R- (直线-曲线-曲线)
            'L', 'R', 'S', 'R', 'N' ;           % 类型9：L+R-S-R- (曲线-曲线-直线-曲线)
            'R', 'L', 'S', 'L', 'N' ;           % 类型10：R+L-S-L- (曲线-曲线-直线-曲线)
            'R', 'S', 'R', 'L', 'N' ;           % 类型11：R-S-R-L- (直线-曲线-曲线)
            'L', 'S', 'L', 'R', 'N' ;           % 类型12：L-S-L-R- (直线-曲线-曲线)
            'L', 'S', 'R', 'N', 'N' ;           % 类型13：L+S+R+ (左转+直线+右转)
            'R', 'S', 'L', 'N', 'N' ;           % 类型14：R+S+L+ (右转+直线+左转)
            'L', 'S', 'L', 'N', 'N' ;           % 类型15：L+S+L+ (左转+直线+左转)
            'R', 'S', 'R', 'N', 'N' ;           % 类型16：R+S+R+ (右转+直线+右转)
            'L', 'R', 'S', 'L', 'R' ;           % 类型17：L+R-S-L-R+ (曲线-曲线-直线-曲线-曲线)
            'R', 'L', 'S', 'R', 'L'             % 类型18：R+L-S-R-L+ (曲线-曲线-直线-曲线-曲线)
            ];
    end
    
    % 实例属性（Instance properties）：每个RSPath对象独有的属性
    properties
        % type - 该路径实例的类型，是一个长度为5的字符数组
        % 表示该路径的5段分别是什么类型（L/R/S/N）
        type = repmat('N',[1,5]);  % 默认值为['N','N','N','N','N']
        
        % t, u, v, w, x - 路径各段的长度（以最小转弯半径为单位的弧长或直线长度）
        % 对于圆弧段：正值表示正向运动（前进），负值表示反向运动（倒车）
        % 对于直线段：正值表示正向运动，负值表示反向运动
        t = 0;  % 第1段长度
        u = 0;  % 第2段长度
        v = 0;  % 第3段长度
        w = 0;  % 第4段长度
        x = 0;  % 第5段长度
        
        % totalLength - 路径总长度，是所有段长度的绝对值之和
        % 这是路径的"代价"度量，用于比较不同路径的优劣
        totalLength = 0;

        % radius - 该RS路径使用的圆弧半径（米）
        % 约定：t/u/v/w/x 仍然是“按 radius 归一化”的量
        radius = NaN;
    end
    
    % 方法（Methods）：类中定义的函数
    methods
        % 构造方法（Constructor）：创建RSPath对象
        % 输入参数：
        %   type - 路径类型，长度为5的字符数组
        %   t, u, v, w, x - 各段长度
        % 输出：obj - 创建的RSPath对象
        function obj = RSPath(type,t,u,v,w,x,varargin)
            % 将输入参数赋值给对象的属性
            obj.type = type;  % 设置路径类型
            obj.t = t;        % 设置第1段长度
            obj.u = u;        % 设置第2段长度
            obj.v = v;        % 设置第3段长度
            obj.w = w;        % 设置第4段长度
            obj.x = x;        % 设置第5段长度
            
            % 计算路径总长度：各段长度的绝对值之和
            % 注意：abs()取绝对值，因为负值表示反向运动，但长度是正的
            obj.totalLength = sum(abs([t,u,v,w,x]));

            % 可选：设置该路径使用的半径（米）
            if ~isempty(varargin)
                obj.radius = varargin{1};
            end
        end
    end
end

% 类定义结束

% 说明：
% 1. 这个类封装了Reeds-Shepp路径的所有信息：
%    - 路径类型（type）：由5个字符组成，表示每段的运动方式
%    - 各段长度（t,u,v,w,x）：以最小转弯半径归一化的长度
%    - 总长度（totalLength）：路径代价的度量
%
% 2. Reeds-Shepp路径的特点：
%    - 最多由5段组成（直线或圆弧）
%    - 圆弧的转弯半径固定为最小转弯半径
%    - 车辆可以前进或倒车
%    - 总共有48种基本路径类型（这里列出了18种常见类型）
%
% 3. 在FindRSPath.m中，会创建RSPath对象来表示找到的最优路径
%    然后这些对象被用于后续的路径处理和可视化