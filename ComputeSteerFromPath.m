function [delta_smooth, dir, kappa_path] = ComputeSteerFromPath(x, y, th, veh)
% ComputeSteerFromPath（改进版）
% 根据离散路径计算连续可变的前轮转角，改进了以下问题：
%   1. 用高斯核替代等权移动平均，平滑更自然
%   2. 分段平滑：换向点两侧独立平滑，避免跨段混叠
%   3. 用三次 Hermite 插值替代线性插值，保证过渡段 C1 连续
%   4. 处理所有换向点，而不仅仅是第一个
%   5. 过渡段长度根据局部曲率自适应调整
%
% 输入:
%   x, y, th : 路径点（后轴中心坐标与航向角）
%   veh      : 车辆参数结构体，需包含 WB, MAX_STEER
% 输出:
%   delta_smooth : 连续、平滑的前轮转角序列（弧度）
%   dir          : 方向标志（+1 前进，-1 倒车）
%   kappa_path   : 路径曲率序列（1/m）

    n = numel(x);
    if n <= 1
        delta_smooth = zeros(size(x));
        dir          = ones(size(x));
        kappa_path   = zeros(size(x));
        return;
    end

    WB        = veh.WB;
    max_delta = veh.MAX_STEER;
    kappa_max = tan(max_delta) / WB;

    % ------------------------------------------------------------------ %
    %  步骤1：判断每个点的行驶方向
    % ------------------------------------------------------------------ %
    dir    = ones(1, n);
    for i = 2:n
        dx     = x(i) - x(i-1);
        dy     = y(i) - y(i-1);
        v_proj = dx*cos(th(i-1)) + dy*sin(th(i-1));
        if v_proj < 0
            dir(i) = -1;
        end
    end
    dir(1) = dir(2);   % 首点继承第二点方向

    % ------------------------------------------------------------------ %
    %  步骤2：改进的曲率估计
    %  使用自适应 ds_min：ds_min = 中位数弧长的 20%，而非硬编码 0.03
    % ------------------------------------------------------------------ %
    ds_all = hypot(diff(x), diff(y));
    ds_min = max(0.02, median(ds_all) * 0.2);   % 自适应下限

    kappa_path = zeros(1, n);
    delta_raw  = zeros(1, n);

    % 中心差分（内部点）
    for i = 2:n-1
        dth = wrapToPi(th(i+1) - th(i-1));
        ds  = hypot(x(i+1) - x(i-1), y(i+1) - y(i-1));
        if ds < ds_min
            % ds 过小：用前一点曲率代替，避免除零尖峰
            kappa_path(i) = kappa_path(i-1);
        else
            kappa         = dth / ds;
            kappa_path(i) = clamp(kappa, -kappa_max, kappa_max);
        end
        delta_raw(i) = atan(WB * kappa_path(i));
    end

    % 首尾点单边差分
    dth1 = wrapToPi(th(2) - th(1));
    ds1  = hypot(x(2)-x(1), y(2)-y(1));
    if ds1 > ds_min
        kappa_path(1) = clamp(dth1/ds1, -kappa_max, kappa_max);
    end
    delta_raw(1) = atan(WB * kappa_path(1));

    dthn = wrapToPi(th(end) - th(end-1));
    dsn  = hypot(x(end)-x(end-1), y(end)-y(end-1));
    if dsn > ds_min
        kappa_path(end) = clamp(dthn/dsn, -kappa_max, kappa_max);
    else
        kappa_path(end) = kappa_path(end-1);
    end
    delta_raw(end) = atan(WB * kappa_path(end));

    % 物理限幅
    delta_raw = clamp(delta_raw, -max_delta, max_delta);

    % ------------------------------------------------------------------ %
    %  步骤3：分段高斯平滑
    %  找出所有换向点，把路径切成若干段，每段独立平滑，避免跨段混叠
    % ------------------------------------------------------------------ %
    change_indices = find(dir(1:end-1) ~= dir(2:end));
    % 构造段边界：[1, 换向点+1, ..., n]
    seg_starts = [1,         change_indices + 1];
    seg_ends   = [change_indices, n            ];

    sigma     = 2.5;                        % 高斯核标准差（点数单位）
    half_win  = ceil(3 * sigma);            % 3σ截断
    kernel_1d = gausswin(2*half_win+1, (2*half_win)/(2*sigma));
    kernel_1d = kernel_1d / sum(kernel_1d); % 归一化

    delta_smooth = delta_raw;               % 预分配
    for si = 1:length(seg_starts)
        i1  = seg_starts(si);
        i2  = seg_ends(si);
        seg = delta_raw(i1:i2);
        seg_len = length(seg);
        if seg_len < 2
            continue
        end

        % 边界用镜像延拓，避免端点值被压缩
        pad   = min(half_win, seg_len - 1);
        padded = [seg(pad+1:-1:2), seg, seg(end-1:-1:end-pad)];
        conv_result = conv(padded, kernel_1d, 'same');
        % 截取与原段等长的中间部分
        trim_start = pad + 1;
        trim_end   = pad + seg_len;
        delta_smooth(i1:i2) = conv_result(trim_start:trim_end);
    end

    % 确保平滑后仍在物理限幅内
    delta_smooth = clamp(delta_smooth, -max_delta, max_delta);

    % ------------------------------------------------------------------ %
    %  步骤4：对所有换向点做三次 Hermite 过渡平滑
    %  在换向点前后各取一段，用 Hermite 插值让过渡段两端斜率为零（C1连续）
    %  为避免过渡段覆盖点数过少导致“转角-索引图出现近似竖直段”，
    %  对换向点前后过渡段的最小覆盖点数做了约束。
    % ------------------------------------------------------------------ %
    min_transition_points = 5; % 建议在[3,5]内调参；越大越“拉平”
    for ci = 1:length(change_indices)
        chg = change_indices(ci);

        % ---- 换向点之前的"收尾段" ------------------------------------ %
        % 过渡长度根据换向点前的局部曲率自适应：曲率越大，过渡越长
        look_back  = max(1, chg - 10);
        local_kappa_pre = mean(abs(kappa_path(look_back:chg)));
        ratio_pre  = min(1, local_kappa_pre / kappa_max);   % [0,1]
        back_len   = 0.4 + 0.8 * ratio_pre;                 % [0.4, 1.2] m

        s_acc = 0;
        idx   = chg;
        while idx > 1 && s_acc < back_len
            s_acc = s_acc + hypot(x(idx)-x(idx-1), y(idx)-y(idx-1));
            idx   = idx - 1;
        end
        pre_start = max(1, idx);

        % 强制最小过渡段点数：确保 (pre_start:chg) 至少覆盖 min_transition_points 个点
        if (chg - pre_start + 1) < min_transition_points
            pre_start = max(1, chg - min_transition_points + 1);
        end

        % 强制换向点处转角归零：车辆在换向前将方向盘回正
        % 再用 Hermite 插值从 pre_start 平滑过渡到 0，两端斜率为 0（C1连续）
        delta_smooth(chg) = 0;
        delta_smooth = hermite_transition(delta_smooth, pre_start, chg);

        % ---- 换向点之后的"起步段" ------------------------------------ %
        look_fwd  = min(n, chg + 10);
        local_kappa_post = mean(abs(kappa_path(chg:look_fwd)));
        ratio_post = min(1, local_kappa_post / kappa_max);
        fwd_len    = 0.4 + 0.8 * ratio_post;

        s_acc = 0;
        idx   = chg + 1;
        while idx < n && s_acc < fwd_len
            s_acc = s_acc + hypot(x(idx+1)-x(idx), y(idx+1)-y(idx));
            idx   = idx + 1;
        end
        post_end = min(n, idx);

        % 强制最小过渡段点数：确保 (chg+1:post_end) 至少覆盖 min_transition_points 个点
        % hermite_transition 的区间是 [chg+1, post_end]，点数为 post_end - chg
        if (post_end - chg) < min_transition_points
            post_end = min(n, chg + min_transition_points);
        end

        delta_smooth = hermite_transition(delta_smooth, chg+1, post_end);
    end

    % 最终再做一次轻量限幅，防止 Hermite 插值出现极微小的超调
    delta_smooth = clamp(delta_smooth, -max_delta, max_delta);

    % 用平滑后的转角反算曲率，保证两者描述同一条路径
    kappa_path = tan(delta_smooth) / WB;
end


% ======================================================================
%  辅助函数
% ======================================================================

% clamp：将值限制在 [lo, hi] 内，支持标量和数组
function v = clamp(x, lo, hi)
    v = max(min(x, hi), lo);
end

% hermite_transition：对 delta(i1:i2) 段做三次 Hermite 插值过渡
% 保持两端点值不变，令两端点处斜率为 0（C1 连续）
function delta = hermite_transition(delta, i1, i2)
    seg_len = i2 - i1;
    if seg_len <= 1
        return
    end
    d_s = delta(i1);
    d_e = delta(i2);
    for k = i1:i2
        t    = (k - i1) / seg_len;     % t ∈ [0, 1]
        % 三次 Hermite 基函数（端点斜率均为 0）
        h00  =  2*t^3 - 3*t^2 + 1;    % 起点位置基
        h01  = -2*t^3 + 3*t^2;        % 终点位置基
        % h10, h11（切线基）因斜率为 0 而消去
        delta(k) = h00 * d_s + h01 * d_e;
    end
end
