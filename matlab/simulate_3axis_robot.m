function simulate_3axis_robot()
    % 3轴机械臂(步兵云台) DH 仿真与分析
    % 包含收纳/展开逻辑，以及直接控制末端 Pitch 和 Yaw 的逆解映射

    % 初始状态 (完全展开，俯仰偏航均为0)
    deploy_state = 1; % 0=收纳, 1=展开
    target_pitch_deg = 0;
    target_yaw_deg = 0;

    % 创建 UI 界面
    fig = figure('Name', 'Infantry Gimbal Kinematics', 'Position', [100, 100, 950, 600], 'NumberTitle', 'off');
    ax = axes('Parent', fig, 'Position', [0.35, 0.1, 0.6, 0.8]);

    % UI 面板
    panel = uipanel('Parent', fig, 'Position', [0.02, 0.1, 0.30, 0.8], 'Title', '云台控制面板');

    % 控件定义: 展开进度滑块
    slider_deploy = uicontrol('Parent', panel, 'Style', 'slider', 'Units', 'normalized', 'Position', [0.05, 0.85, 0.9, 0.05], 'Min', 0, 'Max', 1, 'Value', deploy_state, 'Callback', @(s,e) update_sim());
    label_deploy = uicontrol('Parent', panel, 'Style', 'text', 'Units', 'normalized', 'Position', [0.05, 0.91, 0.9, 0.04], 'String', '展开程度: 100%', 'HorizontalAlignment', 'left');

    % 控件定义: 目标Pitch滑块
    slider_pitch = uicontrol('Parent', panel, 'Style', 'slider', 'Units', 'normalized', 'Position', [0.05, 0.70, 0.9, 0.05], 'Min', -45, 'Max', 45, 'Value', target_pitch_deg, 'Callback', @(s,e) update_sim());
    label_pitch = uicontrol('Parent', panel, 'Style', 'text', 'Units', 'normalized', 'Position', [0.05, 0.76, 0.9, 0.04], 'String', '目标俯仰 (末端Pitch): 0.0°', 'HorizontalAlignment', 'left');

    % 控件定义: 目标Yaw滑块
    slider_yaw = uicontrol('Parent', panel, 'Style', 'slider', 'Units', 'normalized', 'Position', [0.05, 0.55, 0.9, 0.05], 'Min', -90, 'Max', 90, 'Value', target_yaw_deg, 'Callback', @(s,e) update_sim());
    label_yaw = uicontrol('Parent', panel, 'Style', 'text', 'Units', 'normalized', 'Position', [0.05, 0.61, 0.9, 0.04], 'String', '目标偏航 (末端Yaw): 0.0°', 'HorizontalAlignment', 'left');

    % 状态信息显示文本框
    txt_info = uicontrol('Parent', panel, 'Style', 'text', 'Units', 'normalized', 'Position', [0.05, 0.05, 0.9, 0.45], 'String', '', 'HorizontalAlignment', 'left', 'FontSize', 10);

    % --- 物理标定常量 ---
    % 两点法求上Pitch映射斜率和偏置: Motor2 -> DH3
    % 点1(收纳): Motor2 = 3.5 -> 绝对Pitch 1.8 -> DH3 = -1.8 - 180 = -181.8
    % 点2(展开): Motor2 = 60.0 -> 绝对Pitch 0 -> DH3 = 0 - (180+60.8) = -240.8
    k_m2 = (-240.8 - (-181.8)) / (60.0 - 3.5); % 约 -1.0442
    b_m2 = -181.8 - k_m2 * 3.5;

    is_updating = false;

    function update_sim()
        if is_updating, return; end
        is_updating = true;

        % 读取滑块值
        deploy_state = slider_deploy.Value;
        target_pitch_deg = slider_pitch.Value;
        target_yaw_deg = slider_yaw.Value;

        % 只有完全展开时，Pitch滑块的文字才显示黑色，否则提示收纳接管
        if deploy_state < 1
            label_pitch.ForegroundColor = [0.6 0.6 0.6];
            label_pitch.String = sprintf('目标俯仰: %.1f° (展开过程被接管)', target_pitch_deg);
        else
            label_pitch.ForegroundColor = [0 0 0];
            label_pitch.String = sprintf('目标俯仰 (末端Pitch): %.1f°', target_pitch_deg);
        end
        label_deploy.String = sprintf('展开程度: %d%%', round(deploy_state * 100));
        label_yaw.String = sprintf('目标偏航 (末端Yaw): %.1f°', target_yaw_deg);

        % ==========================================================
        % 控制逻辑与运动学逆解 (UI -> 电机 -> DH)
        % ==========================================================

        % 1. Yaw 轴 (直接控制，与展开状态无关)
        yaw_cmd = target_yaw_deg;

        % 2. 展开与收纳逻辑计算 Motor1 和 真实末端Pitch
        % 下Pitch (Motor1) 随展开滑块线性变化: 收纳0度 -> 展开60.8度
        motor1_deg = deploy_state * 60.8;

        % 末端 Pitch 随展开滑块线性插值:
        % 0(收纳)时强制为 1.8度，1(展开)时受 Pitch 滑块控制
        actual_pitch_deg = (1 - deploy_state) * 1.8 + deploy_state * target_pitch_deg;

        % 3. DH 角度计算
        q_dh1 = deg2rad(yaw_cmd);

        % 下 Pitch(连杆二) DH 角度
        % 收纳(Motor1=0)时连杆向后平躺为 180度
        % 电机正转 (展开) 时，连杆应向上抬起，即角度增加
        q_dh2_deg = 180.0 + motor1_deg;
        q_dh2 = deg2rad(q_dh2_deg);

        % 上 Pitch(连杆三) DH 角度
        % 平行轴关系: 绝对 Pitch = (q_dh2 - 180) + q_dh3
        % (因为基准平面的差异，或者直接用两点法重新定义)
        % 绝对 Pitch = q_dh2 + q_dh3 - 360 (如果 q_dh2+q_dh3 跨过一圈)
        % 无论怎样，相对角度 q_dh3 = Absolute_Pitch - q_dh2
        q_dh3_deg = actual_pitch_deg - q_dh2_deg;
        q_dh3 = deg2rad(q_dh3_deg);

        % 4. 计算需要的 Motor2 编码器角度 (逆向映射)
        % q_dh3_deg = k_m2 * motor2_deg + b_m2
        % => motor2_deg = (q_dh3_deg - b_m2) / k_m2
        motor2_deg = (q_dh3_deg - b_m2) / k_m2;

        % ==========================================================
        % 正运动学与绘图 (DH -> 3D 坐标)
        % ==========================================================
        % DH 参数表: [theta, d, a, alpha]
        dh = [
            q_dh1,    0.0505,    0,       -pi/2;  % Yaw
            q_dh2,    0,         0.128,    0;     % Pitch 1
            q_dh3,    0,         0.209,    0      % Pitch 2
        ];

        T = eye(4);
        points = zeros(3, 4);
        points(:, 1) = [0;0;0];

        for i = 1:3
            Ti = dh_matrix(dh(i,1), dh(i,2), dh(i,3), dh(i,4));
            T = T * Ti;
            points(:, i+1) = T(1:3, 4);
        end

        pos_end = T(1:3, 4);

        % 更新面板文本信息
        info_str = sprintf([...
            '【电机目标命令 (发给CAN)】\n', ...
            'Motor 1 (下Pitch): %.1f°\n', ...
            'Motor 2 (上Pitch): %.1f°\n', ...
            '--------------------------\n', ...
            '【传感器预期反馈】\n', ...
            'IMU Yaw: %.1f°\n', ...
            'IMU Pitch: %.1f°\n', ...
            '--------------------------\n', ...
            '【DH 内部映射角度】\n', ...
            'q_dh1 (Theta 1): %.1f°\n', ...
            'q_dh2 (Theta 2): %.1f°\n', ...
            'q_dh3 (Theta 3): %.1f°\n', ...
            '--------------------------\n', ...
            '【末端坐标 (m)】\nX: %.3f  Y: %.3f  Z: %.3f'], ...
            motor1_deg, motor2_deg, ...
            yaw_cmd, actual_pitch_deg, ...
            rad2deg(q_dh1), rad2deg(q_dh2), rad2deg(q_dh3), ...
            pos_end(1), pos_end(2), pos_end(3));
        txt_info.String = info_str;

        % 绘图
        draw_robot(points, ax, pos_end, deploy_state, actual_pitch_deg);

        drawnow;
        is_updating = false;
    end

    function T = dh_matrix(theta, d, a, alpha)
        T = [cos(theta), -sin(theta)*cos(alpha),  sin(theta)*sin(alpha), a*cos(theta);
             sin(theta),  cos(theta)*cos(alpha), -cos(theta)*sin(alpha), a*sin(theta);
             0,           sin(alpha),             cos(alpha),            d;
             0,           0,                      0,                     1];
    end

    function draw_robot(points, ax, tgt, deploy_state, pitch)
        [az, el] = view(ax);
        if az == 0 && el == 90
            az = 45; el = 20; % 默认视角
        end

        cla(ax); hold(ax, 'on');

        % 画出机器人的连杆
        plot3(ax, points(1,:), points(2,:), points(3,:), '-o', ...
            'LineWidth', 6, 'MarkerSize', 8, ...
            'MarkerFaceColor', 'r', 'MarkerEdgeColor', 'k', 'Color', [0.2 0.6 0.8]);

        % 画基座原点
        plot3(ax, 0, 0, 0, 'ks', 'MarkerSize', 12, 'MarkerFaceColor', 'k');

        % 目标位置
        plot3(ax, tgt(1), tgt(2), tgt(3), 'm*', 'MarkerSize', 10, 'LineWidth', 2);

        axis(ax, 'equal'); grid(ax, 'on');
        max_reach = 0.4;
        xlim(ax, [-max_reach max_reach]);
        ylim(ax, [-max_reach max_reach]);
        zlim(ax, [-0.1 max_reach]);

        xlabel(ax, 'X (m)'); ylabel(ax, 'Y (m)'); zlabel(ax, 'Z (m)');

        % 动态标题
        state_str = '展开/收纳中...';
        if deploy_state == 1, state_str = '已完全展开 (战斗模式)'; end
        if deploy_state == 0, state_str = '已完全收纳'; end
        title(ax, sprintf('云台状态: %s | 当前末端 Pitch: %.1f°', state_str, pitch));

        view(ax, az, el);
        hold(ax, 'off');
    end

    % 初始化调用一次以绘制初始画面
    update_sim();
end