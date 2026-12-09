clc; clear; close all;

generate_traj
get_e_el_ec

N = 10;
T = 0.5;
dT = T/N;

% 提前检查整条样条轨迹是否在机械臂可达范围内
Q_path = IK_2link(Traj, 1);

% 让机械臂从路径起点开始;参考点也从路径起点静止出发
q_start = Q_path(1,:);
x0 = [q_start(1); 0; q_start(2); 0];

% 从静止起步，先用平衡当前位置重力的力矩作为初值
[~, u0] = ControlDynamics(x0, [0; 0]);
w0 = [u0(1)*ones(N,1); u0(2)*ones(N,1); zeros(N,1)];

% 路径速度和加速度上限，首轮仿真的示例值
vs_max = 0.10;     % m/s
as_max = 0.50;     % m/s^2

% 两关节分别限制在 ±100 N·m，路径加速度限制在 ±as_max
lb = [-100*ones(N,1); -100*ones(N,1); -as_max*ones(N,1)];
ub = [ 100*ones(N,1);  100*ones(N,1);  as_max*ones(N,1)];

tspan = [0, 50];                      % 仿真从 0 秒到 50 秒
t_current = tspan(1);                 % 当前仿真时间,从哪里开始
num_steps = ceil(diff(tspan)/dT);     % MPC 循环次数

s_current = 0;
vs_current = 0;

t_sim = t_current;                    % 第一个时间记录
x_sim = x0.';                         % 第一行实际状态 [q1,dq1,q2,dq2]

t_ref = zeros(num_steps+1, 1);
q_ref_history = zeros(num_steps+1, 2);

t_ref(1) = t_current;
q_ref_history(1,:) = q_start;

options = optimoptions('fmincon', ...
    'Algorithm', 'sqp', ...
    'OptimalityTolerance', 1e-7, ...
    'ConstraintTolerance', 1e-7, ...
    'MaxFunctionEvaluations', 5000000, ...
    'MaxIterations', 1000);

%% 创建MPC循环
% 每次采样时间dT，获取当前状态z0，进行轨迹优化
t_current = tspan(1);

for iter = 1:num_steps

    % 1. 从当前机械臂状态和当前路径进度开始预测
    predict = @(w) predict_states(w, x0, s_current, vs_current, dT);

    objective = @(w) cost_fun( ...
        w, predict(w), s_path, Traj, tangent_path);

    constraint = @(w) nonlcon( ...
        predict(w), s_path(end), vs_max);

    % 2. 求解未来 N 步的两个关节力矩和路径加速度
    [w_star, ~, exitflag] = fmincon( ...
        objective, w0, [], [], [], [], lb, ub, constraint, options);

    tau1 = w_star(1:N);
    tau2 = w_star(N+1:2*N);
    a_s  = w_star(2*N+1:3*N);

    % 下一轮从本轮的第 2 步开始猜,MPC最优化热启动，末尾保持力矩、路径加速度取 0
    w0 = [tau1(2:end); tau1(end); tau2(2:end); tau2(end); a_s(2:end); 0];

    % 3. 机械臂执行第一组关节力矩
    u = [tau1(1); tau2(1)];

    % 取优化结果的第一组力矩u，用ode45模拟运动一个控制周期，周期末的状态作为下一轮MPC的输入
    t_next = min(tspan(1) + iter*dT, tspan(2));
    dt_exec = t_next - t_current;

    dynamics_call = @(~,x) ControlDynamics(x, u);
    [tout, zout] = ode45(dynamics_call, [t_current, t_next], x0);

    x0 = zout(end,:).';

    % 4. 同一个周期内，参考点执行第一项路径加速度
    s_current = s_current + vs_current*dt_exec + 0.5*a_s(1)*dt_exec^2;
    vs_current = vs_current + a_s(1)*dt_exec;

    % 5. 保存这个时刻的实际状态和参考点
    t_current = t_next;
    t_sim = [t_sim; tout(2:end)];
    x_sim = [x_sim; zout(2:end,:)];

    [~, idx] = min(abs(s_path - s_current));
    t_ref(iter+1) = t_current;
    q_ref_history(iter+1,:) = Q_path(idx,:);
end

%% 1. 绘制最后一轮 MPC 预测的力矩
% tau1、tau2 保存的是最后一轮预测结果，横轴用预测时间
t_pred = (0:N-1)' * dT;

figure('Name', '最后一轮 MPC 预测力矩');
subplot(2,1,1)
plot(t_pred, tau1, 'k-o');
ylabel('\tau_1 (N·m)');
grid on

subplot(2,1,2)
plot(t_pred, tau2, 'k-o');
ylabel('\tau_2 (N·m)');
xlabel('预测时间 (s)');
grid on

%% 2. 绘制实际闭环状态
% 当前 for 循环会多执行一个采样区间，绘图只取指定的仿真时间
keep = t_sim <= tspan(2);
t = t_sim(keep);
x = x_sim(keep,:);       % 列顺序：[q1, dq1, q2, dq2]

labels = {'q_1 (rad)', 'dq_1 (rad/s)', 'q_2 (rad)', 'dq_2 (rad/s)'};

figure('Name', 'MPC 闭环状态');
for j = 1:4
    subplot(4,1,j)
    plot(t, x(:,j), 'k-', 'LineWidth', 1.5);
    ylabel(labels{j});
    grid on
end
xlabel('时间 (s)');


%% 3. 用实际闭环关节角制作动画
L1 = 0.45;
L2 = 0.45;
FPS = 20;
speed = 1;               % 1 为正常速度，0.25 为四分之一速

plot_mpc_animation(t, x, t_ref, q_ref_history, L1, L2, FPS, speed);

%% 4. 对比期望关节角与实际关节角
q_actual = x(:,[1 3]);  % q1、q2 分别是状态的第 1、3 列

% 期望角度在每个 MPC 周期内保持，阶梯曲线延伸到仿真终点
ref_before_end = t_ref < t(end);
last_ref_idx = find(t_ref <= t(end), 1, 'last');
t_ref_plot = [t_ref(ref_before_end); t(end)];
q_ref_plot = [q_ref_history(ref_before_end,:); q_ref_history(last_ref_idx,:)];

figure('Name', '期望关节角与实际关节角');
for joint = 1:2
    subplot(2,1,joint);
    plot(t, q_actual(:,joint), 'b-', 'LineWidth', 1.5);
    hold on;
    stairs(t_ref_plot, q_ref_plot(:,joint), 'r-', 'LineWidth', 1.5);
    hold off;
    ylabel(sprintf('q_%d (rad)', joint));
    legend('实际角度', '期望角度', 'Location', 'best');
    grid on;
end
xlabel('时间 (s)');
