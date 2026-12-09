clc;clear;close all;

generate_traj

N = 10;
T = 0.5;
dT = T/N;

w0 = [40*ones(N,1); 2*ones(N,1)];

x0 = [Q(1,1);0;Q(1,2);0];

tspan = [0, size(Q,1) * dT];
t_current = tspan(1);
num_steps = ceil(diff(tspan)/dT);

t_sim = t_current;
x_sim = x0.';
t_ref = zeros(num_steps,1);
q_ref_history = zeros(num_steps,2);

options = optimoptions('fmincon', ...
    'Algorithm', 'sqp', ...
    'OptimalityTolerance', 1e-3, ...
    'ConstraintTolerance', 1e-7, ...
    'MaxIterations', 300);

%% 创建MPC循环
% 每次采样时间dT，获取当前状态z0，进行轨迹优化
t_current = tspan(1);

for iter = 1:num_steps
    q_ref = Q(iter,:);% 每一轮循环取iter行，所有列
    t_ref(iter) = t_current;
    q_ref_history(iter,:) = q_ref;
    x_target = [q_ref(1); 0; q_ref(2); 0];

    % 因为下一步代价函数需要用到x_k，所以要先通过约束函数计算出来x_k
    predict = memoize(@(w) predict_states(w, x0, dT));
    objective  = @(w) cost_fun(w, q_ref, predict(w));
    constraint = @(w) nonlcon(w, predict(w), x_target);

    % 线性约束没有
    A = [];b = [];Aeq=[];beq = [];lb = [];ub = [];

    [w_star,fvel,exitflag] = fmincon(objective,w0,A,b,Aeq,beq,lb,ub,constraint,options);

    tau1 = w_star(1:N);
    tau2 = w_star(N+1:2*N);
    % 将第一个力矩输入给动力学
    u = [tau1(1);tau2(1)];
    dynamics_call = @(t,x) ControlDynamics(t, x, u);

    t_next = min(tspan(1) + iter*dT, tspan(2));
    [tout, zout] = ode45(dynamics_call, [t_current, t_next], x0);
    
    t_current = t_next;
    x0 = zout(end,:).';
    
    t_sim = [t_sim; tout(2:end)];
    x_sim = [x_sim; zout(2:end,:)];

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
