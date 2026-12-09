% 手绘轨迹，生成样条曲线轨迹
clc;clear;close all;
figure;
axis equal;
axis([0 0.9 0 0.9]);
grid on;
xlabel('x (m)');
ylabel('y (m)');

curve = drawfreehand(gca, 'Closed', false);  % 从起点向终点拖动鼠标
Traj_raw = curve.Position;                 % 第一列 x，第二列 y

% 用累计弦长参数化手绘轨迹，去除相邻重复点对应的参数值
delta_raw = diff(Traj_raw, 1, 1);
s_raw = [0; cumsum(vecnorm(delta_raw, 2, 2))];
[s_raw, keep] = unique(s_raw, 'stable');
if numel(s_raw) < 2
    error('请至少画出两个不同的路径点');
end

% 分别对 x(s) 和 y(s) 做三次样条插值，供后续轨迹跟随使用
num_samples = max(200, numel(s_raw));% 样条插值从两个值里面取最大值
s_fit = linspace(0, s_raw(end), num_samples).';
Traj = interp1(s_raw, Traj_raw(keep,:), s_fit, 'spline');

Q = IK_2link(Traj,1);

hold on;
plot(Traj(:,1), Traj(:,2), 'b-', 'LineWidth', 1.5);
hold off;
