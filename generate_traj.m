% 手绘轨迹，生成样条曲线轨迹
clc;clear;close all;
figure;
axis equal;
axis([0 0.6 -0.3 0.3]);
grid on;
xlabel('x (m)');
ylabel('y (m)');

curve = drawfreehand(gca, 'Closed', false);  % 从起点向终点拖动鼠标
Traj = curve.Position;                    % 第一列 x，第二列 y