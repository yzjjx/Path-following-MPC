function P = FK_2link(q)
%FK_2LINK 计算二连杆末端在基坐标系中的位置。
% q 为 2×N 矩阵，每列是 [q1; q2]，单位为 rad。
% P 为 2×N 矩阵，每列是 [px; py]，单位为 m。

if ~ismatrix(q) || size(q, 1) ~= 2
    error('FK_2link:InvalidShape', 'q 必须是 2×N 矩阵，每列为 [q1; q2]。');
end

L_1 = 0.45;
L_2 = 0.45;

q_1 = q(1, :);
q_12 = q_1 + q(2, :);

px = L_1 * cos(q_1) + L_2 * cos(q_12);
py = L_1 * sin(q_1) + L_2 * sin(q_12);

P = [px; py];
end
