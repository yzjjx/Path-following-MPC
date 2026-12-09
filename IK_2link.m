% 求二自由度连杆的IK函数
function Q = IK_2link(Traj, elbow_sign)
L_1 = 0.45;
L_2 = 0.45;

if elbow_sign ~= 1 && elbow_sign ~= -1
    error('elbow_sign 必须是 1 或 -1。');
end

px = Traj(:, 1);
py = Traj(:, 2);

% 由 x^2 + y^2 求 cos(q_2)
cos_q_2 = (px.^2 + py.^2 - L_1^2 - L_2^2) / (2 * L_1 * L_2);

% 检查路径点是否可达，留出浮点误差余量
tol = 1e-12;
unreachable = cos_q_2 < -1 - tol | cos_q_2 > 1 + tol;
if any(unreachable)
    first_bad_row = find(unreachable, 1);
    error('轨迹第 %d 个点 (%.3f, %.3f) 距原点 %.3f m，机械臂最长 %.2f m。', ...
        first_bad_row, px(first_bad_row), py(first_bad_row), ...
        hypot(px(first_bad_row), py(first_bad_row)), L_1 + L_2);
end
cos_q_2 = max(-1, min(1, cos_q_2));

% 先求第二关节角，再求第一关节角
q_2 = elbow_sign * acos(cos_q_2);
q_1 = atan2(py, px) - atan2(L_2 * sin(q_2), L_1 + L_2 * cos(q_2));

% 两杆等长且末端在原点时，q_1 有无穷多个解，这里取 0
q_1(px == 0 & py == 0) = 0;

Q = [q_1, q_2];
end
