function J = cost_fun(w, X, s_path, Traj, tangent_path)

    N = size(X, 2);

    tau1 = w(1:N);
    tau2 = w(N+1:2*N);
    a_s  = w(2*N+1:3*N);

    % 一次算出 N 个预测末端位置，每一列是一个 [px; py]
    P_ee = FK_2link(X([1 3], :));

    J = 0;

    for k = 1:N

        % 第 k 个预测时刻的路径弧长和速度
        s_hat = X(5,k);
        v_s = X(6,k);

        % fmincon 试算时可能暂时越界，查表坐标限制在表内
        s_query = min(max(s_hat, 0), s_path(end));

        % 1. 用弧长查出参考点的 XY 坐标
        p_ref = interp1(s_path, Traj, s_query, 'linear').';

        % 2. 找出参考点落在哪一段，并取该段的单位切向量
        idx = find(s_path <= s_query, 1, 'last');
        idx = min(idx, size(tangent_path, 1));
        tangent = tangent_path(idx,:).';

        % 3. 论文公式（2）
        e  = p_ref - P_ee(:,k);
        el = (tangent.' * e) * tangent;
        ec = e - el;

        % 4. 给参考点一个前进速度，接近终点时逐渐降到 0
        remaining = s_path(end) - s_query;
        v_ref = min(0.05, 2*remaining);

        J = J + 1000*(ec.'*ec) ...
              + 100*(el.'*el) ...
              + 10*(v_s - v_ref)^2;
    end

    % 两个关节各自相邻两步的力矩变化
    J = J + 1e-4*sum(diff(tau1).^2) ...
          + 1e-4*sum(diff(tau2).^2) ...
          + 1e-3*sum(a_s.^2);
end