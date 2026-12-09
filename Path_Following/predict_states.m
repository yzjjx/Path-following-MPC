function X = predict_states(w, x0, s0,vs0,dt)
    % 为了不对所有函数进行大规模更改，这个还是不变，x不加入s和vs
    % w 依次存放 tau1、tau2 和路径加速度 a_s
    N = numel(w)/3;

    tau1 = w(1:N);
    tau2 = w(N+1:2*N);
    a_s = w(2*N+1:3*N);
    
    x = x0(:);  % [q1; dq1; q2; dq2]
    s_hat = s0;
    v_s = vs0;
    X = zeros(6, N);

    for k = 1:N
        u = [tau1(k); tau2(k)];
        dx = ControlDynamics(x, u);
        % 先估计半步状态，再用中点的速度和加速度预测整步
        x_mid = x + 0.5*dt*dx;
        x = x + dt*ControlDynamics(x_mid, u);
        
        % 计算下一步的位置，需要用到这一步开始时的速度
        s_hat = s_hat+v_s*dt+0.5*a_s(k)*dt^2;
        v_s = v_s +a_s(k)*dt;

        X(:,k) = [x;s_hat;v_s];
    end
end
