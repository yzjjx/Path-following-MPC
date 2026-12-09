function X = predict_states(w, x0, s0,vs0,dt)
    % w 的前半段是 tau1，后半段是 tau2
    % 状态向量为q，dq，s，vs
    N = numel(w)/3;

    tau1 = w(1:N);
    tau2 = w(N+1:2*N);
    a_s = w(2*N+1:3*N);
    
    x = x0(:);% [q1; dq1; q2; dq2;s;vs]
    s_hat = s0;
    v_s = vs0;
    X = zeros(6, N);

    for k = 1:N
        u = [tau1(k); tau2(k)];
        dx = ControlDynamics(x, u);
        x = x + dt*dx;
        
        % 计算下一步的位置，需要用到这一步开始时的速度
        s_hat = s_hat+v_s*dt+0.5*a_s(k)*dt^2;
        v_s = v_s +a_s(k)*dt;

        X(:,k) = [x;s_hat;v_s];
    end
end