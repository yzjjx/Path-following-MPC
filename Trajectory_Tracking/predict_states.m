function X = predict_states(w, x0, dt)
    % w 的前半段是 tau1，后半段是 tau2
    U = reshape(w(:), [], 2);
    N = size(U, 1);
    
    x = x0(:);% [q1; dq1; q2; dq2]
    X = zeros(4, N);
    for k = 1:N
        u = U(k,:).';
        dx = ControlDynamics((k-1)*dt, x, u);
        x = x + dt*dx;
        X(:,k) = x;
    end
end