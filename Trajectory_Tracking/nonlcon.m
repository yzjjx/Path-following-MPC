function [g,geq] = nonlcon(w,X,x_target)
    % g is inequality <= 0
    % geq is equality = 0
    %% 不等式约束
    w = w(:); % 前 N 个元素为关节 1 力矩，后 N 个为关节 2 力矩
    N = numel(w)/2;
    tau1_max = 100*ones(N,1);
    tau1_min = -100*ones(N,1);
    tau2_max = 100*ones(N,1);
    tau2_min = -100*ones(N,1);
    
    tau1 = w(1:N);
    tau2 = w(N+1:2*N);
    
    g = [-tau1+tau1_min;tau1-tau1_max;-tau2+tau2_min;tau2-tau2_max];
    
    %% 等式约束
    % X = predict_states(w, x0, dt);
    geq = X(:,end) - x_target(:);
end
