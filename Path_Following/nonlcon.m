function [g, geq] = nonlcon(X, s_end, vs_max)

    s_hat = X(5,:).';
    v_s   = X(6,:).';

    % fmincon 规定不等式写成 g <= 0
    g = [-s_hat;
          s_hat - s_end;
         -v_s;
          v_s - vs_max];

    geq = [];
end