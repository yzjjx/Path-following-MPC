function J = cost_fun(w, q_ref,X)
    U = reshape(w(:), [], 2);

    q_err = X([1 3], :) - q_ref(:);
    tracking_cost = sum(q_err.^2, 'all');
    smoothness_cost = sum(diff(U, 1, 1).^2, 'all');

    J = tracking_cost + 1e-3*smoothness_cost;
end