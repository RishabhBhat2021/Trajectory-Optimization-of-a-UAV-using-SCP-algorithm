function FNL = trapznonlinearloss(pbm,mdl,x,u,p,defect)
    g = mdl.env.g;
    N = pbm.pars.N;
    F = 0.0;
    t_grid = pbm.common.t_grid;
    function [r] = nonlinearloss(k)
        if (k==N)
            delta_k = 0; 
        else
%             f = dynamics(pbm,mdl,x(:,k),u(:,k),p);
%             delta_t = grid(k+1) - grid(k);
%           delta_k = x(:,k+1)-x(:,k) - delta_t*f;
            delta_k = defect(:,k);
        end
%         s = non_cvx_constraint(pbm,mdl,x(:,k),u(:,k),p);
        s = 0; 
        r =  pbm.pars.lambda*scvx__P(delta_k,max(s,0));      
    end

    for k = 1:N-1
        delta_t = t_grid(k+1) - t_grid(k);
        % Using trapezoidal intergration 
        F = F + 0.5 * delta_t * (nonlinearloss(k+1)+nonlinearloss(k));
%         F = F + norm(u(:,k))+ 0.5 * delta_t * (nonlinearloss(k+1)+nonlinearloss(k));
    end

    % Cost Penalty for non-linear terminal cost 
    gic = initial_boundary(pbm,mdl,x,p);
    gtc = final_boundary(pbm,mdl,x,p);
    F= F + p + pbm.pars.lambda*scvx__P(gic,gtc);
%     F= F  + pbm.pars.lambda*scvx__P(gic,gtc);
    FNL =F;
end