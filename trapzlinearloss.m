function FL = trapzlinearloss(pbm,mdl,x,u,p,vd,vs,Em,vic,vtc)
    g = mdl.env.g;
    N = pbm.pars.N;
    F = 0.0;
    t_grid = pbm.common.t_grid;
    function [r] = linearloss(k)
        if(k<N)
             %r = (u(4,k)/g)^2 + pbm.pars.lambda*scvx__P(eye(6)*vd(:,k),vs(:,k));
            %r = (u(4,k)/g)^2 + pbm.pars.lambda*scvx__P(data.(['E' num2str(k)])*vd(:,k),vs(:,k));
%            r = pbm.pars.lambda*scvx__P(Em{k}*vd(:,k),vs(:,k));
            r = pbm.pars.lambda*scvx__P(Em{k}*vd(:,k),vs(:,k));
        else
            r = pbm.pars.lambda*scvx__P(0.0,vs(:,k));
        end
     
    end

    for k = 1:N-1
        delta_t = t_grid(k+1) - t_grid(k);
        F = F + 0.5 * delta_t * (linearloss(k+1)+linearloss(k));
%         F = F + norm(u(:,k))+ 0.5 * delta_t * (linearloss(k+1)+linearloss(k));
    end
    F= F + p + pbm.pars.lambda*scvx__P(vic,vtc);
%     F= F + pbm.pars.lambda*scvx__P(vic,vtc);
    FL = F;
end
