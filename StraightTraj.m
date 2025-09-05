% some comments to remeber
% 1. change pi intialized trajectory to some other variable name so that I can use
% pi as pi
% 2. is tanh really a good choice instead of sign in dynamics .
% 3. Initial Guess for Energy and Rate ??
% 4. Change fucntions initial boundary and final boudnary to suit new problem
% 5. a_max and a_min to be taken from quadrotor problem 
% 6. sigmaa to be taken or not
% 7. 

% control input from energy and rate are removed .
% also obstacles are removed now.

clear all

mdl = RBD_MDL_Quadrotor_Trajectory();
pbm = RBD_SCP_Trajectory_problem(mdl);


% SCVX params 
%---------------------------------
N = pbm.pars.N;
Nsub = pbm.pars.Nsub;
iter_max = pbm.pars.iter_max;
lambda = pbm.pars.lambda;
rho_0 = pbm.pars.rho_0;
rho_1 = pbm.pars.rho_1;
rho_2 = pbm.pars.rho_2;
beta_sh = pbm.pars.beta_sh;
beta_gr = pbm.pars.beta_gr;
eta_init = pbm.pars.eta_init;
eta_lb = pbm.pars.eta_lb;
eta_ub = pbm.pars.eta_ub;
epsilon_abs = pbm.pars.epsilon_abs;
epsilon_rel = pbm.pars.epsilon_rel;
t_grid = pbm.common.t_grid;
dt = pbm.common.dt;
Em = pbm.common.Em;  
scale = pbm.common.scale;
idcs = pbm.common.idcs;

%---------------------------------
eta=1;
a_max =  mdl.veh.a_max;
a_min = mdl.veh.a_min;
theta_max = mdl.veh.tilt_max;
%---------------------------------

% UAV params and Experiment Related params 
%------------------------------------------
nx = mdl.veh.nx;
nu = mdl.veh.nu;
np = mdl.veh.np;
n_obs = mdl.env.n_obs;
g = mdl.env.g;

% Trajectory Initial Guess
[x_ref,u_ref,p_ref] = initial_trajectory_guess(pbm,mdl); 

cost = zeros(5,15); 
% Some more SCvx Algorithm Parameters
stop = 0;
iter=1;

iter_max = 30;
PlotTraj = cell(iter_max+1,1);
Control = cell(iter_max+1,1);
Virtual = cell(iter_max+1,3);
PlotTraj{1}=x_ref;  
Control{1}=u_ref; 

while (iter<=iter_max)
% Set Dynamics constriant Jacobian Matrices
[A,Bm,Bp,F,res,Em,defect_ref] = scp__discretize(pbm,mdl,x_ref, u_ref, p_ref);
% Set Non-cvx constraint Jacobian Matrices
%[C,D,G,resd] = non_cvx_constraint_discretize_linearize(pbm,mdl,x_ref,p_ref,u_ref);
% Set boundary conditions Jacobian Matrices
[H0,K0,l0,Hf,Kf,lf] = boundary_linearize(pbm,mdl,x_ref,p_ref);



cvx_begin
    variable x(nx,N)
    variable u(nu,N)
    variable p(np,1)
    variable vd(nx,N)
   % variable vs(n_obs,N)
    variable vic(nx,1)
    variable vtc(nx,1)

   % minimize trapzlinearloss(pbm,mdl,x,u,p,vd,vs,data,vic,vtc,t_grid); 
   minimize trapzlinearloss(pbm,mdl,x,u,p,vd,zeros(2,N),Em,vic,vtc) ; 
   
    % trapzloss is a function of x,u,p,E*vd,vs (Linear augmented cost function)
    subject to
            for k= 1:N-1
            %C0 Dynamics Constraints
            x(:,k+1) == A{k}*x(:,k) + Bm{k}*u(:,k) +Bp{k}*u(:,k+1) + F{k}*p + res{k} + Em{k}*vd(:,k);
            %C{k}*x(:,k) + D{k}*u(:,k) + G{k}*p + resd{k} <= vs(:,k);
            % -0.5 <= x(1:3,k+1)-x(1:3,k);
            % x(1:3,k+1)-x(1:3,k) <= 0.5;
            end
            %1 <= p(1);
           
           %   tof=1.25;
           % if(iter>5)
           %     tof = 0.5;
           % end
           % tof <= p(1);
           %  p(1)<= mdl.traj.tf_max;
            


           for k=1:N
              if(iter<5)
                    x(1:3,k)== x_ref(1:3,k);
              end
           end

           tof=1.25;
           if(iter>5)
               tof = 0.5;
           end
           tof <= p(1);
           p(1)<= mdl.traj.tf_max;



%C1 Convex Control Constraints      PAPER(C_1-C_2)
               for k= 1:N
                a_min <= u(4,k) ;
                u(4,k) <= a_max ;
                norm(u(1:3),2) <= u(4,k);

                % u(1,k)+u(4,k)- 2*u(3,k) >= 1e-6;
                % u(1,k)-u(4,k)+ 2*u(2,k) >= 1e-6;
                % u(1,k)+u(4,k)+ 2*u(3,k) >= 1e-6;
                % u(1,k)-u(4,k)- 2*u(2,k) >= 1e-6;
               end
%C2 Convex State Constraints        PAPER(C_8-C_10)
               for k= 1:N
               u(4) .* cos(theta_max) <= u(3);
               end
%C3 Non-Convex Constraints          Maybe add later

%C4 Initial Boundary Constraints    PAPER(C_3)

%C5 Final Boundary Constraints      PAPER(C_4-C_7) + zero final velcoity constraints
         % Boundary conditions    
            H0*x(:,1) + K0*p + l0 + vic == zeros(nx,1);
            Hf*x(:,N) + Kf*p + lf + vtc == zeros(nx,1);
              
        

        % Trust region constraint 
        for k = 1:N
            delta_x = x(:,k) - x_ref(:,k);
            delta_x_scaled = scale.iSx * delta_x; 
            delta_u = u(:,k) - u_ref(:,k);
            delta_u_scaled = scale.iSu*delta_u;
            delta_p = p - p_ref;
            delta_p_scaled = scale.iSp*delta_p;
            norm([delta_x_scaled; delta_u_scaled; delta_p_scaled], 2) <= eta; 
           %   norm([delta_x; delta_u; delta_p], 2) <= eta;
        end
cvx_end
    if strcmp(cvx_status, 'Failed')
        disp("failed ho gya bro");
        J_ref=-300;
        J_sol=-300;
        L_sol=-300; 
        rho=-0.5;
        
    elseif (strcmp(cvx_status, 'Infeasible'))
         disp("infeasible ho gya bro");
        J_ref=-999;
        J_sol=-999;
        L_sol=-999; 
        rho=-0.5;
    else
       disp("Cvx_done");
[~,~,~,~,~,~,defect_sol] = scp__discretize(pbm,mdl,x, u, p);
  % Non-linear solution cost around reference
  J_ref = trapznonlinearloss(pbm,mdl,x_ref,u_ref,p_ref,defect_ref);

  % Non-linear solution cost around solution
  J_sol = trapznonlinearloss(pbm,mdl,x,u,p,defect_sol);

  % Linear solution cost around solution
   L_sol = trapzlinearloss(pbm,mdl,x,u,p,vd,zeros(2,N),Em,vic,vtc);
  % Actual cost improvement 
  act_improv = J_ref - J_sol;
  % Predicted cost improvement 
  pre_improv = J_ref - L_sol; 

  pre_improv_rel = pre_improv / abs(J_ref);
  % sol deviation
  
  deviation = scp__solution_deviation(pbm,x,p,x_ref,p_ref); 
  % checking for stopping criteria
  stop = (iter>1 && pre_improv_rel<=epsilon_rel || deviation<=epsilon_abs); %soln feas find from julia code
  % convex approximation accuracy
  rho = act_improv/pre_improv;
  % Scvx update rule
    end
  cost(1:5,iter) = [J_ref, J_sol, L_sol,eta,p];
  [eta, x_ref, u_ref, p_ref]= scvx__update_rule(pbm,rho,eta,x,u,p,x_ref,u_ref,p_ref); 
  
PlotTraj{iter+1} = x_ref;
Control{iter+1} = u_ref;
Virtual{iter+1,1} = vd;
Virtual{iter+1,2} = vic;
Virtual{iter+1,3} = vtc;
iter = iter+1;
end

disp(x);

%trajectory_plot(x_ref);
save('RBD_no_obs_besttricks.mat', 'x','u','p');
my3d(iter_max,PlotTraj);



% PARAMS STRUCTURES
%-----------------------------------------------------
% mdl is combination of model of vehicle and the model of trajectory. 
function mdl = RBD_MDL_Quadrotor_Trajectory()
trajparams = struct('r0',zeros(3, 1), 'rf', [2.5,6,6], 'v0', zeros(3,1),'vf',zeros(3,1),'tf_min', 0, 'tf_max',2.5);
%vehparams = struct('nx',6,'nu',4,'np',1,'id_r', [1:3], 'id_v', [4:6], 'id_u', [1:3], 'id_sigma', 4, 'id_t', 1, 'u_max', 23.2, 'u_min', 0.6, 'tilt_max', deg2rad(60));


vehmdlparams = struct('nx',6, ...
    'nu',4, ...
    'np',1, ...
    'id_r', 1:3, ...
    'id_v', 4:6, ...
    'id_u', 1:4, ...
    'id_t', 1, ...
    'tilt_max', deg2rad(60),'a_min',0.6,'a_max',23.2);

envparams = struct('g', 9.8, 'obs', [Ellipsoid(diag([2.0, 2.0, 0.0]), [1.0, 2.0, 0.0]), Ellipsoid(diag([1.5, 1.5, 0.0]), [2.0, 5.0, 0.0])],'n_obs',2);
mdl = struct('traj' , trajparams, 'env', envparams, 'veh', vehmdlparams);
end

% pbm_scvx is the scvx quadrotor problem 
function pbm_scvx = RBD_SCP_Trajectory_problem(mdl)
params = struct('N',30,'Nsub',15,'iter_max',15,'lambda',30,'rho_0',0,'rho_1',0.1,'rho_2',0.7,'beta_sh',2,'beta_gr',2,'eta_init',1,'eta_lb',1e-3,'eta_ub',10,'epsilon_abs',1e-5,'epsilon_rel',0.01/100,'feas_tol',1e-3, 'q_tr',Inf,'q_exit',Inf);
    t_grid = linspace(0.0, 1.0, params.N);
    dt = t_grid(2) - t_grid(1);
    Em = eye(mdl.veh.nx);  
scale = scp__compute_scaling(mdl);
idcs = SCPDiscretizationIndices(mdl,Em);
common = struct('dt', dt, 't_grid', t_grid, 'Em',Em, 'scale' ,scale,'idcs', idcs);
pbm_scvx = struct('pars', params, 'common', common);
end

function scale = scp__compute_scaling(mdl)
% Parameters
nx = mdl.veh.nx;
nu = mdl.veh.nu;
np = mdl.veh.np;
zero_intvl_tol = sqrt(eps());

% Map variables to these scaled intervals
intrvl_x = [0.0; 1.0];
intrvl_u = [0.0; 1.0];
intrvl_p = [0.0; 1.0];

% Compute physical variable bounding boxes
x_bbox = ones(nx, 2);
u_bbox = ones(nu, 2);
p_bbox = ones(np, 2);
x_bbox(:, 1) = 0.0;
u_bbox(:, 1) = 0.0;
p_bbox(:, 1) = 0.0;

% for r scaling
x_bbox(mdl.veh.id_r, 2) = mdl.traj.rf;


% % for u scaling
% u_bbox(1,2)= mdl.veh.w_max;
% u_bbox(2,2)= mdl.veh.w_max;
% u_bbox(3,2)= mdl.veh.w_max;
% u_bbox(4,2)= mdl.veh.w_max;


% for p scaling
p_bbox (:,1) = mdl.traj.tf_min;
p_bbox (:,2) = mdl.traj.tf_max;

wdth_x = intrvl_x(2)-intrvl_x(1);
wdth_u = intrvl_u(2)-intrvl_u(1);
wdth_p = intrvl_p(2)-intrvl_p(1);

% State scaling terms
x_min = x_bbox(:, 1);
x_max = x_bbox(:, 2);
diag_Sx = (x_max-x_min)/wdth_x;
diag_Sx(diag_Sx < zero_intvl_tol) = 1.0;
Sx = diag(diag_Sx);
iSx = inv(Sx);
cx = x_min-diag_Sx*intrvl_x(1);

% Input scaling terms
u_min = u_bbox(:, 1);
u_max = u_bbox(:, 2);
diag_Su = (u_max-u_min)/wdth_u;
diag_Su(diag_Su < zero_intvl_tol) = 1.0;
Su = diag(diag_Su);
iSu = inv(Su);
cu = u_min-diag_Su*intrvl_u(1);

% Parameter scaling terms
p_min = p_bbox(:, 1);
p_max = p_bbox(:, 2);
diag_Sp = (p_max-p_min)/wdth_p;
diag_Sp(diag_Sp < zero_intvl_tol) = 1.0;
Sp = diag(diag_Sp);
iSp = inv(Sp);
cp = p_min-diag_Sp*intrvl_p(1);
scale =  struct('Sx',Sx,'cx',cx,'Su', Su, 'cu',cu , 'Sp',Sp, 'cp',cp, 'iSx',iSx, 'iSu', iSu, 'iSp',iSp);

end
function idcs = SCPDiscretizationIndices(mdl,Em)
    nx= mdl.veh.nx;
    nu = mdl.veh.nu;
    np = mdl.veh.np;
    idcs.id_x  = (1:nx);
    idcs.id_A  = idcs.id_x(end)+(1:nx*nx);
    idcs.id_Bm = idcs.id_A(end)+(1:nx*nu);
    idcs.id_Bp = idcs.id_Bm(end)+(1:nx*nu);
    idcs.id_F  = idcs.id_Bp(end)+(1:nx*np);
    idcs.id_r  = idcs.id_F(end)+(1:nx);
    idcs.id_Em  = idcs.id_r(end)+(1:length(Em)*length(Em));
    idcs.id_sz = length([idcs.id_x, idcs.id_A, idcs.id_Bm, idcs.id_Bp, idcs.id_F, idcs.id_r, idcs.id_Em]);
    %idcs = SCPDiscretizationIndices_struct(id_x, id_A, id_Bm, id_Bp, id_S, id_r, id_E, id_sz);
end

%-----------------------------------------------------

% Initial Guess
% --------------------------------------
function [x_ig,u_ig,p_ig] = initial_trajectory_guess(pbm,mdl)
traj = mdl.traj;
veh = mdl.veh;
id_r = mdl.veh.id_r;
id_v = mdl.veh.id_v;
id_t = mdl.veh.id_t;
x0 = zeros(mdl.veh.nx,1);
xf = zeros(mdl.veh.nx,1);
x0(id_r) = traj.r0;
xf(id_r) = traj.rf;
x0(id_v) = traj.v0;
xf(id_v) = traj.vf;

x_ig = straightline_interpolate(x0, xf, pbm.pars.N);

% m = veh.m;
% C_t = veh.C_t;
g = mdl.env.g;
u0 = 0.6 * ones(mdl.veh.id_u);
uf = 0.6 * ones(mdl.veh.id_u);
% hover = sqrt(m*g/4*C_t)*ones(mdl.veh.nu,1);
u_ig = straightline_interpolate(u0, uf, pbm.pars.N);

p_ig = zeros(mdl.veh.np);
p_ig(id_t) = 1.25;
end

function v = straightline_interpolate(v0, vf, N)
nv = length(v0);
v = zeros(nv,N);
times = linspace(0, 1, N);
t_endpts = [times(1), times(end)];
v_endpts = [v0, vf];
for k = 1:N
    v(:, k) = linterp(times(k), v_endpts, t_endpts);
% v(:, k) = linterp(t_endpts, v_endpts, times(k));
end
end

function y = linterp(x, v, t)
    % Linear interpolation
    y = v(:, 1) + (x - t(1))*(v(:, 2) - v(:, 1)) / (t(2) - t(1));
end
% ----------------------------------------------------


%-------------------------------------------------------------
% dynamics function using which A , B , F , res , Em will be calculated
function [f,f_withoutp] = dynamics(pbm,mdl,x,u,p)

veh= mdl.veh;
assign_vars(veh);
env = mdl.env;
assign_vars(env);

f = zeros(veh.nx,1);
f(1:3) = x(4:6);
f(4:6) = u(1:3) - mdl.env.g * [0;0;1];

f_withoutp = f;
f = f*p(1);

end

% non-cvx constraint s
function [s] = non_cvx_constraint(pbm,mdl,x,u,p) 
    s = zeros(mdl.env.n_obs,1);
    for i = 1:mdl.env.n_obs
    E = mdl.env.obs(1,i);
    r = x(mdl.veh.id_r);
    H=E.H;
    c=E.c;
    s(i) = 1 - norm(H*(r -c'),2);
    end
end

function [gic] = initial_boundary(pbm,mdl,x,p)
% Set boundary conditions
rhs = zeros(mdl.veh.nx,1);
rhs(mdl.veh.id_r) = mdl.traj.r0;
rhs(mdl.veh.id_v) = mdl.traj.v0;
% rhs(mdl.veh.id_E) = mdl.traj.E0;
% rhs(mdl.veh.id_R) = mdl.traj.R0;
gic = x(:,1)-rhs;
end

function [gtc] = final_boundary(pbm,mdl,x,p)
% Set Terminal boundary conditions
rhs = zeros(mdl.veh.nx,1);
rhs(mdl.veh.id_r) = mdl.traj.rf;
rhs(mdl.veh.id_v) = mdl.traj.vf;
% rhs(mdl.veh.id_att) = mdl.traj.attf;
% rhs(mdl.veh.id_ratt) = mdl.traj.rattf;

% rhs(mdl.veh.id_E) = mdl.traj.Ef;
% rhs(mdl.veh.id_R) = mdl.traj.Rf;
% mask = zeros(mdl.veh.nx);
% id_rvatt = 1:(mdl.veh.id_ratt(end));
% 
% %mask is mulitplied such that gtc does not constrain the variables E and R
% %and only cosntrains r,v,att,ratt at the final moment.
% mask(id_rvatt,id_rvatt)=eye(id_rvatt(end));
% 
% gtc = mask*x(:,pbm.pars.N)-mask*rhs;

gtc = x(:,pbm.pars.N) - rhs;
end



function [C,D,G,resd] = non_cvx_constraint_discretize_linearize(pbm,mdl,x_ref,p_ref,u_ref)
N = pbm.pars.N;
n_obs = mdl.env.n_obs;
obs = mdl.env.obs;

nx= mdl.veh.nx;
nu = mdl.veh.nu;
np= mdl.veh.np;
id_r = mdl.veh.id_r;

for k = 1:N
% s
s = non_cvx_constraint(pbm,mdl,x_ref(:,k),u_ref(:,k),p_ref);

% Jacobian ds/dx
C{k}= zeros(n_obs,nx);
    for i = 1:n_obs
    E = obs(1,i);
    r = x_ref(id_r,k);
    H=E.H;
    c=E.c;
    C{k}(i,id_r)= -H'*H*(r-c')/norm(H*(r-c'),2);
    end

% Jacobian ds/du
D{k} = zeros(n_obs,nu);

% Jacobian ds/dp
G{k} = zeros(n_obs,1);

% residual for linearization of s
resd{k} = s- C{k}*x_ref(:,k) - D{k}*u_ref(:,k) - G{k}*p_ref;
end
   
end

function [H0,K0,l0,Hf,Kf,lf] = boundary_linearize(pbm,mdl,x_ref,p_ref)
% Set boundary conditions
veh = mdl.veh;

% Initial Conditions
gic = initial_boundary(pbm,mdl,x_ref,p_ref);
% dg/dx0
H0 = eye(veh.nx);
% dg/dp
K0 = zeros(veh.nx,veh.np);
% lf = gic - H*x(0) - K*p
l0= gic-H0*x_ref(:,1)-K0*p_ref;

% Final conditions
gtc = final_boundary(pbm,mdl,x_ref,p_ref);
% dg/dx
% mask = zeros(mdl.veh.nx);
% id_rvatt = 1:(mdl.veh.id_ratt(end));
% %mask is mulitplied such that gtc does not constrain the variables E and R
% %and only cosntrains r,v,att,ratt at the final moment.
% mask(id_rvatt,id_rvatt)=eye(id_rvatt(end));

Hf = eye(veh.nx);
% dg/dp
Kf = zeros(veh.nx,veh.np);
% lf = gtc - H*x(1) - K*p
lf= gtc-Hf*x_ref(:,pbm.pars.N)-Kf*p_ref;
end 

function [A,Bm,Bp,F,res,Em,defect]  = scp__discretize(pbm,mdl,x_ref, u_ref, p_ref)
    % Parameters
    nx = mdl.veh.nx;
    nu = mdl.veh.nu;
    np = mdl.veh.np;
    N = pbm.pars.N;
    Nsub = pbm.pars.Nsub;
    t = pbm.common.t_grid;
    sz_E = size(pbm.common.Em);
    iSx = pbm.common.scale.iSx;

    A = cell(N,1);
    Bm = cell(N,1);
    Bp = cell(N,1);
    F = cell(N,1);
    res = cell(N,1);
    Em = cell(N,1);
    defect = zeros(nx,N);
    % Initialization
    idcs = pbm.common.idcs;
    V0 = zeros(idcs.id_sz,1);
    V0(idcs.id_A) = reshape(eye(nx), [], 1);
%     feas = true;

    % Propagate individually over each discrete-time interval
    for k = 1:N-1
        % Reset the state initial condition
        V0(idcs.id_x) = x_ref(:,k);

        % Integrate
        f = @(t, V) scp__derivs(t, V, k, pbm, mdl,u_ref, p_ref);
        %t_subgrid = linspace(t(k), t(k+1), Nsub);
        [t_subgrid, V_subgrid ]= ode45(f, [t(k),t(k+1)], V0, odeset('InitialStep',((t(k+1)-t(k))/Nsub)));
        % V = rk4(f, V0, t_subgrid, traj.integ_actions);
        V = V_subgrid(end,:)';
        % Get the raw RK4 results
        xV = V(idcs.id_x,1);
        AV = V(idcs.id_A,1);
        BmV = V(idcs.id_Bm,1);
        BpV = V(idcs.id_Bp,1);
        FV = V(idcs.id_F,1);
        rV = V(idcs.id_r,1);
        EmV = V(idcs.id_Em,1);
        
        % Extract the discrete-time update matrices for this time interval
        A_k = reshape(AV, nx, nx);
        Bm_k = A_k*reshape(BmV, nx, nu);
        Bp_k = A_k*reshape(BpV, nx, nu);
        F_k = A_k*reshape(FV, nx, np);
        r_k = A_k*rV;
        Em_k = A_k*reshape(EmV, sz_E);

        % Save the discrete-time update matrices
        A{k} = A_k;
        Bm{k} = Bm_k;
        Bp{k} = Bp_k;
        F{k} = F_k;
        res{k} = r_k;
        Em{k} = Em_k;
        
        % Take this opportunity to comput the defect, which will be needed
        % later for the trust region update
        
        
        defect(:,k) = x_ref(:,k+1)-xV;
%          if norm(iSx*ref.defect(:,k),Inf) > pbm.pars.feas_tol
%             feas = false;
%          end
     %dyn = struct('A{k}',A{k},'Bm{k}',Bm{k},'Bp{k}',Bp{k},' F{k}', F{k},'r{k}',r{k},'E{k}',E{k});     
   
    end
end

function dVdt = scp__derivs(t, V, k, pbm, mdl, u_ref,p_ref)
    % Parameters
    nx = mdl.veh.nx;
    N = pbm.pars.N;
    t_grid = pbm.common.t_grid;
    t_span = t_grid(k:k+1);

    % Get current values
    idcs = pbm.common.idcs;
    x = V(idcs.id_x);
    %u = linterp(t, u_ref(:, k:k+1), t_span);
    
    Phi = reshape(V(idcs.id_A), nx, nx);
    % sigma_m = (t_span(2)-t)/(t_span(2)-t_span(1));
    % sigma_p = (t-t_span(1))/(t_span(2)-t_span(1));
    sigma_m = 1;
    sigma_p = 0;
    u = sigma_m*u_ref(:,k) +sigma_p*u_ref(:,k+1);
    p = p_ref;
    % Compute the state time derivative and local linearization
    [f,f_withoutp] = dynamics(pbm,mdl, x, u, p);
    [A,B,F] = dynamics_matrices(pbm,mdl, x, u, p);
    B_m = sigma_m * B;
    B_p = sigma_p * B;

    
    r = f - A*x - B*u - F*p;
    E = pbm.common.Em;

    % Compute the running derivatives for the discrete-time state update
    % matrices

    iPhi = Phi\eye(nx);
    dPhidt = A*Phi;
    dBmdt = iPhi*B_m;
    dBpdt = iPhi*B_p;
    dFdt = iPhi*F;
    drdt = iPhi*r;
    dEdt = iPhi*E;
    
    dVdt = [f; dPhidt(:); dBmdt(:); dBpdt(:);
            dFdt(:); drdt(:); dEdt(:)];
end

function [A,B,F] = dynamics_matrices(pbm,mdl,x,u,p)
% dynamics constraint function 'f'
veh= mdl.veh;

assign_vars(veh);

[f,f_withoutp] = dynamics(pbm,mdl, x, u, p);  
% linearised about reference : Jacobian df/dx
A=zeros(nx,nx);  
% A(id_r, id_v) = eye(3);
A(1,4) = 1;
A(2,5) = 1;
A(3,6) = 1;

A = A*p(1);

B=zeros(nx,nu);

B(4,1) = 1;
B(5,2) = 1;
B(6,3) = 1;

B = B.*p(1);

F=zeros(nx,np);
F(:,1) = f_withoutp;

end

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
        %s = non_cvx_constraint(pbm,mdl,x(:,k),u(:,k),p);
        s=0;
        r =  pbm.pars.lambda*scvx__P(delta_k,max(s,0));      
    end

    for k = 1:N-1
        delta_t = t_grid(k+1) - t_grid(k);
        % Using trapezoidal intergration 
        F = F + 0.5 * delta_t * (nonlinearloss(k+1)+nonlinearloss(k));
    end

    % Cost Penalty for non-linear terminal cost 
    gic = initial_boundary(pbm,mdl,x,p);
    gtc = final_boundary(pbm,mdl,x,p);
    F= F + p + pbm.pars.lambda*scvx__P(gic,gtc);
    FNL =F;
end

function deviation = scp__solution_deviation(pbm,x,p,x_ref,p_ref)
    % Extract value
    N = pbm.pars.N;
    q = Inf;
    scale = pbm.common.scale;
    % repmat() function repeats the vector scale.cx N times along the 
    % second dimension to create a matrix CX.
    CX = repmat(scale.cx,1,N);
    xh = scale.iSx*(x-CX);
    ph = scale.iSp*(p-scale.cp);
    xh_ref = scale.iSx*(x_ref-CX);
    ph_ref = scale.iSp*(p_ref-scale.cp);

    % Compute deviation
    dp = norm(ph-ph_ref, q);
    dx = 0.0;
    for k = 1:N
        dx = max(dx, norm(xh(:,k)-xh_ref(:,k), q));
    end
    deviation = dp+dx;
end

function [eta, x_ref, u_ref, p_ref]= scvx__update_rule(pbm,rho,eta,x,u,p,x_ref,u_ref,p_ref)
    rho_0 = pbm.pars.rho_0;
    rho_1 = pbm.pars.rho_1;
    rho_2 = pbm.pars.rho_2;
    beta_sh = pbm.pars.beta_sh;
    beta_gr = pbm.pars.beta_gr;
    eta_lb = pbm.pars.eta_lb;
    eta_ub = pbm.pars.eta_ub;

    % Apply update logic
    % Prediction below means "prediction of cost improvement by the linearized
    % model"
    if rho<rho_0
        % Very poor prediction
        eta = max(eta_lb, eta/beta_sh);
        x_ref = x_ref;
        u_ref = u_ref;
        p_ref = p_ref;
%         tr_update = "S";
%         reject = true;
    elseif rho_0<=rho && rho <rho_1
        % Mediocre prediction
        eta = max(eta_lb, eta/beta_sh);
        x_ref = x;
        u_ref = u;
        p_ref = p;
%         sol.tr_update = "S";
%         sol.reject = false;
    elseif rho_1<=rho && rho<rho_2
        % Good prediction
        eta = eta;
        x_ref = x;
        u_ref = u;
        p_ref = p;
%         sol.tr_update = "";
%         sol.reject = false;
    else
        % Excellent prediction
        eta = min(eta_ub, beta_gr*eta);
        x_ref = x;
        u_ref = u;
        p_ref = p;
%         sol.tr_update = "G";
%         sol.reject = false;
    end
end

function assign_vars(pbm)
    field_names = fieldnames(pbm);
    for i = 1:numel(field_names)
        assignin('caller', field_names{i}, pbm.(field_names{i}));
    end
end

function t_plot(n,PlotTraj)
   trajectory_plot(PlotTraj{n+1});
end

function trajectory_plot(x)
% Define the c and d vectors
c = x(1,:);
d = x(2,:);

% Define the circular obstacles
obstacle1_center = [1, 2];
obstacle1_radius = 1/2;

obstacle2_center = [2, 5];
obstacle2_radius = 2/3;

% Define the resolution of the plot
resolution = 100;

% Define the range of the plot
xmin = min(c) - 1;
xmax = max(c) + 1;
ymin = min(d) - 1;
ymax = max(d) + 1;

% Create a meshgrid of c and d values
[X,Y] = meshgrid(linspace(xmin,xmax,resolution), linspace(ymin,ymax,resolution));

% Compute the distance from each point on the meshgrid to each obstacle
distance_to_obstacle1 = sqrt((X-obstacle1_center(1)).^2 + (Y-obstacle1_center(2)).^2) - obstacle1_radius;
distance_to_obstacle2 = sqrt((X-obstacle2_center(1)).^2 + (Y-obstacle2_center(2)).^2) - obstacle2_radius;

% Create a contour plot of the distance to the obstacles
figure;
contour(X,Y,distance_to_obstacle1,[0,0],'r','LineWidth',2); % obstacle 1
hold on;
contour(X,Y,distance_to_obstacle2,[0,0],'b','LineWidth',2); % obstacle 2

% Plot the trajectory of c and d
plot(c,d,'k','LineWidth',2);

% Add the order number for each trajectory point
for i = 1:length(c)
    text(c(i),d(i),num2str(i),'HorizontalAlignment','center','VerticalAlignment','middle');
end

% Set the axis limits
axis([xmin,xmax,ymin,ymax]);

% Add a title and axis labels
title('Trajectory with Circular Obstacles');
xlabel('c');
ylabel('d');

% Add a legend
legend('Obstacle 1','Obstacle 2','Trajectory','Location','northwest');
end
