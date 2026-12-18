function uout = MPC_Pendulum(currentx, u_prev, t)
persistent Controller

currentx = currentx(:);

if t == 0 || isempty(Controller)
    % model
    ts = 0.002;
    Rm = 7.5; kt = 0.042; km = 0.042;
    mr = 0.095; r = 0.085; br = 1.0e-3; Jr = (mr*r^2)/3;
    mp = 0.024; Lp = 0.129; bp = 5.0e-5; l = Lp/2; Jp = mp*Lp^2/3; g = 9.81;

    M = [Jr+mp*r^2 -mp*l*r;
         mp*l*r -Jp];
    F = [0 0 km*kt/(-Rm)-br 0;
         0 -mp*g*l 0 bp];
    G = [kt/Rm; 0];

    Ac = [0 0 1 0; 0 0 0 1; M\F];
    Bc = [0; 0; M\G];

    A = eye(4) + ts*Ac;
    B = ts*Bc;

    % weights and horizon
    Q = diag([10 100 1 1]);
    R = 5;
    N = 30;

    u_min = -10;
    u_max = 10;
    du_min = -2;
    du_max = 2;

    % terminal cost P
    [~, P] = dlqr(A, B, Q, R);

    % YALMIP decision variables
    yalmip('clear')
    u = sdpvar(repmat(1,1,N), repmat(1,1,N));
    x = sdpvar(repmat(4,1,N+1), repmat(1,1,N+1));
    sdpvar u_last

    % objective and constraints
    constraints = [];
    objective = 0;

    for k = 1:N
        objective = objective + x{k}'*Q*x{k} + u{k}'*R*u{k};
        constraints = [constraints, x{k+1} == A*x{k} + B*u{k}];
        constraints = [constraints, u_min <= u{k} <= u_max];

        if k == 1
            du = u{1} - u_last;
        else
            du = u{k} - u{k-1};
        end
        constraints = [constraints, du_min <= du <= du_max];
    end

    objective = objective + x{N+1}'*P*x{N+1};

    % solver settings
    ops = sdpsettings('solver','quadprog','verbose',0);
    Controller = optimizer(constraints, objective, ops, {x{1}, u_last}, u{1});

    [uout, problem] = Controller(currentx, u_prev);
    if problem
        uout = 0;
    end
else
    [uout, problem] = Controller(currentx, u_prev);
    if problem
        uout = 0;
    end
end
end
