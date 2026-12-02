
function [A,B] = LinearizeAttitudeDynamics(xa_ref,P,T,uin_ref)

    % Symbolic states
    phi = sym('phi');
    theta = sym('theta');
    psi = sym('psi');
    
    p = sym('p');
    q = sym('q');
    r = sym('r');
    syms alpha_g beta_g alpha_dot beta_dot

    % Symbolic inputs
    alpha = sym('alpha')
    beta = sym('beta')
    rcs = sym('rcs')

    % Full state and input vectors
    xa = [phi; theta; psi; p; q; r; ...
          alpha_g; beta_g; alpha_dot; beta_dot];

    uin = [alpha; beta; rcs];

    % Actuator dynamics
    alpha_ddot = -2*P.zetaAlpha*P.omegaAlpha*alpha_dot ...
        - P.omegaAlpha^2*alpha_g ...
        + P.omegaAlpha^2*alpha;

    beta_ddot = -2*P.zetaBeta*P.omegaBeta*beta_dot ...
        - P.omegaBeta^2*beta_g ...
        + P.omegaBeta^2*beta;

    % Euler angle kinematics
    phi_dot = p + sin(phi)*tan(theta)*q ...
        + cos(phi)*tan(theta)*r;

    theta_dot = cos(phi)*q - sin(phi)*r;

    psi_dot = sin(phi)/cos(theta)*q ...
        + cos(phi)/cos(theta)*r;

    % Thrust force in body coordinates
    F_T = T * [
        sin(beta_g);
        -sin(alpha_g)*cos(beta_g);
        -cos(alpha_g)*cos(beta_g)
    ];

    % Moments
    tau_T = cross(P.rT,F_T);

    tau_gimbal = [
        P.Jalpha*alpha_ddot;
        P.Jbeta*beta_ddot*cos(alpha_g);
        -P.Jbeta*beta_ddot*sin(alpha_g)
    ];

    tau = tau_T + tau_gimbal + [0; 0; rcs];

    % Rotational dynamics
    omega = [p; q; r];

    omega_dot = P.I \ (tau - cross(omega,P.I*omega));

    p_dot = omega_dot(1);
    q_dot = omega_dot(2);
    r_dot = omega_dot(3);

    % Full state derivative
    xa_dot = [
        phi_dot;
        theta_dot;
        psi_dot;
        p_dot;
        q_dot;
        r_dot;
        alpha_dot;
        beta_dot;
        alpha_ddot;
        beta_ddot
    ];

    % Jacobians
    A_sym = jacobian(xa_dot,xa);
    B_sym = jacobian(xa_dot,uin);

    % Evaluate at reference state and input
    vars = [xa; uin];
    vals = [xa_ref(:); uin_ref(:)];

    A = double(subs(A_sym,vars,vals));
    B = double(subs(B_sym,vars,vals));

end
