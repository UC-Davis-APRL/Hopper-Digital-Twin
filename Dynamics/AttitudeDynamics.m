function xa_dot = AttitudeDynamics(xa,T,P,alpha,beta,rcs)

    % State vector
    phi       = xa(1);
    theta     = xa(2);
    psi       = xa(3);

    p         = xa(4);
    q         = xa(5);
    r         = xa(6);

    alpha_g   = xa(7);
    beta_g    = xa(8);

    alpha_dot = xa(9);
    beta_dot  = xa(10);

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

    F_T = T * [
         sin(beta_g);
        -sin(alpha_g)*cos(beta_g);
        -cos(alpha_g)*cos(beta_g)
    ];

    % Thrust moment about the center of mass
    tau_T = cross(P.rT,F_T);

    % Gimbal inertia coupling (as assumed in your model)
    tau_gimbal = [
         P.Jalpha*alpha_ddot;
         P.Jbeta*beta_ddot*cos(alpha_g);
        -P.Jbeta*beta_ddot*sin(alpha_g)
    ];

    % Total applied moment
    tau = tau_T + tau_gimbal + [
        0;
        0;
        rcs
    ];

    % Rigid-body rotational dynamics
    omega = [p; q; r];

    omega_dot = P.I \ (tau - cross(omega,P.I*omega));

    p_dot = omega_dot(1);
    q_dot = omega_dot(2);
    r_dot = omega_dot(3);

    % State derivative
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

end