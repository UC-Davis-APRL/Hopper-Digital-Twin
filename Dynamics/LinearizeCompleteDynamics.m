function [A,B] = Linearize(x_ref,uin_ref)

%% Constants
syms g m Ixx Iyy Izz real;
syms rTx rTy rTz real;
syms Jalpha Jbeta omegaAlpha omegaBeta zetaAlpha zetaBeta real;

I = diag([Ixx, Iyy, Izz]);
rT = [rTx; rTy; rTz];

%% States
%% States
pn = sym('pn','real');
pe = sym('pe','real');
pd = sym('pd','real');

u = sym('u','real');
v = sym('v','real');
w = sym('w','real');

phi   = sym('phi','real');
theta = sym('theta','real');
psi   = sym('psi','real');

p = sym('p','real');
q = sym('q','real');
r = sym('r','real');

alpha    = sym('alpha','real');
beta     = sym('beta','real');
alphadot = sym('alphadot','real');
betadot  = sym('betadot','real');
%% Inputs
syms alpha_cmd beta_cmd T rcs real;

cphi = cos(phi);
sphi = sin(phi);

cth = cos(theta);
sth = sin(theta);

cpsi = cos(psi);
spsi = sin(psi);

R_b_i = [
    cpsi*cth, cpsi*sth*sphi - spsi*cphi, cpsi*sth*cphi + spsi*sphi;
    spsi*cth, spsi*sth*sphi + cpsi*cphi, spsi*sth*cphi - cpsi*sphi;
    -sth,     cth*sphi,                  cth*cphi
];

R_i_b = R_b_i.';

FT = T * [
    sin(beta);
    -sin(alpha)*cos(beta);
    -cos(alpha)*cos(beta)
    ];

%% Actuators

alphaddot = ...
    -2*zetaAlpha*omegaAlpha*alphadot ...
    -omegaAlpha^2*alpha ...
    +omegaAlpha^2*alpha_cmd;

betaddot = ...
    -2*zetaBeta*omegaBeta*betadot ...
    -omegaBeta^2*beta ...
    +omegaBeta^2*beta_cmd;

%% Position
posdot = R_b_i*[u;v;w];

pndot = posdot(1);
pedot = posdot(2);
pddot = posdot(3);

%% Velocity

Fg = m*g*[
    -sin(theta);
    cos(theta)*sin(phi);
    cos(theta)*cos(phi)
    ];

vdot_body = ...
    Fg/m + FT/m + ...
    [r*v - q*w;
    p*w - r*u;
    q*u - p*v];

udot = vdot_body(1);
vdot = vdot_body(2);
wdot = vdot_body(3);

%% Angles

eulerdot = [
    1 sin(phi)*tan(theta) cos(phi)*tan(theta);
    0 cos(phi)           -sin(phi);
    0 sin(phi)/cos(theta) cos(phi)/cos(theta)
    ]*[p;q;r];

phidot   = eulerdot(1);
thetadot = eulerdot(2);
psidot   = eulerdot(3);

%% Rates
omega = [p;q;r];

tau_thrust = cross(rT,FT);

tau_tvc = [
    Jalpha*alphaddot;
    Jbeta*betaddot*cos(alpha);
    Jbeta*betaddot*sin(alpha)
    ];

tau_rcs = [0;0;rcs];

tau = tau_thrust + tau_tvc+ tau_rcs;

omegadot = I \ (tau - cross(omega,I*omega));

pdot = omegadot(1);
qdot = omegadot(2);
rdot = omegadot(3);

%% derivative vector assembly

xdot = [
    pndot;
    pedot;
    pddot;
    udot;
    vdot;
    wdot;
    phidot;
    thetadot;
    psidot;
    pdot;
    qdot;
    rdot;
    alphadot;
    betadot;
    alphaddot;
    betaddot
];


%% State vector

x = [
    pn;
    pe;
    pd;
    u;
    v;
    w;
    phi;
    theta;
    psi;
    p;
    q;
    r;
    alpha;
    beta;
    alphadot;
    betadot
];


%% State Jacobian (A matrix)

A = jacobian(xdot, x);

%% Input vector

inputs = [alpha_cmd; beta_cmd; T; rcs];

%% Input Jacobian (B matrix)

B = jacobian(xdot, inputs);


%% Substitute physical parameters

run('Params/RocketParameter.m')

paramVars = [
    g, m, Ixx, Iyy, Izz, ...
    rTx, rTy, rTz, ...
    Jalpha, Jbeta, ...
    omegaAlpha, omegaBeta, ...
    zetaAlpha, zetaBeta
    ];

paramVals = [
    P.g, P.m, P.Ixx, P.Iyy, P.Izz, ...
    P.rT(1), P.rT(2), P.rT(3), ...
    P.Jalpha, P.Jbeta, ...
    P.omegaAlpha, P.omegaBeta, ...
    P.zetaAlpha, P.zetaBeta
    ];

A = subs(A, paramVars, paramVals);
B = subs(B, paramVars, paramVals);

A = subs(A, x, x_ref);
B = subs(B, x, x_ref);

A = subs(A, inputs, uin_ref);
B = subs(B, inputs, uin_ref);

%% Convert to numerical matrices

A = double(A);
B = double(B);

co = ctrb(A,B);
co_rank = rank(co)
end