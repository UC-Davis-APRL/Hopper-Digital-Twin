function xp_dot = PositionDynamics(xp,a)
    v = xp(4:6);

    xp_dot = [
    v;
    a
    ];
end