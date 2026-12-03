% given current robot state and the control, calculates where the robot
% will be after dt
function next_state = NextState(state, control, dt, max_speed)

    phi = state(1);
    x   = state(2);
    y   = state(3);
    joint = state(4:8);
    wheel = state(9:12);
    u = control(1:4);
    omega = control(5:9);
    
    l = 0.235;
    w = 0.15;
    r = 0.0475;
    F = (r/4) * [ -1/(l+w),  1/(l+w),  1/(l+w), -1/(l+w);
                   1,         1,         1,        1;
                  -1,         1,        -1,        1];
    
    d_theta = u * dt;
    Vb = F * d_theta';
    
    wbz = Vb(1);
    vbx = Vb(2);
    vby = Vb(3);
    
    if abs(wbz) < 1e-9
        delta_qb = [0; vbx; vby];
    else
        delta_qb = [wbz;
                    (vbx*sin(wbz) + vby*(cos(wbz)-1)) / wbz;
                    (vby*sin(wbz) + vbx*(1-cos(wbz))) / wbz];
    end

    % update joint and wheel
    new_joint = joint + omega * dt;
    new_wheel = wheel + u * dt;
    
    T = [1, 0, 0;
         0, cos(phi), -sin(phi);
         0, sin(phi),  cos(phi)];
    
    delta_q = T * delta_qb;
    
    new_phi = phi + delta_q(1);
    new_x   = x   + delta_q(2);
    new_y   = y   + delta_q(3);
    
    next_state = [new_phi, new_x, new_y, new_joint, new_wheel];

end

