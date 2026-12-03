function [controls, Xerr, Xerr_integral, manipulability] = FeedbackControl( X, Xd, Xd_next, Kp, Ki, dt, Xerr_integral, joint_angles)

    l = 0.235;
    w = 0.15;
    r = 0.0475;
    
    Blist = [0  0  1   0       0.033   0;
             0 -1  0  -0.5076  0       0;
             0 -1  0  -0.3526  0       0;
             0 -1  0  -0.2176  0       0;
             0  0  1   0       0       0]';
    
    Tb0 = [1 0 0 0.1662;
           0 1 0 0;
           0 0 1 0.0026;
           0 0 0 1];
    
    M = [1 0 0 0.033;
           0 1 0 0;
           0 0 1 0.6546;
           0 0 0 1];
    
    % calculate Xerr using X and Xd
    Xerr_mat = MatrixLog6(TransInv(X) * Xd);
    Xerr = se3ToVec(Xerr_mat);
    Xerr_integral = Xerr_integral + Xerr * dt;
    
    % compute feedforward twist Vd
    Vd_mat = (1/dt) * MatrixLog6(TransInv(Xd) * Xd_next);
    Vd = se3ToVec(Vd_mat);
    
    % adjoint matrix that transforms Vd from {desired ee} to {real ee}
    Adj = Adjoint(TransInv(X) * Xd);
    
    % calculate final twist V = feedforward + PI feedback control
    V = Adj * Vd + Kp * Xerr + Ki * Xerr_integral;
    
    % translate V into wheel and joint speeds using the Jacobian pseudoinverse
    Jarm = JacobianBody(Blist, joint_angles);
    
    F = (r/4) * [ -1/(l+w),  1/(l+w),  1/(l+w), -1/(l+w);
                   1,         1,         1,        1;
                  -1,         1,        -1,        1];
    
    F6 = [0 0 0 0; 0 0 0 0; F(1,:); F(2,:); F(3,:); 0 0 0 0];
    T0e = FKinBody(M, Blist, joint_angles);
    Teb = TransInv(T0e) * TransInv(Tb0);
    Jbase = Adjoint(Teb) * F6;
    Je = [Jbase Jarm];
    s = svd(Je);
    manipulability = max(s) / min(s);
    controls = pinv(Je) * V;

end