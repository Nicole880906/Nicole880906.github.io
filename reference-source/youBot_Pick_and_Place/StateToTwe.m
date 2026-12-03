% calculate current pose using FK

function Twe = StateToTwe(state)
    phi = state(1);
    x   = state(2);
    y   = state(3);
    thetalist = state(4:8)';
    
    Tb0 = [1 0 0 0.1662;
           0 1 0 0;
           0 0 1 0.0026;
           0 0 0 1];
    
    M = [1 0 0 0.033;
           0 1 0 0;
           0 0 1 0.6546;
           0 0 0 1];
    
    Blist = [0  0  1   0       0.033   0;
             0 -1  0  -0.5076  0       0;
             0 -1  0  -0.3526  0       0;
             0 -1  0  -0.2176  0       0;
             0  0  1   0       0       0]';
    
    Tsb = [cos(phi) -sin(phi) 0 x;
           sin(phi)  cos(phi) 0 y;
           0         0        1 0.0963;
           0         0        0 1];
    
    T0e = FKinBody(M, Blist, thetalist);
    Twe = Tsb * Tb0 * T0e;
end