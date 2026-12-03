function traj = TrajectoryGenerator(Tstandby, Tcube_start, Tcube_end, Tce_grasp, Tce_standoff, k)

    method = 5;

    % time period of each segment
    Tf1 = 16; Tf2 = 5; Tf3 = 3; Tf4 = 5; Tf5 = 10;
    Tf6 = 5; Tf7 = 3; Tf8 = 5; Tf9 = 16;

    % number of steps in each segment
    N1 = round(Tf1 * k / 0.01);
    N2 = round(Tf2 * k / 0.01);
    N3 = round(Tf3 * k / 0.01);
    N4 = round(Tf4 * k / 0.01);
    N5 = round(Tf5 * k / 0.01);
    N6 = round(Tf6 * k / 0.01);
    N7 = round(Tf7 * k / 0.01);
    N8 = round(Tf8 * k / 0.01);
    N9 = round(Tf9 * k / 0.01);
    
    % define the poses of grasping and releasing the cube
    Tstandoff1  = Tcube_start * Tce_standoff;
    Tgrasp      = Tcube_start * Tce_grasp;
    Tstandoff2  = Tcube_end   * Tce_standoff;
    Trelease    = Tcube_end   * Tce_grasp;
    
    traj1 = ScrewTrajectory(Tstandby, Tstandoff1, Tf1, N1, method);
    csv1 = MatrixtoArray(traj1, 0);
    
    traj2 = ScrewTrajectory(Tstandoff1, Tgrasp, Tf2, N2, method);
    csv2 = MatrixtoArray(traj2, 0);
    
    csv3 = repmat(csv2(end,:), N3, 1);
    csv3(:,13) = 1;
    
    traj4 = ScrewTrajectory(Tgrasp, Tstandoff1, Tf4, N4, method);
    csv4 = MatrixtoArray(traj4, 1);
    
    traj5 = ScrewTrajectory(Tstandoff1, Tstandoff2, Tf5, N5, method);
    csv5 = MatrixtoArray(traj5, 1);
    
    traj6 = ScrewTrajectory(Tstandoff2, Trelease, Tf6, N6, method);
    csv6 = MatrixtoArray(traj6, 1);
    
    csv7 = repmat(csv6(end,:), N7, 1);
    csv7(:,13) = 0;
    
    traj8 = ScrewTrajectory(Trelease, Tstandoff2, Tf8, N8, method);
    csv8 = MatrixtoArray(traj8, 0);
    
    traj9 = ScrewTrajectory(Tstandoff2, Tstandby, Tf9, N9, method);
    csv9 = MatrixtoArray(traj9, 0);
    
    traj = [csv1; csv2; csv3; csv4; csv5; csv6; csv7; csv8; csv9];

end

% flatten the matrix and add gripper state
function array = MatrixtoArray(trajectory, gripper_state)
    n = length(trajectory);
    array = zeros(n, 13);

    for i = 1 : n
        T = trajectory{i};
        R = T(1:3, 1:3);
        p = T(1:3, 4);
        array(i,:) = [R(1,1), R(1,2), R(1,3), R(2,1), R(2,2), R(2,3), R(3,1), R(3,2), R(3,3), p(1), p(2), p(3), gripper_state];
    end
end


