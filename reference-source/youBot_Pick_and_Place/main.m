clear; clc;

k = 1;
dt = 0.01;
max_speed = 10000;
grasp_angle = 7 * pi / 10;
phi = 30 * pi / 180;
x =  0.2;
y = -0.2;
modes = ["best", "overshoot", "new task"];   % Three modes: best, overshoot, new_task


% initial ee pose in {world}
Tinit = [0 0 1 0; 0 1 0 0; -1 0 0 0.5; 0 0 0 1];
% cube pose in {world} before moving
Tcube_start = [1 0 0 1; 0 1 0 0; 0 0 1 0.025; 0 0 0 1];
% cube pose in {world} after moving
Tcube_end = [0 1 0 0; -1 0 0 -1; 0 0 1 0.025; 0 0 0 1];

% standoff ee pose in {cube} before grasping
Tce_standoff = [cos(grasp_angle) 0 sin(grasp_angle) 0; 0 1 0 0; -sin(grasp_angle) 0 cos(grasp_angle) 0.2; 0 0 0 1];
% ee pose in {cube} when grasping or releasing
Tce_act = [cos(grasp_angle) 0 sin(grasp_angle) 0; 0 1 0 0; -sin(grasp_angle) 0 cos(grasp_angle) 0; 0 0 0 1];

% run all three modes
for m = 1:length(modes)

    % ee state [phi, x, y, J1, J2, J3, J4, J5, W1, W2, W3, W4]
    state = [-phi, x, y, 0, 0, 0.2, -1.6, 0, 0, 0, 0, 0];

    % tuning kp and ki
    if modes(m) == "best"
        Kp = 2 * eye(6);
        Ki = 0 * eye(6);
    elseif modes(m) == "overshoot"
        Kp = 2 * eye(6);
        Ki = 15 * eye(6);
    elseif modes(m) == "new task"
        Tcube_start = [1 0 0 1.2; 0 1 0 1.2; 0 0 1 0.025; 0 0 0 1];
        Tcube_end = [0 1 0 2; -1 0 0 1; 0 0 1 0.025; 0 0 0 1];
        state = [phi, x, y, 0, 0, 0.2, -1.6, 0, 0, 0, 0, 0];
        Kp = 0.8 * eye(6);
        Ki = 0 * eye(6);
    end

    % generate N ee poses along reference trajectory [r11,r12,r13,r21,r22,r23,r31,r32,r33,px,py,pz,gripper state]
    reference_traj = TrajectoryGenerator(Tinit, Tcube_start, Tcube_end, Tce_act, Tce_standoff, k);
    
    N = size(reference_traj, 1);
    trajectory = zeros(N, 13);
    Xerr_list = zeros(N-1, 6);
    Xerr_integral = zeros(6,1);
    manipulability_list = zeros(N-1, 1);
    
    % generate controls
    for i = 1 : N-1
        % compute current ee pose
        X = StateToTwe(state);
        % compute desired current / next ee pose
        Xd = ArrayToMatrix(reference_traj(i,:));
        Xd_next = ArrayToMatrix(reference_traj(i+1,:));
    
        joint_angles = state(4:8)';
    
        % calculate twist error
        [controls, err, Xerr_integral, manipulability] = FeedbackControl(X, Xd, Xd_next, Kp, Ki, dt, Xerr_integral, joint_angles);
        % calculate next state
        state = NextState(state, controls', dt, max_speed);
    
        % store trajectory and error
        trajectory(i,:) = [state, reference_traj(i,13)];
        Xerr_list(i,:) = err';
        manipulability_list(i) = manipulability;
    end
    
    % add this step in list
    trajectory(N,:) = [state, reference_traj(N,13)];
    
    % plot error
    fig = figure('Visible', 'off');
    t = (0 : size(Xerr_list,1) - 1) * dt;
    plot(t, Xerr_list(:,1), t, Xerr_list(:,2), t, Xerr_list(:,3), ...
         t, Xerr_list(:,4), t, Xerr_list(:,5), t, Xerr_list(:,6));
    xlabel('Time (s)');
    ylabel('error');
    legend('wx','wy','wz','vx','vy','vz');
    title('End-Effector Error: '+ modes(m));
    grid on;
    saveas(fig, fullfile('./Results/', strcat('plot_err', modes(m), '.png')));
    close(fig);

    % plot error
    fig_m = figure('Visible', 'off');
    t = (0 : size(manipulability_list,1) - 1) * dt;
    plot(t, manipulability_list, 'LineWidth', 1.5);
    xlabel('Time (s)');
    ylabel('Manipulability \mu_1(Je)');
    title('Manipulability Factor: '+ modes(m));
    grid on;
    saveas(fig_m, fullfile('./Results/', strcat('plot_manipulability_', modes(m), '.png')));
    close(fig_m);

    % save files
    writematrix(trajectory, './Results/trajectory_'+modes(m)+'.csv');
    writematrix(Xerr_list, './Results/err_'+modes(m)+'.csv');
    % /Users/nicole/Desktop/MAE204/Final Project submission/Results/trajectory_best.csv
end