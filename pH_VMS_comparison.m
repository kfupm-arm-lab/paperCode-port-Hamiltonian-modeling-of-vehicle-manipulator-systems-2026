clc;
clear;

% Compare recorded simulation signals against the port-Hamiltonian
% re-simulation reconstructed from the same initial state.
addpath('ModernRobotics-master/packages/MATLAB/mr');  % Load Modern Robotics package
addpath('helper-functions');                              % Load course helper functions

scenario = 'simulation_history_20260625_150329'; % Sc1
%scenario = 'simulation_history_20260625_150158'; % Sc2
%scenario = 'simulation_history_20260625_175207';  % Sc2 but for 5 seconds
scenario = 'simulation_history_20260626_011653';
load(strcat('data/',scenario,'.mat'));
load('data/tutorial_1.mat');

% Set true to regenerate pH histories and append them to the scenario file.
runSimulation = true;

if runSimulation
    %% Robotic Systems Toolbox Output Processing

    A = local_connection(M_b,M_bm,params);
    M_m_hat = schur_comp(A,M_bm,M_m,params);
    dA = diff_connection(A,q_sym,params);

    M_b = subs_struct(M_b,params);
    M_b_inv = inv(M_b);
    M_m = subs_struct(M_m,params);
    M_m_inv = inv(M_m);
    M_bm = subs_struct(M_bm,params);
    M_m_hat = subs_struct(M_m_hat,params);
    M_m_hat_inv = inv(M_m_hat);

    p_hat_history = zeros(3,numel(tVec));
    v_hat_history = zeros(3,numel(tVec));
    pi_hat_history = zeros(2,numel(tVec));
    q_history = zeros(2,numel(tVec));

    for k = 1:numel(tVec)
        config = config_history(k,:);

        eul = quat2eul(config(1:4));
        h = [eul(1), config([5 6])];
        q = config([8 9]);

        twist = twist_history(k,:);

        twist2d = twist;
        twist2d([1 2 6]) = [];

        v = [twist2d(1); twist2d(2); twist2d(3)];
        qdot = [twist2d(4); twist2d(5)];

        M_b_num = double(subs(M_b,q_sym,q));
        M_bm_num = double(subs(M_bm,q_sym,q));
        A_num = double(subs(A,q_sym,q));
        M_m_hat_num = double(subs(M_m_hat,q_sym,q));

        p_hat = M_b_num*v + M_bm_num*qdot;
        v_hat = v + A_num*qdot;
        pi_hat = M_m_hat_num*qdot;

        p_hat_history(:,k) = p_hat;
        v_hat_history(:,k) = v_hat;
        pi_hat_history(:,k) = pi_hat;
        q_history(:,k) = q';
    end

    %% Port-Hamiltonian VMS Simulation

    p_hat_pH_history = zeros(3,numel(tVec));
    v_hat_pH_history = zeros(3,numel(tVec));
    pi_hat_pH_history = zeros(2,numel(tVec));
    q_pH_history = zeros(2,numel(tVec));

    config = config_history(1,:);
    q = config([8 9]);
    q_pH_history(:,1) = q';
    p_hat = p_hat_history(:,1);
    pi_hat = pi_hat_history(:,1);

    p_hat_pH_history(:,1) = p_hat;
    pi_hat_pH_history(:,1) = pi_hat;
    q_pH_history(:,1) = q';

    for k = 2:numel(tVec)
        ext_forces2d = ext_forces;
        ext_forces2d([1 2 6]) = [];
        w = [ext_forces2d(1); ext_forces2d(2); ext_forces2d(3)];
        tau = [ext_forces2d(4); ext_forces2d(5)];

        M_b_inv_num = double(subs(M_b_inv,q_sym,q));
        M_m_hat_inv_num = double(subs(M_m_hat_inv,q_sym,q));
        ad_p = lie_poisson_tensor(p_hat);
        A_num = double(subs(A,q_sym,q));

        v_hat = M_b_inv_num*p_hat;
        q_dot = M_m_hat_inv_num*pi_hat;

        p_hat_dot = ad_p*v_hat - ad_p*A_num*q_dot;

        L_num = compute_L(dA,q_sym,q,p_hat);
        B = compute_B(A_num,L_num,ad_p);

        % Hamiltonian gradients with respect to shape coordinates.
        dHb_dq = gradient_Hamiltonian_q(M_b_inv,p_hat,q_sym,q);
        dHm_dq = gradient_Hamiltonian_q(M_m_hat_inv,pi_hat,q_sym,q);

        pi_hat_dot = -A_num'*ad_p*v_hat - B*q_dot - dHb_dq - dHm_dq + tau;

        % Integrate
        p_hat = p_hat + p_hat_dot*dt;
        pi_hat = pi_hat + pi_hat_dot*dt;
        q = q + (q_dot*dt)';
        q = wrapToPi(q);

        % Store the results
        p_hat_pH_history(:,k) = p_hat;
        v_hat_pH_history(:,k) = v_hat;
        pi_hat_pH_history(:,k) = pi_hat;
        q_pH_history(:,k) = q';
    end

    save(strcat('data/',scenario,'.mat'), 'p_hat_history', 'v_hat_history', 'pi_hat_history', 'q_history', ...
        'p_hat_pH_history', 'v_hat_pH_history', 'pi_hat_pH_history', 'q_pH_history', '-append');
end

%% Plot comparison of the results

time = tVec;

figure('Name','p-hat comparison','Color','w');
for i = 1:3
    subplot(3,1,i)
    plot(time,p_hat_history(i,:),'LineWidth',1.2); hold on;
    plot(time,p_hat_pH_history(i,:),'--','LineWidth',1.2);
    grid on;
    ylabel(sprintf('p_%d',i));
    if i == 1
        legend('Lagrangian','pH','Location','best');
    end
end
xlabel('Time [s]');

% Save Figure
saveas(gcf,strcat('figures/',scenario,'_p_hat_comparison.png'));
saveas(gcf,strcat('figures/',scenario,'_p_hat_comparison.eps'),'epsc');


figure('Name','pi-hat comparison','Color','w');
for i = 1:2
    subplot(2,1,i)
    plot(time,pi_hat_history(i,:),'LineWidth',1.2); hold on;
    plot(time,pi_hat_pH_history(i,:),'--','LineWidth',1.2);
    grid on;
    ylabel(sprintf('\\pi_%d',i));
    if i == 1
        legend('Lagrangian','pH','Location','best');
    end
end
xlabel('Time [s]');

% Save Figure
saveas(gcf,strcat('figures/',scenario,'_pi_hat_comparison.png'));
saveas(gcf,strcat('figures/',scenario,'_pi_hat_comparison.eps'),'epsc');

figure('Name','q comparison','Color','w');
for i = 1:2
    subplot(2,1,i)
    plot(time,q_history(i,:),'LineWidth',1.2); hold on;
    plot(time,q_pH_history(i,:),'--','LineWidth',1.2);
    grid on;
    ylabel(sprintf('q_%d',i));
    if i == 1
        legend('Lagrangian','pH','Location','best');
    end
end
xlabel('Time [s]');

% Save Figure
saveas(gcf,strcat('figures/',scenario,'_q_comparison.png'));
saveas(gcf,strcat('figures/',scenario,'_q_comparison.eps'),'epsc');

fprintf("Done\\n");

%% Port-Hamiltonian VMS Functions

function A = local_connection(M_b,M_bm,params)
    %LOCAL_CONNECTION Compute local connection A(q) = M_b^{-1} M_bm.
    A = simplify(M_b\M_bm);
    A = simplify(subs_struct(A,params));
end

function M_m_hat = schur_comp(A,M_bm,M_m,params)
    %SCHUR_COMP Compute reduced manipulator inertia via Schur complement.
    M_m_hat = simplify(M_m - A'*M_bm);
    M_m_hat = simplify(subs_struct(M_m_hat,params));
end

function dA = diff_connection(A,q_sym,params)
    %DIFF_CONNECTION Symbolic derivatives of local connection wrt shape q.
    n = numel(q_sym);
    dA = cell(n,1);
    for i = 1:n
        dA{i} = simplify(diff(A,q_sym{i}));
        dA{i} = simplify(subs_struct(dA{i},params));
    end
end

function L = compute_L(dA,q_sym,q,p)
    %COMPUTE_L Build L(q,p) coupling term used in pH dynamics.
    n = numel(q_sym);
    L = zeros(n,n);

    for i = 1:n
        dA_i = double(subs(dA{i},q_sym,q));
        L(:,i) = dA_i'*p;
    end
end

function ad_p = lie_poisson_tensor(p)
    %LIE_POISSON_TENSOR Coadjoint tensor ad_p for planar/spatial cases.
    dimG = numel(p);
    ad_p = zeros(dimG,dimG,"like",p);
    if dimG == 3
        ad_p(1,3) = p(2);
        ad_p(3,1) = -p(2);
        ad_p(2,1) = p(3);
        ad_p(1,2) = -p(3);
    elseif dimG == 6
        ad_p(1:3,1:3) = VecToso3(p(1:3));
        ad_p(1:3,4:6) = VecToso3(p(4:6));
        ad_p(4:6,1:3) = VecToso3(p(4:6));
    end
end

function B = compute_B(A,L,ad_p)
    %COMPUTE_B Assemble skew-symmetric interconnection block B(q,p).
    B = -A'*ad_p*A + L - L';
end

function dH_dq = gradient_Hamiltonian_q(M_inv,mom,q_sym,q)
    %GRADIENT_HAMILTONIAN_Q Compute dH/dq from H = 0.5 * p' * M^{-1}(q) * p.
    m = numel(mom);
    n = numel(q_sym);
    dM_inv_dq = cell(n,1);
    N_tr = zeros(n,m);
    for i = 1:n
        dM_inv_dq{i} = diff(M_inv,q_sym{i});
        N_tr(i,:) = 0.5*mom'*double(subs(dM_inv_dq{i},q_sym,q));
    end

    dH_dq = N_tr*mom;
end
