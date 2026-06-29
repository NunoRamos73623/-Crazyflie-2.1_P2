clear; clc; close all;

%% PARÂMETROS DO CRAZYFLIE 2.1 do projeto 1
clear; clc; close all;


params.t = 20;          % Tempo de simulação segundos
params.m  = 0.045;      % Massa em kg 
params.g  = 9.81;       % Aceleração da gravidade (m/s^2)
params.L  = 0.03535;    % Comprimento Ortogonal (l*(raiz(2)/2))
params.CT = 3.72e-8;    % Coeficiente de Thrust
params.CQ = 7.73e-11;   % Coeficiente de Torque
params.ctau = params.CQ/params.CT; % Coeficiente Aerodinâmico
% Matriz de Inércia (Ixx, Iyy, Izz)
params.I  = diag([2.3951e-5, 2.3951e-5, 3.2347e-5]); 
% Matriz de Arrasto Aerodinâmico (Dx, Dy, Dz)
params.D  = diag([1e-4, 1e-4, 2e-4]); 

%% MODELO LINEAR EM ESPAÇO DE ESTADOS (1.3)

% Matriz A (6x6): Dinâmica de translação
A = [zeros(3,3),  eye(3); 
     zeros(3,3), -(1/params.m) * params.D];

% Matriz B (6x3): Entrada do atuador equivalente (ua)
B = [zeros(3,3); 
     eye(3)];

%% DESIGN DO CONTROLADOR LQR (1.4)
% Matriz Q (6x6): Penaliza o erro de [px, py, pz, vx, vy, vz]
% Damos mais importância (peso 10) para o drone ir para a posição certa,
% e menos importância (peso 1) para a velocidade com que lá chega.
Q = diag([10, 10, 10, 2, 2, 2]); 

% Matriz R (3x3): Penaliza o esforço de controlo [uax, uay, uaz]
% Peso pequeno (0.1) permite que o controlador use os motores de forma agressiva se necessário
R = diag([0.1, 0.1, 0.1]); 

% Cálculo da matriz de ganhos K
K = lqr(A, B, Q, R);

%% VERIFICAÇÃO DE ESTABILIDADE
A_cl = A - B*K; % Matriz em malha fechada
polos = eig(A_cl); % Valores próprios

disp('Matriz de Ganhos K:');
disp(K);
disp('Polos do sistema em malha fechada (devem ser todos negativos):');
disp(polos);

%% SIMULAÇÃO DO MODELO LINEAR, Malha Fechada
% Criar o sistema de espaço de estados em malha fechada
% x_dot = (A - B*K)*x
sys_cl = ss(A_cl, zeros(6,3), eye(6), zeros(6,3));

% Condição inicial: drone começa a 1 metro de distância nos 3 eixos
% x0 = [px; py; pz; vx; vy; vz]
x0 = [1; 1; 1; 0; 0; 0]; 

% Vetor de tempo de simulação (0 a 20 segundos)
t = 0:0.01:params.t; 

% Simulação 
[x_sim, t_sim] = initial(sys_cl, x0, t);

% Calcular a ação de controlo ao longo do tempo: ua = -Kx
% (Como x_sim sai como uma matriz [tempo x estados], multiplicamos por K transposto)
ua_sim = -(x_sim * K');

% GRÁFICOS SIMULAÇÃO LINEAR
figure('Name', 'Simulação Linear LQR - Eixo X', 'NumberTitle', 'off');

subplot(3,1,1);
plot(t_sim, x_sim(:,1), 'r', 'LineWidth', 1.5);
grid on;
title('Evolução no Eixo X - Posição');
ylabel('p_x (m)');

subplot(3,1,2);
plot(t_sim, x_sim(:,4), 'r--', 'LineWidth', 1.5);
grid on;
title('Evolução no Eixo X - Velocidade');
ylabel('v_x (m/s)');

subplot(3,1,3);
plot(t_sim, ua_sim(:,1), 'r', 'LineWidth', 1.5);
grid on;
title('Evolução no Eixo X - Esforço de Controlo');
xlabel('Tempo (s)');
ylabel('u_{ax} (m/s^2)');

% CONJUNTO 2: EIXO Y (Posição, Velocidade, Esforço)

figure('Name', 'Simulação Linear LQR - Eixo Y', 'NumberTitle', 'off');

subplot(3,1,1);
plot(t_sim, x_sim(:,2), 'g', 'LineWidth', 1.5);
grid on;
title('Evolução no Eixo Y - Posição');
ylabel('p_y (m)');

subplot(3,1,2);
plot(t_sim, x_sim(:,5), 'g--', 'LineWidth', 1.5);
grid on;
title('Evolução no Eixo Y - Velocidade');
ylabel('v_y (m/s)');

subplot(3,1,3);
plot(t_sim, ua_sim(:,2), 'g', 'LineWidth', 1.5);
grid on;
title('Evolução no Eixo Y - Esforço de Controlo');
xlabel('Tempo (s)');
ylabel('u_{ay} (m/s^2)');

% CONJUNTO 3: EIXO Z (Posição, Velocidade, Esforço)

figure('Name', 'Simulação Linear LQR - Eixo Z', 'NumberTitle', 'off');

subplot(3,1,1);
plot(t_sim, x_sim(:,3), 'b', 'LineWidth', 1.5);
grid on;
title('Evolução no Eixo Z - Posição');
ylabel('p_z (m)');

subplot(3,1,2);
plot(t_sim, x_sim(:,6), 'b--', 'LineWidth', 1.5);
grid on;
title('Evolução no Eixo Z - Velocidade');
ylabel('v_z (m/s)');

subplot(3,1,3);
plot(t_sim, ua_sim(:,3), 'b', 'LineWidth', 1.5);
grid on;
title('Evolução no Eixo Z - Esforço de Controlo');
xlabel('Tempo (s)');
ylabel('u_{az} (m/s^2)');

%% SIMULAÇÃO DO MODELO NÃO-LINEAR COMPLETO COM LQR (1.4/2ª Parte)

t_nl = 0:0.01:params.t;
N_nl = length(t_nl);
x_nl = zeros(6, N_nl);

% Mesma condição inicial do modelo linear (1 metro de distância)
x_nl(:,1) = [1; 1; 1; 0; 0; 0]; 

% Variáveis para guardar os ângulos e o thrust para o gráfico
angles_sim = zeros(3, N_nl-1); 
T_sim = zeros(1, N_nl-1);

dt = 0.01;
for k = 1:(N_nl-1)
    x_k = x_nl(:,k);
    v_k = x_k(4:6);
    
    % 1. O Controlador LQR calcula a aceleração desejada (ua)
    ua = -K * x_k;
    
   
    % 2. Inversão do ua para obter os comandos físicos reais
    T_m_raw = ua(3) + params.g; 
    
    % SATURAÇÃO DE THRUST: Impede thrust negativo e divisão por zero
    % O drone no mínimo pode cair quase em queda livre (T_m pequeno mas > 0)
    % E no máximo damos-lhe 2x a gravidade
    T_m = max(min(T_m_raw, 2*params.g), 0.1); 
    T = T_m * params.m;
    
    % Cálculo dos ângulos
    theta_raw = ua(1) / T_m;
    phi_raw = -ua(2) / T_m;
    
    % SATURAÇÃO DE ÂNGULOS: Limitar inclinação a +/- 30 graus (0.52 rad)
    theta = max(min(theta_raw, 0.52), -0.52);
    phi = max(min(phi_raw, 0.52), -0.52);
    psi = 0; 
    % O LQR não controla o Yaw
    
    % Guardar para os gráficos
    angles_sim(:,k) = [phi; theta; psi];
    T_sim(k) = T;
    
   % Matriz de Rotação Não-Linear
    c_phi = cos(phi); s_phi = sin(phi);
    c_th  = cos(theta); s_th  = sin(theta);
    c_psi = cos(psi); s_psi = sin(psi);
    
    R = [c_psi*c_th,  c_psi*s_th*s_phi - s_psi*c_phi,  c_psi*s_th*c_phi + s_psi*s_phi;
         s_psi*c_th,  s_psi*s_th*s_phi + c_psi*c_phi,  s_psi*s_th*c_phi - c_psi*s_phi;
        -s_th,        c_th*s_phi,                      c_th*c_phi];
    
    % 4. Dinâmica Não-Linear Verdadeira
    p_dot = v_k;
    
    % Cálculo do termo de drag não-linear exato
    drag_term = (1/params.m) * R * params.D * R' * v_k;
    
    % Equação diferencial da velocidade 
    v_dot = [0; 0; -params.g] + T_m * R * [0; 0; 1] - drag_term;
    
    % Integração
    x_nl(:,k+1) = x_nl(:,k) + [p_dot; v_dot] * dt;

end

% GRÁFICOS DA SIMULAÇÃO NÃO-LINEAR
figure('Name', 'Simulação Não-Linear LQR', 'NumberTitle', 'off');

% Posições Não Lineares
subplot(3,1,1);
plot(t_nl, x_nl(1,:), 'r', 'LineWidth', 1.5); hold on;
plot(t_nl, x_nl(2,:), 'g', 'LineWidth', 1.5);
plot(t_nl, x_nl(3,:), 'b', 'LineWidth', 1.5);
grid on;
title('Modelo Não Linear - Posição do Drone');
ylabel('Posição (m)');
legend('p_x', 'p_y', 'p_z');

% Velocidades Não Lineares
subplot(3,1,2);
plot(t_nl, x_nl(4,:), 'r--', 'LineWidth', 1.5); hold on;
plot(t_nl, x_nl(5,:), 'g--', 'LineWidth', 1.5);
plot(t_nl, x_nl(6,:), 'b--', 'LineWidth', 1.5);
grid on;
title('Modelo Não Linear - Velocidade do Drone');
ylabel('Velocidade (m/s)');
legend('v_x', 'v_y', 'v_z');

% Ângulos Reais (Roll, Pitch, Yaw)
subplot(3,1,3);
plot(t_nl(1:end-1), rad2deg(angles_sim(1,:)), 'g', 'LineWidth', 1.5); hold on;
plot(t_nl(1:end-1), rad2deg(angles_sim(2,:)), 'r', 'LineWidth', 1.5);
plot(t_nl(1:end-1), rad2deg(angles_sim(3,:)), 'k--', 'LineWidth', 1.5); % Yaw a zero
grid on;
title('Modelo Não Linear - Atitude');
xlabel('Tempo (s)');
ylabel('Ângulo (graus)');
legend('\phi (Roll)', '\theta (Pitch)', '\psi (Yaw)');

%% COMPARAÇÃO DIRETA DAS DUAS AFINAÇÕES LQR (Q_vel = 1 vs Q_vel = 2)

% 1. Primeira Afinação (Q antigo com peso 1 na velocidade)
Q1 = diag([10, 10, 10, 1, 1, 1]);
K1 = lqr(A, B, Q1, R);
sys_cl1 = ss(A - B*K1, zeros(6,3), eye(6), zeros(6,3));
[x_sim1, ~] = initial(sys_cl1, x0, t);
ua_sim1 = -(x_sim1 * K1');

% 2. Segunda Afinação (Q novo com peso 2 na velocidade)
Q2 = diag([10, 10, 10, 2, 2, 2]);
K2 = lqr(A, B, Q2, R);
sys_cl2 = ss(A - B*K2, zeros(6,3), eye(6), zeros(6,3));
[x_sim2, ~] = initial(sys_cl2, x0, t);
ua_sim2 = -(x_sim2 * K2');

% 3. Dashboard de Comparação (Apenas Eixo X para análise)
figure('Name', 'Comparação de Afinação LQR (Eixo X)', 'NumberTitle', 'off');

% Posição
subplot(3,1,1);
plot(t, x_sim1(:,1), 'r--', 'LineWidth', 1.5); hold on;
plot(t, x_sim2(:,1), 'b-', 'LineWidth', 1.5);
grid on; 
title('Comparação de Afinação - Evolução da Posição (p_x)');
ylabel('Posição (m)');
legend('Q_{vel} = 1 (Antigo)', 'Q_{vel} = 2 (Novo)', 'Location', 'best');

% Velocidade
subplot(3,1,2);
plot(t, x_sim1(:,4), 'r--', 'LineWidth', 1.5); hold on;
plot(t, x_sim2(:,4), 'b-', 'LineWidth', 1.5);
grid on; 
title('Comparação de Afinação - Evolução da Velocidade (v_x)');
ylabel('Velocidade (m/s)');
legend('Q_{vel} = 1', 'Q_{vel} = 2');

% Esforço de Controlo
subplot(3,1,3);
plot(t, ua_sim1(:,1), 'r--', 'LineWidth', 1.5); hold on;
plot(t, ua_sim2(:,1), 'b-', 'LineWidth', 1.5);
grid on; 
title('Comparação de Afinação - Esforço de Controlo (u_{ax})');
xlabel('Tempo (s)');
ylabel('Aceleração (m/s^2)');
legend('Q_{vel} = 1', 'Q_{vel} = 2');


%% SIMULAÇÃO DA TRAJETÓRIA COM ERROS (1.6)
% novo vetor de tempo e novas variáveis
t_traj = 0:0.01:params.t;         
N = length(t_traj);
% Parâmetros da trajetória (Hélice 3D)
f = 0.1;                         % Frequência de rotação da trajetória (Hz)
w = 2*pi*f;                      % Velocidade angular (rad/s)
R_helix = 1.0;                   % Raio da hélice (m)
v_z = 0.15;                      % Velocidade vertical de subida (m/s)

% Inicialização dos vetores de referência desejados
p_d = zeros(3, N);
v_d = zeros(3, N);
a_d = zeros(3, N);
for k = 1:N
    tk = t_traj(k);
    % Posição desejada
    p_d(:, k) = [R_helix*cos(w*tk); R_helix*sin(w*tk); v_z*tk];
    
    % Velocidade desejada (Primeira derivada da posição)
    v_d(:, k) = [-R_helix*w*sin(w*tk); R_helix*w*cos(w*tk); v_z];
    
    % Aceleração desejada (Segunda derivada da posição)
    a_d(:, k) = [-R_helix*w^2*cos(w*tk); -R_helix*w^2*sin(w*tk); 0];
end

% Inicialização do vetor de estados reais do drone na simulação da trajetória
x_sim_traj = zeros(6, N);
% Condição inicial. O drone começa fora da trajetória.
x_sim_traj(:, 1) = [1; 1; 1; 0; 0; 0]; 
dt = 0.01; % Passo de integração temporal
for k = 1:(N-1)
    x_k = x_sim_traj(:, k);
    
    % Referências no instante k
    xd_k = [p_d(:, k); v_d(:, k)];
    ad_k = a_d(:, k);
    vd_k = v_d(:, k);
    
    % Erro de Estado (Onde estou vs Onde devia estar)
    x_error = x_k - xd_k;
    
    % Lei de controlo 
    u_a = -K * x_error + ad_k + (1/params.m) * params.D * vd_k;
    
    % Dinâmica do sistema em malha fechada
    x_dot = A * x_k + B * u_a;
    
    % Integração de Euler para o próximo instante
    x_sim_traj(:, k+1) = x_k + x_dot * dt;
end


%% SIMULAÇÃO E GRÁFICOS DO MODELO NÃO-LINEAR (1.6)

% Inicialização para o modelo não-linear
x_sim_nl = zeros(6, N);
x_sim_nl(:, 1) = [1; 1; 1; 0; 0; 0]; 
angles_sim_nl = zeros(3, N-1); % Guardar a atitude

for k = 1:(N-1)
    x_k_nl = x_sim_nl(:, k);
    v_k_nl = x_k_nl(4:6);
    
    xd_k = [p_d(:, k); v_d(:, k)];
    ad_k = a_d(:, k);
    vd_k = v_d(:, k);
    
    % Lei de Controlo (Feedforward)
    x_error_nl = x_k_nl - xd_k;
    u_a_nl = -K * x_error_nl + ad_k + (1/params.m) * params.D * vd_k;
    
    % Inversão para comandos físicos com saturações
    T_m_raw = u_a_nl(3) + params.g; 
    T_m = max(min(T_m_raw, 2*params.g), 0.1); 
    
    theta_raw = u_a_nl(1) / T_m;
    phi_raw = -u_a_nl(2) / T_m;
    
    theta = max(min(theta_raw, 0.52), -0.52); 
    phi = max(min(phi_raw, 0.52), -0.52);
    psi = 0;
    
    angles_sim_nl(:, k) = [phi; theta; psi];
    
    % Matriz de Rotação Não-Linear
    c_phi = cos(phi); s_phi = sin(phi);
    c_th  = cos(theta); s_th  = sin(theta);
    c_psi = cos(psi); s_psi = sin(psi);
    
    R_mat = [c_psi*c_th,  c_psi*s_th*s_phi - s_psi*c_phi,  c_psi*s_th*c_phi + s_psi*s_phi;
             s_psi*c_th,  s_psi*s_th*s_phi + c_psi*c_phi,  s_psi*s_th*c_phi - c_psi*s_phi;
            -s_th,        c_th*s_phi,                      c_th*c_phi];
            
    % Dinâmica Real
    p_dot_nl = v_k_nl;
    drag_term = (1/params.m) * R_mat * params.D * R_mat' * v_k_nl;
    v_dot_nl = [0; 0; -params.g] + T_m * R_mat * [0; 0; 1] - drag_term;
    
    x_sim_nl(:, k+1) = x_k_nl + [p_dot_nl; v_dot_nl] * dt;
end

%% GRÁFICOS DA TRAJETÓRIA (1.6)

% FIGURA 1: MODELO LINEAR

figure('Name', 'Simulação LQR 1.6 - Seguimento de Trajetória (Linear)', 'NumberTitle', 'off');

% Gráfico 3D da trajetória
subplot(2,2,[1,3]);
plot3(p_d(1,:), p_d(2,:), p_d(3,:), 'r--', 'LineWidth', 2); hold on;
plot3(x_sim_traj(1,:), x_sim_traj(2,:), x_sim_traj(3,:), 'b-', 'LineWidth', 1.5);
grid on; axis equal;
title('Trajetória 3D do Drone');
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
legend('Trajetória Desejada', 'Trajetória Real (LQR + Feedfoward)');

% Gráfico do movimento do Drone no eixo X
subplot(2,2,2);
plot(t_traj, p_d(1,:), 'r--', 'LineWidth', 1.5); hold on;
plot(t_traj, x_sim_traj(1,:), 'b-', 'LineWidth', 1.2);
grid on; 
title('Drone no Eixo X');
xlabel('Tempo (s)'); ylabel('X (m)');
legend('Referência', 'Real');

% Gráfico do Erro de Posição 
subplot(2,2,4);
err_pos = sqrt((x_sim_traj(1,:) - p_d(1,:)).^2 + (x_sim_traj(2,:) - p_d(2,:)).^2 + (x_sim_traj(3,:) - p_d(3,:)).^2);
plot(t_traj, err_pos, 'k-', 'LineWidth', 1.5);
grid on;
title('Erro de Posição Absoluto');
xlabel('Tempo (s)'); ylabel('Erro (m)');


% FIGURA 2: MODELO NÃO-LINEAR E COMPARAÇÃO

figure('Name', 'Simulação LQR 1.6 - Análise e Comparação', 'NumberTitle', 'off');

% 1. Sobreposição 3D 
subplot(3,2,[1,3,5]);
plot3(p_d(1,:), p_d(2,:), p_d(3,:), 'k--', 'LineWidth', 2); hold on;
plot3(x_sim_traj(1,:), x_sim_traj(2,:), x_sim_traj(3,:), 'b-', 'LineWidth', 1.5);
plot3(x_sim_nl(1,:), x_sim_nl(2,:), x_sim_nl(3,:), 'r-', 'LineWidth', 1.5);
grid on; axis equal; view(3);
title('Comparação 3D (Linear vs Não-Linear)');
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
legend('Referência', 'Modelo Linear', 'Modelo Não-Linear', 'Location', 'best');

% 2. Erro de Posição
subplot(3,2,2);
err_pos_lin = sqrt((x_sim_traj(1,:) - p_d(1,:)).^2 + (x_sim_traj(2,:) - p_d(2,:)).^2 + (x_sim_traj(3,:) - p_d(3,:)).^2);
err_pos_nl  = sqrt((x_sim_nl(1,:) - p_d(1,:)).^2 + (x_sim_nl(2,:) - p_d(2,:)).^2 + (x_sim_nl(3,:) - p_d(3,:)).^2);
plot(t_traj, err_pos_lin, 'b-', 'LineWidth', 1.5); hold on;
plot(t_traj, err_pos_nl, 'r-', 'LineWidth', 1.5);
grid on;
title('Erro de Posição Absoluto');
xlabel('Tempo (s)'); ylabel('||e_p|| (m)');
legend('Linear', 'Não-Linear');

% 3. Erro de Velocidade
subplot(3,2,4);
err_vel_lin = sqrt((x_sim_traj(4,:) - v_d(1,:)).^2 + (x_sim_traj(5,:) - v_d(2,:)).^2 + (x_sim_traj(6,:) - v_d(3,:)).^2);
err_vel_nl  = sqrt((x_sim_nl(4,:) - v_d(1,:)).^2 + (x_sim_nl(5,:) - v_d(2,:)).^2 + (x_sim_nl(6,:) - v_d(3,:)).^2);
plot(t_traj, err_vel_lin, 'b-', 'LineWidth', 1.5); hold on;
plot(t_traj, err_vel_nl, 'r-', 'LineWidth', 1.5);
grid on;
title('Erro de Velocidade Absoluto');
xlabel('Tempo (s)'); ylabel('||e_v|| (m/s)');
legend('Linear', 'Não-Linear');

% 4. Atitude do Drone 
subplot(3,2,6);
plot(t_traj(1:end-1), rad2deg(angles_sim_nl(1,:)), 'g', 'LineWidth', 1.5); hold on;
plot(t_traj(1:end-1), rad2deg(angles_sim_nl(2,:)), 'r', 'LineWidth', 1.5);
plot(t_traj(1:end-1), rad2deg(angles_sim_nl(3,:)), 'k--', 'LineWidth', 1.5);
grid on;
title('Atitude do Drone (Não-Linear)');
xlabel('Tempo (s)'); ylabel('Ângulo (graus)');
legend('\phi (Roll)', '\theta (Pitch)', '\psi (Yaw)');



%% SIMULAÇÃO DO CONTROLADOR NÃO LINEAR DE LYAPUNOV E COMPARAÇÃO (2.2)

% Inicialização das variáveis
x_sim_lyap = zeros(6, N);
x_sim_lyap(:, 1) = [1; 1; 1; 0; 0; 0]; % Mesma condição inicial

% Definição dos Ganhos do Controlador de Lyapunov
Kp_lyap = diag([16, 16, 16]);  
Kd_lyap = diag([8, 8, 8]);  

% Variáveis para guardar os comandos físicos do Lyapunov
angles_sim_lyap = zeros(3, N-1); 

for k = 1:(N-1)
    x_k = x_sim_lyap(:, k);
    p_k = x_k(1:3); 
    v_k = x_k(4:6); 
    
    % Referências no instante k
    p_d_k = p_d(:, k);
    v_d_k = v_d(:, k);
    a_d_k = a_d(:, k);
    
    % 1. Erros de Estado
    e_p = p_k - p_d_k;
    e_v = v_k - v_d_k;
    
    % 2. Lei de Controlo Lyapunov
    u_a_lyap = a_d_k + (1/params.m) * params.D * v_k - Kp_lyap * e_p - Kd_lyap * e_v;
    
    % 3. INVERSÃO PARA COMANDOS FÍSICOS REAIS (Com Saturações)
    T_m_raw = u_a_lyap(3) + params.g; 
    T_m = max(min(T_m_raw, 2*params.g), 0.1); % Saturação de Thrust
    
    theta_raw = u_a_lyap(1) / T_m;
    phi_raw = -u_a_lyap(2) / T_m;
    
    theta = max(min(theta_raw, 0.52), -0.52); % Saturação de Ângulos (+/- 30 graus)
    phi = max(min(phi_raw, 0.52), -0.52);
    psi = 0;
    
    % Guardar para gráficos
    angles_sim_lyap(:,k) = [phi; theta; psi];
    
    % 4. MATRIZ DE ROTAÇÃO NÃO-LINEAR COMPLETA
    c_phi = cos(phi); s_phi = sin(phi);
    c_th  = cos(theta); s_th  = sin(theta);
    c_psi = cos(psi); s_psi = sin(psi);
    
    R_mat = [c_psi*c_th,  c_psi*s_th*s_phi - s_psi*c_phi,  c_psi*s_th*c_phi + s_psi*s_phi;
         s_psi*c_th,  s_psi*s_th*s_phi + c_psi*c_phi,  s_psi*s_th*c_phi - c_psi*s_phi;
        -s_th,        c_th*s_phi,                      c_th*c_phi];
        
    % 5. DINÂMICA NÃO-LINEAR VERDADEIRA
    p_dot = v_k;
    drag_term = (1/params.m) * R_mat * params.D * R_mat' * v_k; % Arrasto exato
    v_dot = [0; 0; -params.g] + T_m * R_mat * [0; 0; 1] - drag_term;
    
    % 6. Integração Numérica
    x_sim_lyap(:, k+1) = x_k + [p_dot; v_dot] * dt;
end

%% GRÁFICOS DE COMPARAÇÃO (2.2): LQR (Não-Linear) vs Lyapunov (Não-Linear)

figure('Name', 'Comparação Alínea 2.2 - LQR vs Lyapunov', 'NumberTitle', 'off');

% Lado Esquerdo: Trajetória 3D
subplot(3, 2, [1, 3, 5]);
plot3(p_d(1,:), p_d(2,:), p_d(3,:), 'k--', 'LineWidth', 2); hold on;
plot3(x_sim_nl(1,:), x_sim_nl(2,:), x_sim_nl(3,:), 'b-', 'LineWidth', 1.5);
plot3(x_sim_lyap(1,:), x_sim_lyap(2,:), x_sim_lyap(3,:), 'r-', 'LineWidth', 1.5);
grid on; axis equal;
title('Comparação de Trajetória 3D (Física Real)');
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
legend('Desejada', 'LQR', 'Lyapunov', 'Location', 'best');
view(3);

% Calcular normas de erro antes de plotar
erro_pos_lqr  = sqrt(sum((x_sim_nl(1:3,:) - p_d).^2, 1));
erro_pos_lyap = sqrt(sum((x_sim_lyap(1:3,:) - p_d).^2, 1));
erro_vel_lqr  = sqrt(sum((x_sim_nl(4:6,:) - v_d).^2, 1));
erro_vel_lyap = sqrt(sum((x_sim_lyap(4:6,:) - v_d).^2, 1));

% Erro de Posição
subplot(3, 2, 2);
plot(t_traj, erro_pos_lqr, 'b-', 'LineWidth', 1.5); hold on;
plot(t_traj, erro_pos_lyap, 'r-', 'LineWidth', 1.5);
grid on;
title('Norma do Erro de Posição ||e_p||');
xlabel('Tempo (s)'); ylabel('Erro (m)');
legend('LQR', 'Lyapunov');

% Erro de Velocidade
subplot(3, 2, 4);
plot(t_traj, erro_vel_lqr, 'b-', 'LineWidth', 1.5); hold on;
plot(t_traj, erro_vel_lyap, 'r-', 'LineWidth', 1.5);
grid on;
title('Norma do Erro de Velocidade ||e_v||');
xlabel('Tempo (s)'); ylabel('Erro (m/s)');
legend('LQR', 'Lyapunov');

% Comandos de Atitude (Lyapunov)
subplot(3, 2, 6);
plot(t_traj(1:end-1), rad2deg(angles_sim_lyap(1,:)), 'g', 'LineWidth', 1.5); hold on;
plot(t_traj(1:end-1), rad2deg(angles_sim_lyap(2,:)), 'r', 'LineWidth', 1.5);
plot(t_traj(1:end-1), rad2deg(angles_sim_lyap(3,:)), 'k--', 'LineWidth', 1.5);
grid on;
title('Atitude do Controlador Lyapunov');
xlabel('Tempo (s)'); ylabel('Ângulo (graus)');
legend('\phi (Roll)', '\theta (Pitch)', '\psi (Yaw)');