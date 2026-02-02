clear all;clc;
close all;
%% IPMSM parameter

Power = 100e3;       % Rated Power [W]
wrm_max = 12000;   % max speed [rev/min]
w_max = wrm_max*2*pi/60; % [rad/s]

Is_max_rms = 20; %250Arms
Is_max = Is_max_rms*sqrt(2); %250Arms

% Machine parameters
P = 6;              % Pole number
pp = P/2;           % Pole pair
LamPM = 0.11;  % rotor flux
phi = LamPM; % rotor flux
J = 0.03;        % Inertia
B = 0.01;          % Damping coefficent

Rs = 0.316;       % stator resistance [Ohm]
Lds = 5.74/1000 ;   % d-axis inductance [H]
Lqs = 8.68/1000;    % q-axis inductance [H]

Vdc = 360;  % dc link voltage 
Vsmax = Vdc/sqrt(3); % LInear Region
% Limitation

Te_max = 280; % [N.m] Torque
Ids_max = (LamPM - sqrt(LamPM^2 + 8*(Lqs -Lds)^2*Is_max^2)) / (4*(Lqs-Lds));
Iqs_max = sqrt(Is_max^2 - Ids_max^2);
W_base = Vsmax/(sqrt((Lds*Ids_max + LamPM)^2 + (Lqs*Iqs_max)^2 ));
W_base_RPM = W_base*60/(2*pi);


%% Current controller
% Controller parameter
Lds_hat = Lds;
Lqs_hat = Lqs;
Rs_hat = Rs;
LamPM_hat = LamPM;
J_hat = J;
% Controller gain
wcc = 2*pi*5000;             % Bandwidth of controller [rad/sec]
Kpd = Lds_hat*wcc;          % d-axis P gain
Kid = Rs_hat*wcc;           % d-axis I gain
Kpq = Lqs_hat*wcc;          % q-axis P gain
Kiq = Rs_hat*wcc;           % q-axis I gain
Kpi =0.07;          %field weakeaning current p gain
Kii = 0.01;          %field weakeaning current p gain
%% Load Speed Controller
Load_speed = 25*pi;
wsc_load = 2*pi*3;
%Ksp_load = J*wsc_load;
%Ksi_load = 0.7*Ksp_load*wsc_load;
Ksp_load = 1.3;
Ksi_load = 0.7;
%% Simulation
% Load condition
RPM_time = 0.1;
RPM_ref = 1500;
TL_time = 0.8;
TL_ref = 0;

% Simulation parameter
sim_time = 4;
sim_step = 1e-4;
sim('IPMSM_MTPA_refer.mdl');
%% Plotting
figure;hold on;
plot(wrm_scope(:,1),wrm_scope(:,2),'r','LineWidth',3);
plot(wrm_scope(:,1),wrm_scope(:,3),'b-.','LineWidth',3);
hold off;
legend('wrm^*','wrm');
title('Speed control');
xlabel('time[s]');ylabel('Speed[r/min]');
grid on;
%axis([0 2 0 3300]);

figure;hold on;
plot(Te_scope(:,1),Te_scope(:,2),'r','LineWidth',3);
plot(Te_scope(:,1),Te_scope(:,3),'b-.','LineWidth',3);
hold off;
legend('Te','TL');
title('Torque control');
xlabel('time[s]');ylabel('Torque[N-m]');
grid on;

figure;hold on;
plot(id_scope(:,3),iq_scope(:,3),'b--','LineWidth',3);
legend('id,diq');
title('current contour');
xlabel('Id[A]');ylabel('Iq[A]');
grid on;

figure;hold on;
plot(id_scope(:,1),id_scope(:,2),'r','LineWidth',3);
plot(id_scope(:,1),id_scope(:,3),'b--','LineWidth',3);
plot(iq_scope(:,1),iq_scope(:,2),'g','LineWidth',3);
plot(iq_scope(:,1),iq_scope(:,3),'k--','LineWidth',3);
hold off;
legend('i_{ds}^{r*}','i_{ds}^r','i_{qs}^{r*}','i_{qs}^r');
title('Current control');
xlabel('time[s]');ylabel('Current[A]');
grid on;
%axis([0.08 0.2 -330 150]);
