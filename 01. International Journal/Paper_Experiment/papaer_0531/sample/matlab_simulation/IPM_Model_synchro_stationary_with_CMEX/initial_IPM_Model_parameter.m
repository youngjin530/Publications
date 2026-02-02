clear;
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%   Motor Parameters  %%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

P=24;                 %poloe number
Rs=4;             %stator resistance [ohm]
Lc=0.000225; % 3/2*L_ss + L_ls
L2=0.000250/3; % (Lq - Ld)/3  ==> 3/2*L2
Lds=0.023;
Lqs=0.025; 
Vdc=220;        %DC link Voltage => 240V
Vsmax=Vdc/sqrt(3);
Ismax=500;                        %maximum stator current Ismax = 2 * Irate [A]
per_phase_magnetic_flux=0.1364;    %per phase magnetic flux [Wb]
phi=per_phase_magnetic_flux;
Max_Back_EMF= Vsmax - Rs*Ismax; %[V]
Viscous=0.01;       %Viscous B
Inertia=0.1;      %Inertia J [Kg*m^2]
%Vom_dual=Vom*sqrt(2)
%Vom=Vsmax_dual-Rs*Ismax %[V]
%w_infinit=-per_phase_magnetic_flux/Lds

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%             Estimator Parameter             %%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
g1=1200;
g2=2000;
Kp_estimator = 800;
Ki_estimator = 16000;
Lower_saturation_limit_estimator = -10000000;
Upper_saturation_limit_estimator = 10000000;

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%             Speeed Controller              %%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%Ts_Speed_Controller=0.01%0.00001    %0.0001%speed controller sampling time [sec]
Kp_Speed_Controller=12;    %for single0.1%speed dual 1 controller proportional gain     %test 0.2
Ki_Speed_Controller=8; %0.0002   %for single0.0002 dual 0.0002%speed controller integral gain            0.00005
Ka_Speed_Controller=0.0;
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%             Current Controller1              %%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
Kp_Current_Controller1=20.0;        %1.0695 %current controller proportional gain           %test
Ki_Current_Controller1=70.0;    %350 %current controller integral gain
Lower_saturation_limit_Current_Controller1=-1.5*Vsmax;    %Vdse_ref Lower saturation limit in Current Controller
Upper_saturation_limit_Current_Controller1=1.5*Vsmax;    %Vdse_ref Upper saturation limit in Current Controller

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%             Current Controller2              %%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
Kp_Current_Controller2=20.0;        %current controller proportional gain           %test
Ki_Current_Controller2=70.0;      %current controller integral gain
Lower_saturation_limit_Current_Controller2=-1.5*Vsmax;    %Vdse_ref Lower saturation limit in Current Controller
Upper_saturation_limit_Current_Controller2=1.5*Vsmax;      %Vdse_ref Upper saturation limit in Current Controller

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%        Simulation Parameters            %%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%

Speed_Command=1000;               %speed command [rpm]
Speed_Command_start_time=0.0;       %speed command start time [sec]
Initial_Load_Torque=0.0;               %initial load torque [Nm]
Load_Torque=0.0;                      %load torque TL [Nm]
Load_Torque_start_time=0.5;            %load torque start time [sec]
Limit_data_points_to_last=900000;      %output data limit points to last

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%                    W_base                  %%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
Vom=Vsmax -Rs*Ismax; %[V]
Ids_max = (per_phase_magnetic_flux - sqrt(per_phase_magnetic_flux^2 + 8*(Lqs -Lds)^2*Ismax^2)) / (4*(Lqs-Lds));
Iqs_max = sqrt(Ismax^2 - Ids_max^2);
a = (Lqs*Iqs_max)^2 + (Lds*Ids_max)^2 + per_phase_magnetic_flux^2 + 2*Lds*per_phase_magnetic_flux*Ids_max;
b = 2*(Lds-Lqs)*Rs*Ids_max*Iqs_max*0 + 2*Rs*per_phase_magnetic_flux*Iqs_max*0;
c = Rs^2*(Ids_max^2 + Iqs_max^2)*0 - Vom^2;
W_base = (-b+sqrt(b^2-4*a*c)) / (2*a);     %[rad/sec]
W_base_rpm =(2/P)*W_base* 60 / (2*pi);

%mex -v -g IPM_stationary_frame.c;
clc;