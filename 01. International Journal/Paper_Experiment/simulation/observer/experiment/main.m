%%%%%%%%%%%% Paper Experimental Code %%%%%%%%%%%%
%%%%%%%% The Direct Yaw-Moment Control to Follow the Neutral steering Path regardless of velocity %%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%   Reference law, Steering angle law, feedback k algorithm using PI %%%%%%%%%%%%%%%%%%%%%%%%
clear;
clc;

Cf=30000;
Cr=23000;
lf=1; %(m)
lr=1.1; %(m)
lp=0.75; %(m)
I=550; %(kg*m^2)
m=710; %(kg)
% initiailize u = 1, t = [0, t_max]
beta=0;
gamma=0;
vx=0;

t_max=5;
h= 0.01;  %step size 
num_sam = t_max/h; %number of sample
num_iter=0;
x = [beta,gamma]; %state equation variable
delta=3; %(deg)
vc=12; %(m/s)
t=0:h:t_max;


%% 0. sensing the data at each interrupt

% 1) sensing the steering angle 'steer'
for i=1:1:(num_sam+1)
    steer(i) = 3*3.141592/180;  %실제로 측정된 각도를 사용하는데 실제실험에서는 이를 고정하고 실험한다.
end

% 2) sensing the vehicle longitudinal speed 'vx'
for i=1:1:(num_sam+1)
    vx(i)=10+0.1*i;    %이것도 실제로 측정된 속도로 사용해야 한다.
    %vx(i)=15;
end

% 3) setting the vehicle Torque cmd (Tacc=Tr+Tl)
for i=1:1:(num_sam+1)
    Tacc(i)=60;
end

%% 1. Reference law 
%basic yaw rate state equation for bicycle model 

%  solving x using Runge Kutta 4th method for solving the beta and gamma
while(num_iter<999 )
     num_iter = num_iter + 1;
        for i=1:1:num_sam
        % the first step of Runge-Kutta 4th method
        dxdt1(1) = -2*(Cf+Cr)/(m*vc)*x(i,1)+(-1-2*(lf*Cf-lr*Cr)/(m*vc*vc))*x(i,2)+(2*Cf)/(m*vc)*steer(i);
        dxdt1(2) =  -2*(lf*Cf-lr*Cr)/I*x(i,1)-2*(lf*lf*Cf+lr*lr*Cr)/(I*vc)*x(i,2)+(2*lf*Cf)/(I)*steer(i);
        % the second step of Runge-Kutta 4th method
        temp = x(i,:) + 0.5*h*dxdt1;
        dxdt2(1) = -2*(Cf+Cr)/(m*vc)*temp(1)+(-1-2*(lf*Cf-lr*Cr)/(m*vc*vc))*temp(2)+(2*Cf)/(m*vc)*steer(i);
        dxdt2(2) =  -2*(lf*Cf-lr*Cr)/I*temp(1)-2*(lf*lf*Cf+lr*lr*Cr)/(I*vc)*temp(2)+(2*lf*Cf)/(I)*steer(i);
        % the third step of Runge-Kutta 4th method
        temp = x(i,:) + 0.5*h*dxdt2;
        dxdt3(1) = -2*(Cf+Cr)/(m*vc)*temp(1)+(-1-2*(lf*Cf-lr*Cr)/(m*vc*vc))*temp(2)+(2*Cf)/(m*vc)*steer(i);
        dxdt3(2) =  -2*(lf*Cf-lr*Cr)/I*temp(1)-2*(lf*lf*Cf+lr*lr*Cr)/(I*vc)*temp(2)+(2*lf*Cf)/(I)*steer(i);
        % the fourth step of Runge-Kutta 4th method
        temp = x(i,:) + h*dxdt3;
        dxdt4(1) = -2*(Cf+Cr)/(m*vc)*temp(1)+(-1-2*(lf*Cf-lr*Cr)/(m*vc*vc))*temp(2)+(2*Cf)/(m*vc)*steer(i);
        dxdt4(2) =  -2*(lf*Cf-lr*Cr)/I*temp(1)-2*(lf*lf*Cf+lr*lr*Cr)/(I*vc)*temp(2)+(2*lf*Cf)/(I)*steer(i);
        % the result of Runge-Kutta 4th method
        x(i+1,:) = x(i,:) + h * (dxdt1 + 2.0 * dxdt2 + 2.0 * dxdt3 + dxdt4) / 6.0;
    end
end
    
% 4) solving k from the beta and gamma and sensed longitudinal speed.
for i=1:1:num_sam+1
% beta_dot+ gamma
betadot_gamma(i)=-2*(Cf+Cr)/(m*vc)*x(i,1)-2*(Cf*lf-Cr*lr)/(m*vc*vc)*x(i,2)+2*Cf*steer(i)/(m*vc);
% curvature parameter k
k(i)=betadot_gamma(i)/vx(i);

%reference curavature parameter k_refer
k_refer(i)=betadot_gamma(i)/vc;
end

%% 2. active steering law
active_steer=0;
%Solve the active steering at the same interrupt of sensing the steering angle
for i=1:num_sam+1
    active_steer(i)=(lf+lr+(m*lr*Cr-m*lf*Cf)/(2*Cf*Cr*(lf+lr)))*vx(i)*vx(i)*steer(i)/((lf+lr+(m*lr*Cr-m*lf*Cf)/(2*Cf*Cr*(lf+lr)))*vc*vc);
end


%% 3. PI controller (DYC for neutral steer) 
% k_cmd=k(i) <- from reference law 
%parameters initialize
k_err = 0;
k_lpf = 0;
flag_DYC_control=1;
kp_k=2000;
ki_k=20000;
k_sum_lmt=100;
Interrupt_Tsmp=1/30; %30Hz
k_sum_val=0;

% Sensing the k by using the IMU sensor 
for i=1:1:(num_sam+1)
    Aymeas(i)=betadot_gamma(i)*vx(i); %원래는 IMU센서에서 얻은 y축방향가속도를 vx(i)^2으로 나누어야 한다. 이것은 그냥 내가 이론적으로 설정한 값
    k_sensored(i)=Aymeas(i)/(vx(i)*vx(i));
    k_lpf(i)=k_sensored(i);
    %c코드에선 lpf써주는것도 한번생각해봄직
    %k_lpf = 0.5*k_lpf+0.5*k_sensored;
 end


%PI controller algorithm
if(flag_DYC_control) 
    for i=1:1:num_sam+1
        k_err(i) = k_refer(i) - k_lpf(i);
        k_sum_val(i)=(k_err(i)*ki_k)*Interrupt_Tsmp;
	
    	if(k_sum_val(i) > k_sum_lmt)			
            k_sum_val(i) = k_sum_lmt;
        end
        if(k_sum_val(i) <= -k_sum_lmt)	
            k_sum_val(i)= -k_sum_lmt;
        end
    Mz(i) = kp_k*k_err(i) + k_sum_val(i);
    Tr(i)=(Mz(i)/lp+Tacc(i))/2;        %오른쪽바퀴에 가하는 토크량
    Tl(i)=(-Mz(i)/lp+Tacc(i))/2;        %왼쪽바퀴에 가하는 토크량
    end
end
	

%% 4. plotting part

figure(1);
plot(t,x(:,1),t,x(:,2));
legend('beta', 'gamma');
figure(2);
plot(t,k);
legend('curvature parameter k');
figure(3) 
plot(t,steer*180/3.141592,t,active_steer*180/3.141592);
legend('reference steering angle', 'active steering angle');
figure(4)
plot(t,Tr,t,Tl);
%ylim([10,20]);
legend('Right wheel torque', 'Left wheel torque');
    