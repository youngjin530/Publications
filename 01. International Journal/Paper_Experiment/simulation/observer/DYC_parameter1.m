clc;

%% Parameter Define
Jw=0.5*2;
M=300;
r=0.28;
Jn=Jw*M*r*r;
N=M*9.81;
delta=0.1;
lp=0.7;


tau_f=0.05;
V=36/3.6;
Kf=4.5;
Cf=50000;
Cr=80000;
m=400;
I=260;
lf=0.689;
lr=0.591;
l=(lf+lr)/2;
wc=5;
Kp=400000;
Ki=200000;

%transfer function
gf1=2*lf*Cf/I;
gf0=4*l*Cf*Cr/(m*I*V);
gm1=1/I;
gm0=2*(Cr+Cf)/(m*I*V);

a1=2*(Cr+Cf)/(m*V)+2*(lf*lf*Cr+lr*lr*Cf)/(I*V);
a2=4*l*l*Cf*Cr/(m*I*V*V)-2*(lf*Cf+lr*Cr)/I;


A=[-2*(Cf+Cr)/(m*V) -1-2*(lf*Cf-lr*Cr)/(m*V*2);-2*(lf*Cf-lr*Cr)/I -2*(lf*lf*Cf+lr*lr*Cr)/(I*V)];
B=[2*Cf/(m*V) 0 ; 2*lf*Cf/I 1/I];
C=[1 1];
D=[0 0];

%% Input data
delta=0.2;

%% plot
%% parameter setting

t=s_time.signals.values;
x1=x_wc.signals.values;
y1=y_wc.signals.values;
x2=x_woc.signals.values;
y2=y_woc.signals.values;
x3=x_ref.signals.values;
y3=y_ref.signals.values;
Nd=Md.signals.values;
Nz=Mz.signals.values;
yaw1=gamma.signals.values;
yaw2=gamma_woc.signals.values;
yaw3=gamma_ref.signals.values;


%% plotfunction 
figure(1)
plot(x1,y1,'r--', x2, y2, 'b-', x3,y3,'k-.');
xlabel('x (m)');
ylabel('y (mc)');
legend('YMO','no control', 'reference');

figure(2)
plot(t,yaw1,'r--', t, yaw2, 'b-', t,yaw3,'k-.');
xlabel('time (sec)');
ylabel('yaw rate (deg/sec)');
legend('YMO','no control', 'reference');

figure(3)
plot(t,Nz);
xlabel('time (sec)');
ylabel('motor torque moment (Nm)');

figure(4)
plot(t,-Nd);
xlabel('time (sec)');
ylabel('Disturbance torque moment (Nm)');





