%% parameter setting

t=time.signals.values;
X1=x1.signals.values;
Y1=y1.signals.values;
X2=x2.signals.values;
Y2=y2.signals.values;
X=x2.signals.values;
Y=y2.signals.values;
d=delta.signals.values;
d1=delta1.signals.values;
v1=vel.signals.values;
v2=vel1.signals.values;
N=Nz.signals.values;
NN=Nd.signals.values;
curv=curva.signals.values;
curv_ref=curva_ref.signals.values;
betadot=beta_dot.signals.values;
%% plotfunction 
figure(1);
plot(X1,Y1,'r--', X2, Y2, 'b-');
xlabel('x (m)','fontsize',14);
ylabel('y (m)','fontsize',14);
legend('motor torque applied', 'Reference');
%axis([0 5 0 2]);
%legend('no control', 'Reference');
%legend('active steer applied', 'Reference');
%legend('without active steer law', 'Reference');

 %figure(2)
 %plot(X1,Y1,'r--');
 %xlabel('x (m)');
 %ylabel('y (m)');
 %legend('no control');

figure(2);
plot(t,d1,'r--', t,d, 'b-');
xlabel('time (sec)','fontsize',14);
ylabel('steering angle (degree)','fontsize',14);
legend('Active steering angle', 'Reference steering angle');
axis([0 20 0 5]);

figure(3);
plot(t,v1,'r--', t, v2, 'b-');
xlabel('time (sec)','fontsize',14);
ylabel('velocity (m/s)','fontsize',14);
%legend('motor torque applied', 'Reference');
%legend('steering angle applied', 'Reference');
legend('Actual Velocity', 'Reference Velocity');
axis([0 20 3 10])

figure(4);
plot(t,N,'r-');
xlabel('time (sec)','fontsize',14);
ylabel('Motor torque moment (Nm)','fontsize',14);
%legend('motor torque applied', 'Reference');
%egend('steering angle applied', 'Reference');
axis([0 20 0 120] )

figure(5);
plot(t,curv_ref,'r--', t,curv, 'b-');
xlabel('t (sec)','fontsize',14);
ylabel('k','fontsize',14);
%legend('motor torque applied', 'Reference');
%legend('active steer law applied', 'Reference');
%legend('controlled ', 'Reference');
legend('no control', 'Reference');
%legend('without active steer law', 'Reference');

figure(6);
plot(t,NN,'r-');
xlabel('time (sec)','fontsize',14);
ylabel('Disturbance torque moment (Nm)','fontsize',14);
%legend('motor torque applied', 'Reference');
%egend('steering angle applied', 'Reference');
axis([0 20 -70 20] )

%figure(6)
%plot(t,betadot,'r--');
%xlabel('t (sec)','fontsize',14);
%ylabel('betadot','fontsize',14);
%legend('motor torque applied', 'Reference');
%legend('steering angle applied', 'Reference');
%legend('betadot ', 'Reference');