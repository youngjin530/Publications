%% parameter setting

t=time.signals.values;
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
Fr1=Fr_wc.signals.values;
Fl1=Fl_wc.signals.values;
Fr2=Fr_woc.signals.values;
Fl2=Fl_woc.signals.values;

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

figure(5)
plot(t,Fr1,'r--', t, Fr2, 'b-',t,Fl1,'k--', t, Fl2, 'g-');
xlabel('time (sec)');
ylabel('Force at the right tire from the motor (N)');
legend('YMO right tire force','YMO left tire force','no control right tire force','no control left tire force');
