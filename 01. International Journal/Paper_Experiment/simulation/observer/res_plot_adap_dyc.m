t=time.signals.values;

e1=e1_save.signals.values;

e_r=e_r_save.signals.values;

M=M_save.signals.values;

r_des=output.signals.values(:,1);
r=output.signals.values(:,2);
r_hat=output.signals.values(:,3);

c0_hat=para_est.signals.values(:,1);
c1_hat=para_est.signals.values(:,2);
d0_hat=para_est.signals.values(:,3);
d1_hat=para_est.signals.values(:,4);

figure(1)
plot(t, r_des,'r--', t, r_hat, t, r,'k-.')
xlabel('Time (sec)')
ylabel('Yaw rate (deg/sec)')
legend('Desired value','Identified yaw rate model output','Vehicle yaw rate')

figure(2)
subplot(4,1,1), plot(t,c0_hat)
ylabel('c_0 hat')
subplot(4,1,2), plot(t,c1_hat)
ylabel('c_1 hat')
subplot(4,1,3), plot(t,d0_hat)
ylabel('d_0 hat')
subplot(4,1,4), plot(t,d1_hat)
xlabel('Time (sec)')
ylabel('d_1 hat')

figure(3)
plot(t, M)
xlabel('Time (sec)')
ylabel('Direct yaw moment command (Nm)')
axis([0 15 -500 500])

figure(4)
plot(t, e1, t,e_r,'r--')
xlabel('Time (sec)')
ylabel('Errors')
legend('e_1, Estimation error (deg)','e_r, Tracking error (deg/sec)')