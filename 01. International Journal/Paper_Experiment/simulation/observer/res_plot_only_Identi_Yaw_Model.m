t=time.signals.values;

e1=e1_save.signals.values;

r=r_r_hat.signals.values(:,1);

r_hat=r_r_hat.signals.values(:,2);

c0_hat=para_est.signals.values(:,1);
c1_hat=para_est.signals.values(:,2);
d0_hat=para_est.signals.values(:,3);
d1_hat=para_est.signals.values(:,4);

figure(1)
plot(t, r, t, r_hat,'r--')
xlabel('Time (sec)')
ylabel('Yaw rate (deg/sec)')
legend('Vehicle yaw rate','Identified yaw rate model output')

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
plot(t, e1)
xlabel('Time (sec)')
ylabel('e1 (deg)')



