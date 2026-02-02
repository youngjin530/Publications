clc
clear all
close all
%% parameters (참고용 simulink에 이미 저장)
simtime=40;
Jw=0.5*2;
m=584+85+70;
r=0.335;
lp=0.745;
Cf=22000;
Cr=26000;
I=497;
lf=1;
lr=1.1;
l=(lf+lr)/2;

for h=9:9
    h
    Mass=584+85;

    deg2rad=@(x) x/180*pi();
    filename=sprintf('data (%d).txt',h);
%     data=importdata(filename);
%     rawdata=str2double(data.textdata);
%     rawdata=data;
    rawdata=load(filename);
    rawtime=0;
    for k=2:length(rawdata)
        dt=rawdata(k)-rawdata(k-1);
        if(dt<-9000)
            dt=1;
        end
        rawtime(k)=rawtime(k-1)+dt;
    end
    
    % plot(rawdata(:,3));
    % figure
    % plot(rawdata(:,8)/1024*60*0.102);
    % figure
%     plot(rawdata(:,3),rawdata(:,8)/1024*60*0.102);
    TorqueConstant=2.73*4;
    torqueraw=rawdata(:,4:7)*TorqueConstant;

    speedraw=rawdata(:,8)/1024*30*0.102*1.2072072;%digital conversion
    SpeedAll=rawdata(:,8:11)/1024*30*0.102*1.2072072;
    Accel=(rawdata(:,12:14)./1000-5)*9.8;%digital conversion
    Gyro=(rawdata(:,15:17)./100-320)*0.8;  %digital conversion
%     Gyro(:,3)=Gyro(:,3)-mean(Gyro(1:10,3));
    Gyro_rad=Gyro*pi()/180;
    Gyro_rad(:,3)=Gyro_rad(:,3)-mean(Gyro_rad(1:10,3));
  %  SteeringAngle=(rawdata(:,2)-3000)*0.016*180/pi();
    for i=1:3
        if(i==3)
            Accel(:,i)=Accel(:,i)-mean(Accel(1:10,i))+9.8;
        else
            Accel(:,i)=Accel(:,i)-mean(Accel(1:25,i));
        end
    end
        toTorque=torqueraw;
        nlength=length(toTorque);
        Torque(1:length(toTorque),:)=toTorque;
        toSpeed=speedraw;
        Speed(1:length(toSpeed))=toSpeed;
        toTime=linspace(rawtime(1),rawtime(end),length(toSpeed))/100;
        toTime=toTime'- rawtime(1)/100;
        Time(1:length(toTime))=toTime;
        beta(1:length(toTime))=0;


%         for k=1:length(Time)
%             if(Time
%         end
    Accel_Encoder_Raw(1)=0;
    Accel_Encoder(1)=0;

    % for i=2:length(Time)
    %     Accel_Encoder_Raw(i)=(Speed(i)-Speed(i-1))/3.6/(Time(i)-Time(i-1));
    % end
    Speed_filtered(1)=speedraw(1)/3.6;
%  Speed_filtered(1)=1;
%      Speed_filtered_All(1)=1;
    Speed_filtered_All(1,1)=SpeedAll(1,1)/3.6;
    Speed_filtered_All(1,2)=SpeedAll(1,2)/3.6;
    Speed_filtered_All(1,3)=SpeedAll(1,3)/3.6;
    Speed_filtered_All(1,4)=SpeedAll(1,4)/3.6;
    x(1)=0;
    y(1)=0;
    Vy(1)=0;
    Vx(1)=0;
        Vy_accel(1)=0;
        Vx_accel(1)=0;
    Phi_Z(1)=0;    
    theta(1)=0;
    Voltage=rawdata(:,21);
    Current=rawdata(:,22);
    Power_Batt=Voltage.*Current;
    Power_Vehicle(1)=0;    
    Energy_Batt(1)=0;
    Energy_Vehicle(1)=0;
    TD(1)=0;
    for i=2:length(Time)    
%         [Speed_filtered(i), Accel_Encoder(i)]=DISkal(0.97*mean(SpeedAll(i,3:4))/3.6,i,length(Time),Time(i)-Time(i-1),0.97*mean(SpeedAll(1,3:4))/3.6);
%         [Speed_filtered_All(i,1), trash]=DISkal1(SpeedAll(i,1)/3.6,i,length(Time),Time(i)-Time(i-1),SpeedAll(1,1)/3.6);
%         [Speed_filtered_All(i,2), trash]=DISkal2(SpeedAll(i,2)/3.6,i,length(Time),Time(i)-Time(i-1),SpeedAll(1,2)/3.6);
%         [Speed_filtered_All(i,3), trash]=DISkal3(SpeedAll(i,3)/3.6,i,length(Time),Time(i)-Time(i-1),SpeedAll(1,3)/3.6);
%         [Speed_filtered_All(i,4), trash]=DISkal4(SpeedAll(i,4)/3.6,i,length(Time),Time(i)-Time(i-1),SpeedAll(1,4)/3.6);

        [Speed_filtered(i)]=DISkal(0.97*mean(SpeedAll(i,3:4))/3.6,i,length(Time),Time(i)-Time(i-1),0.97*mean(SpeedAll(1,3:4))/3.6);
        [Speed_filtered_All(i,1)]=DISkal1(SpeedAll(i,1)/3.6,i,length(Time),Time(i)-Time(i-1),SpeedAll(1,1)/3.6);
        [Speed_filtered_All(i,2)]=DISkal2(SpeedAll(i,2)/3.6,i,length(Time),Time(i)-Time(i-1),SpeedAll(1,2)/3.6);
        [Speed_filtered_All(i,3)]=DISkal3(SpeedAll(i,3)/3.6,i,length(Time),Time(i)-Time(i-1),SpeedAll(1,3)/3.6);
        [Speed_filtered_All(i,4)]=DISkal4(SpeedAll(i,4)/3.6,i,length(Time),Time(i)-Time(i-1),SpeedAll(1,4)/3.6);

        dt=Time(i)-Time(i-1);
        theta(i)=theta(i-1)+deg2rad(Gyro(i,3))*dt;
        x(i)=x(i-1)+Speed_filtered(i)*cos(theta(i))*dt;
        y(i)=y(i-1)+Speed_filtered(i)*sin(theta(i))*dt;
         [Vy_accel(i)]=DISkalay(Accel(i,2),i,length(Time),Time(i)-Time(i-1),Accel(1,2));
        [Vx_accel(i)]=DISkalax(Accel(i,1),i,length(Time),Time(i)-Time(i-1),Accel(1,1));
%          [Vy_accel(i),Accel(i,2)]=DISkalay(Accel(i,2),i,length(Time),Time(i)-Time(i-1));
%         [Vx_accel(i),Accel(i,1)]=DISkalax(Accel(i,1),i,length(Time),Time(i)-Time(i-1));
        [Phi_Z(i)]=DISkalgyro(Gyro_rad(i,3),i,length(Time),Time(i)-Time(i-1),Gyro_rad(1,3));
        TD(i)=TD(i-1)+Speed_filtered(i)*dt;
        Power_Vehicle(i)=Mass*Speed_filtered(i);
        Energy_Batt(i)=Energy_Batt(i-1)+Power_Batt(i)*dt;
        Energy_Vehicle(i)=0.5*Mass*Speed_filtered(i)^2;
          
%         Vx(i)=Vx(i-1)+(Time(i)-Time(i-1))*(Vy(i-1)*Phi_Z(i)+Accel(i,1));       
        Vy(i)=Vy(i-1)+(Time(i)-Time(i-1))*(-Speed_filtered(i)/1.81*Phi_Z(i)+Accel(i,2));

     end
%     betadot=zeros(1:length(Time));
%     betadot=atan(Vy_accel/Vx_accel);
%     beta=zeros(1:length(Time));
%     for 2:length(Time)
%        [betadot(i) beta(i)]=DISkal4(SpeedAll(i,4)/3.6,i,length(Time),Time(i)-Time(i-1),SpeedAll(1,4)/3.6);
%     end
    %% rearrange the time value
    Fs = 1000;                    % Sampling frequency
    tt = 0:1/Fs:max(toTime);
    
    %% steering angle calibration 
    for i=1:length(Time)
        % back lash point
        if rawdata(i,2)<=3015 && rawdata(i,2)>=2963
            steer_deg(i)=0;
        % 2deg calibration    
        elseif rawdata(i,2)<=3153 && rawdata(i,2)>3015
            steer_deg(i)=(rawdata(i,2)-3015)*0.0145;
        % 3deg calibration
        elseif rawdata(i,2)<=3222 && rawdata(i,2)>3153
            steer_deg(i)=2+(rawdata(i,2)-3153)*0.0145;
        % 5deg calibration
        elseif rawdata(i,2)<=3344 && rawdata(i,2)>3222
            steer_deg(i)=3+(rawdata(i,2)-3222)*0.0164;
        % 7deg calibration
        elseif rawdata(i,2)<=3460 && rawdata(i,2)>3344
            steer_deg(i)=5+(rawdata(i,2)-3344)*0.0172;
        else
            steer_deg(i)=(rawdata(i,2)-3000)*0.016;
        end
    end 
   %steer_deg=rawdata(:,2);
    newsteer=spline(toTime,steer_deg,tt);
    newspeed=spline(toTime,Speed_filtered,tt);

    %% Road Conditon 
    roaddata=load('road.txt');
    road_xx=roaddata(:,1);
    road_yy=roaddata(:,2);
%     newsteer=newsteer';
%     newspeed=newspeed';
   
%% Simulation parameter
sim_time = max(toTime);
sim_step = 10^(-3);
sim('stiffness_test.mdl');
ref_x_=ref_xx.signals.values;
ref_x=reshape(ref_x_,1,length(ref_x_));
ref_y_=ref_yy.signals.values;
ref_y=reshape(ref_y_,1,length(ref_y_));
mes_newspeed=measure_newspeed.signals.values;
ref_newspeed=reshape(mes_newspeed,1,length(mes_newspeed));
mes_newsteer=measure_newsteer.signals.values;
ref_newsteer=reshape(mes_newsteer,1,length(mes_newsteer));
t_sim=0:sim_step:simtime;
ref_newsteer=reshape(mes_newsteer,1,length(mes_newsteer));

    %% Transformation of axis to overlap the trajectories
    cnt=1;
    while 1
        if steer_deg(cnt)>2
            ref_cnt=cnt;
            break;
        end
        cnt=cnt+1;
    end
    %road의 기울어진정도
    cos_road=x(ref_cnt)/sqrt(y(ref_cnt)^2+x(ref_cnt)^2);
    sin_road=y(ref_cnt)/sqrt(y(ref_cnt)^2+x(ref_cnt)^2);
    road_x=cos_road*road_xx-sin_road*road_yy+x(ref_cnt);
    road_y=sin_road*road_xx+cos_road*road_yy+y(ref_cnt);
    %simulink의 기울기조정
cnt2=1;
    while 1
        if newsteer(cnt2)>2
            ref_cnt2=cnt2;
            break;
        end
        cnt2=cnt2+1;
    end
    cos_sim=ref_x(ref_cnt2)/sqrt(ref_y(ref_cnt2)^2+ref_x(ref_cnt2)^2);
    sin_sim=ref_y(ref_cnt2)/sqrt(ref_y(ref_cnt2)^2+ref_x(ref_cnt2)^2);
%     ref_xx=ref_x-ref_x(ref_cnt2);
%     ref_yy=ref_y-ref_y(ref_cnt2);
    ref_xx=cos_sim*ref_x+sin_sim*ref_y;
    ref_yy=-sin_sim*ref_x+cos_sim*ref_y;
    sim_x=cos_road*ref_xx-sin_road*ref_yy;
    sim_y=sin_road*ref_xx+cos_road*ref_yy;
%     sim_x=sim_x+x(ref_cnt);
%     sim_y=sim_y+y(ref_cnt);
%% Filter Algorithm (low pass filter)
speed_lpf_temp=zeros(1,length(Time)+1);
speed_lpf=zeros(1,length(Time));
for i=1:length(Time)    
speed_lpf_temp(i+1)=0.5*speed_lpf_temp(i)+0.5*Speed(i);
speed_lpf(i)=speed_lpf_temp(i+1);
end
%% Figure     
    figuretoshow=[1,31, 2000, 1600];
    figure(1)
    subplot(2,1,1,'Fontsize',13)
    plot(Time,Torque(:,3),Time,Torque(:,4))
    xlabel('TIME[sec]')
    ylabel('Torque[Nm]')    
    v=[min(Time),max(Time),0,270];
    axis(v)
    grid on
    subplot(2,1,2,'Fontsize',13)
    plot(Time,Speed_filtered*3.6,'r-.',Time,speed_lpf,'k-')
    xlabel('TIME[sec]')
    ylabel('Speed[km/h]')
    if(min(Speed)~=max(Speed))
        v=[min(Time),max(Time),min(Speed)*1.1,max(Speed)*1.1];
        axis(v)
    end
    grid on
    %     set(gca,'xlim',[-1 11],'ylim',[-2 2])
    set(figure(1),'Position',figuretoshow)
    savingfilename=sprintf('data_%d_0_Torque_Speed.tif',h);
    saveas(gcf,savingfilename)
% 
%     figure(2)
%     hold on
%     for i=1:3
%         subplot(3,1,i,'Fontsize',13)
%         plot(Time,Accel(:,i))
%         xlabel('Time (sec)')
%         ylabel('Acceleration (m/s^2)')    
%         if(i==1)
%             legend('x')
%         elseif(i==2)
%             legend('y')
%         else
%             legend('z')
%         end
%         if(i==3)
%             v=[min(Time),max(Time),5,15];
%         else
%             v=[min(Time),max(Time),-5,5];
%         end
%         axis(v)
%         grid on
%     end
%     set(figure(2),'Position',figuretoshow)
%     savingfilename=sprintf('data_%d_1_Acceleration.tif',h);
%     saveas(gcf,savingfilename)
%     
%     
%     figure(3)
%     hold on
%     for i=1:3
%         subplot(3,1,i,'Fontsize',13)
%         plot(Time,Gyro(:,i))
%         xlabel('Time (sec)')
%         ylabel('Angular Velocity (deg/s)')    
%             v=[min(Time),max(Time),-1.1*max([abs(min(min(Gyro))),1.1*max(max(Gyro))]),max([abs(min(min(Gyro))),max(max(Gyro))])];
%         if(i==1)
%             legend('x')
%         elseif(i==2)
%             legend('y')
%         else
%             legend('z')
%         end
%         axis(v)
%         grid on
%     end
%     set(figure(3),'Position',figuretoshow)
%     savingfilename=sprintf('data_%d_2_Angular Velocity.tif',h);
%     saveas(gcf,savingfilename)
% %         set(gca,'xlim',[-1 11],'ylim',[-2 2])
% %         savingfilename=sprintf('data.tif');
% %         saveas(gcf,savingfilename)
% 
% 
%     figure(4)
%     subplot(1,1,1,'Fontsize',13)
%     plot(Time,Accel_Encoder,Time,Accel(:,1),'r--');
%     xlabel('Time (sec)')
%     ylabel('Accleration (m/s^2)')  
%     v=[min(Time),max(Time),-1.1*max([abs(min(min(Accel))),1.1*max(max(Accel))]),max([abs(min(min(Accel))),max(max(Accel))])];
%     axis(v)
%     legend('Encoder','X Axis Accelerometer ')
%         grid on
%     set(figure(4),'Position',figuretoshow)
%     savingfilename=sprintf('data_%d_3_X axis Acceleration.tif',h);
%     saveas(gcf,savingfilename)
%     
% %     figure(5)
% %     subplot(1,1,1,'Fontsize',13)
% %     plot(Time,Accel_Encoder,Time,sqrt(Accel(:,1).^2+Accel(:,2).^2),'r--');
% %     xlabel('Time (sec)')
% %     ylabel('Accleration (m/s^2)')    
% %     legend('Encoder','X+Y Axis Accelerometer ')
% %      set(figure(5),'Position',figuretoshow)
% %     savingfilename=sprintf('data_%d_4_Acceleration(x,y).tif',h);
% %     saveas(gcf,savingfilename)
%     %     
% 
%     figure(5)
%     subplot(1,1,1,'Fontsize',13)
%     plot(Accel(:,1),Accel(:,2),'.');
%     xlabel('Longitudinal Accleration [m/s^2]')
%     ylabel('Lateral Accleration [m/s^2]')    
%         grid on
%     axis equal
% %     legend('Encoder','X+Y Axis Accelerometer ')
% %     axis([-3 3 -2 3])
%     set(figure(5),'Position',figuretoshow)
%     savingfilename=sprintf('data_%d_4_Acceleration(x,y).tif',h);
%     saveas(gcf,savingfilename)
%%%
    figure(5)
    subplot(1,1,1,'Fontsize',13)
    plot(Time,Accel(:,2),'r-.',Time,Vy_accel);
    xlabel('Time [sec]')
    ylabel('Lateral Accleration [m/s^2]')    
        grid on
%    axis equal
%     legend('Encoder','X+Y Axis Accelerometer ')
    axis([min(Time) max(Time) -1 3])
    set(figure(5),'Position',figuretoshow)
    savingfilename=sprintf('data_%d_4_Acceleration(x,y).tif',h);
    saveas(gcf,savingfilename)
    
% %     
    figure(6)
     subplot(1,1,1,'Fontsize',13)
    plot(x,y,'b.-');
     hold on
     plot(sim_x,sim_y,'k.-');
     hold on
     plot(road_x,road_y,'r.');
    xlabel('X [m]')
    ylabel('Y [m]')
        grid on
    axis equal
%     axis([-15.5 15.5 -15.5 15.5]);
    set(figure(6),'Position',figuretoshow)
    savingfilename=sprintf('data_%d_5_Position.tif',h);
    saveas(gcf,savingfilename)

    figure(7)
    subplot(1,1,1,'Fontsize',13)
    plot(Time,Speed_filtered_All(:,1)*3.6,...
        Time,Speed_filtered_All(:,2)*3.6,'--',...
        Time,Speed_filtered_All(:,3)*3.6,'.-',...
        Time,Speed_filtered_All(:,4)*3.6,':')
        grid on
    ylabel('Speed[km/h]')
    if(min(Speed)~=max(Speed))
        v=[min(Time),max(Time),min(Speed)*1.1,max(Speed)*1.1];
        axis(v)
    end
    xlabel('TIME[sec]')
    ylabel('SPEED[km/h]')
    legend('V_F_r_o_n_t_L_e_f_t','V_F_r_o_n_t_R_i_g_h_t',...
        'V_R_e_a_r_L_e_f_t','V_R_e_a_r_R_i_g_h_t')
    set(figure(7),'Position',figuretoshow)
    savingfilename=sprintf('data_%d_6_Wheel Velocity.tif',h);
    saveas(gcf,savingfilename) 
%     
%         figure(8)
%     subplot(2,1,1,'Fontsize',13)
%     plot(Time,rawdata(:,21));
%     xlabel('Time (sec)') 
%     ylabel('Voltage_b_u_s (V)')
%     axis([0 max(Time) 0 185]);
%         grid on
%     subplot(2,1,2,'Fontsize',13)
%     plot(Time,rawdata(:,22));
%     xlabel('Time (sec)') 
%     ylabel('Current_b_u_s (A)')
%     axis([0 max(Time) -100 100]);
%         grid on
%     set(figure(8),'Position',figuretoshow)
%     savingfilename=sprintf('data_%d_7_Voltage_Current_BMS.tif',h);
%     saveas(gcf,savingfilename) 
% %    
        figure(9)
    subplot(2,1,1,'Fontsize',16)
    plot(Time,steer_deg);
    xlabel('Time (sec)') 
    ylabel('Wheel Steering Angle(deg)')
    axis([0 max(Time) -3 5]);
    grid on;
    subplot(2,1,2,'Fontsize',16)
    plot(Time,Gyro(:,3),'r-',Time,Phi_Z*180/pi(),'k-.');
    xlabel('Time (sec)') 
    ylabel('Yaw Rate (deg/s)')
    axis([0 max(Time) -5 12]);
    set(figure(9),'Position',figuretoshow)
    savingfilename=sprintf('data_%d_8_Steering Angle_Yaw rate.tif',h);
    saveas(gcf,savingfilename)         
%     
%     figure(10)
%     subplot(4,1,1,'Fontsize',9)
%     plot(Time,Power_Batt/1000);
%     xlabel('Time (sec)') 
%     ylabel('Power (kW)')
% %     legend('Battery','Vehicle')
%     grid on
% %     axis([0 max(Time) -40 40]);
%     subplot(4,1,2,'Fontsize',9)
%     plot(Time,Energy_Batt/3.6);
%     xlabel('Time (sec)') 
%     ylabel('Energy Consumption (kWh)')
%     grid on
% %     legend('Battery','Vehicle')
%     subplot(4,1,3,'Fontsize',9)
%     plot(Time,TD/1000);
%     xlabel('Time (sec)') 
%     ylabel('Travel distance (km)')
%     grid on
%     subplot(4,1,4,'Fontsize',9)
%     plot(Time,TD./Energy_Batt*3600);
%     xlabel('Time (sec)') 
%     ylabel('Travel distance per Wh (km/kWh)')
%     grid on    
% %     axis([0 max(Time) -40 40]);
%     set(figure(10),'Position',figuretoshow)
%     savingfilename=sprintf('data_%d_9_Power_Energy.tif',h);
%     saveas(gcf,savingfilename)         
%     
% %         subplot(2,1,2,'Fontsize',13)
% %     plot(Time,y,'.-');
% 
% %     figure(9)
% %     plot(Time,y,'.-');
% %     xlabel('Time [sec]')
% %     ylabel('Y [m]')
% %     figure(1)
% 
% %         figure(11)
% %     subplot(1,1,1,'Fontsize',13)
% %     plot(ref_x,ref_y,'r.-');
% %     xlabel('X [m]')
% %     ylabel('Y [m]')
% %         grid on
% % %     axis equal
% % %     axis([-15.5 15.5 -15.5 15.5]);
% %     set(figure(11),'Position',figuretoshow)
% %     savingfilename=sprintf('data_%d_10_Position.tif',h);
% %     saveas(gcf,savingfilename)
% %     
%        figure(12)
%     subplot(2,1,1,'Fontsize',16)
%     plot(Time,(rawdata(:,2)));
%     xlabel('Time (sec)') 
%     ylabel('Wheel Steering Angle(deg)')
%     axis([0 max(Time) 3000 3300]);
%     grid on
%     subplot(2,1,2,'Fontsize',16)
%     plot(tt,newsteer);
%     xlabel('Time (sec)') 
%     ylabel('Wheel Steering Angle(deg)')
%     axis([0 max(Time) -10 10]);
%     set(figure(12),'Position',figuretoshow)
%     savingfilename=sprintf('data_%d_11_Steering Angle_Yaw rate.tif',h);
%     saveas(gcf,savingfilename)        
% %     
% %           figure(13)
% %     subplot(2,1,1,'Fontsize',16)
% %     plot(tt,newsteer);
% %     xlabel('Time (sec)') 
% %     ylabel('Wheel Steering Angle(deg)')
% %     axis([0 max(Time) -10 10]);
% %     subplot(2,1,2,'Fontsize',16)
% %     plot(t_sim,ref_newsteer);
% %     xlabel('Time (sec)') 
% %     ylabel('Wheel Speed(m/s)')
% %     axis([0 max(Time) -10 10]);
% %     set(figure(13),'Position',figuretoshow)
% %     savingfilename=sprintf('data_%d_11_Steering Angle_Yaw rate.tif',h);
% %     saveas(gcf,savingfilename)    
% % %     
    
%    clear all
     close all

end
