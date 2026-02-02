clc
clear all
close all

for h=1:2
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
    SteeringAngle=rawdata(:,2)*0.016;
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
        toTime=linspace(rawtime(1),rawtime(end),length(toSpeed))/10;
        toTime=toTime'- rawtime(1)/10;
        Time(1:length(toTime))=toTime;
%         for k=1:length(Time)
%             if(Time
%         end
    Accel_Encoder_Raw(1)=0;
    Accel_Encoder(1)=0;

    % for i=2:length(Time)
    %     Accel_Encoder_Raw(i)=(Speed(i)-Speed(i-1))/3.6/(Time(i)-Time(i-1));
    % end
    Speed_filtered(1)=0;
    Speed_filtered_All(1)=0;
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
    
        [Speed_filtered(i), Accel_Encoder(i)]=DISkal(max(SpeedAll(i,:))/3.6,i,length(Time),Time(i)-Time(i-1));
        [Speed_filtered_All(i,1), trash]=DISkal1(SpeedAll(i,1)/3.6,i,length(Time),Time(i)-Time(i-1));
        [Speed_filtered_All(i,2), trash]=DISkal2(SpeedAll(i,2)/3.6,i,length(Time),Time(i)-Time(i-1));
        [Speed_filtered_All(i,3), trash]=DISkal3(SpeedAll(i,3)/3.6,i,length(Time),Time(i)-Time(i-1));
        [Speed_filtered_All(i,4), trash]=DISkal4(SpeedAll(i,4)/3.6,i,length(Time),Time(i)-Time(i-1));
        dt=Time(i)-Time(i-1);
        theta(i)=theta(i-1)+deg2rad(Gyro(i,3))*dt;
        x(i)=x(i-1)+Speed_filtered(i)*cos(theta(i))*dt;
        y(i)=y(i-1)+Speed_filtered(i)*sin(theta(i))*dt;
         [Vy_accel(i),Accel(i,2)]=DISkalay(Accel(i,2),i,length(Time),Time(i)-Time(i-1));
        [Vx_accel(i),Accel(i,1)]=DISkalax(Accel(i,1),i,length(Time),Time(i)-Time(i-1));
         [Vy_accel(i),Accel(i,2)]=DISkalay(Accel(i,2),i,length(Time),Time(i)-Time(i-1));
        [Vx_accel(i),Accel(i,1)]=DISkalax(Accel(i,1),i,length(Time),Time(i)-Time(i-1));
        [Phi_Z(i),trash]=DISkalgyro(Gyro_rad(i,3),i,length(Time),Time(i)-Time(i-1));
        TD(i)=TD(i-1)+Speed_filtered(i)*dt;
        Power_Vehicle(i)=Mass*Speed_filtered(i);
        Energy_Batt(i)=Energy_Batt(i-1)+Power_Batt(i)*dt;
        Energy_Vehicle(i)=0.5*Mass*Speed_filtered(i)^2;
   
%         Vx(i)=Vx(i-1)+(Time(i)-Time(i-1))*(Vy(i-1)*Phi_Z(i)+Accel(i,1));       
        Vy(i)=Vy(i-1)+(Time(i)-Time(i-1))*(-Speed_filtered(i)/1.81*Phi_Z(i)+Accel(i,2));

    end
    figuretoshow=[1,31, 2000, 1600];
    figure(1)
    subplot(2,1,1,'Fontsize',13)
    plot(Time,Torque(:,1))
    xlabel('TIME[sec]')
    ylabel('Torque[Nm]')    
    v=[min(Time),max(Time),0,270];
    axis(v)
    grid on
    subplot(2,1,2,'Fontsize',13)
    plot(Time,Speed_filtered*3.6)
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

    figure(2)
    hold on
    for i=1:3
        subplot(3,1,i,'Fontsize',13)
        plot(Time,Accel(:,i))
        xlabel('Time (sec)')
        ylabel('Acceleration (m/s^2)')    
        if(i==1)
            legend('x')
        elseif(i==2)
            legend('y')
        else
            legend('z')
        end
        if(i==3)
            v=[min(Time),max(Time),5,15];
        else
            v=[min(Time),max(Time),-5,5];
        end
        axis(v)
        grid on
    end
    set(figure(2),'Position',figuretoshow)
    savingfilename=sprintf('data_%d_1_Acceleration.tif',h);
    saveas(gcf,savingfilename)
    
    
    figure(3)
    hold on
    for i=1:3
        subplot(3,1,i,'Fontsize',13)
        plot(Time,Gyro(:,i))
        xlabel('Time (sec)')
        ylabel('Angular Velocity (deg/s)')    
            v=[min(Time),max(Time),-1.1*max([abs(min(min(Gyro))),1.1*max(max(Gyro))]),max([abs(min(min(Gyro))),max(max(Gyro))])];
        if(i==1)
            legend('x')
        elseif(i==2)
            legend('y')
        else
            legend('z')
        end
        axis(v)
        grid on
    end
    set(figure(3),'Position',figuretoshow)
    savingfilename=sprintf('data_%d_2_Angular Velocity.tif',h);
    saveas(gcf,savingfilename)
%         set(gca,'xlim',[-1 11],'ylim',[-2 2])
%         savingfilename=sprintf('data.tif');
%         saveas(gcf,savingfilename)


    figure(4)
    subplot(1,1,1,'Fontsize',13)
    plot(Time,Accel_Encoder,Time,Accel(:,1),'r--');
    xlabel('Time (sec)')
    ylabel('Accleration (m/s^2)')  
    v=[min(Time),max(Time),-1.1*max([abs(min(min(Accel))),1.1*max(max(Accel))]),max([abs(min(min(Accel))),max(max(Accel))])];
    axis(v)
    legend('Encoder','X Axis Accelerometer ')
        grid on
    set(figure(4),'Position',figuretoshow)
    savingfilename=sprintf('data_%d_3_X axis Acceleration.tif',h);
    saveas(gcf,savingfilename)
    
%     figure(5)
%     subplot(1,1,1,'Fontsize',13)
%     plot(Time,Accel_Encoder,Time,sqrt(Accel(:,1).^2+Accel(:,2).^2),'r--');
%     xlabel('Time (sec)')
%     ylabel('Accleration (m/s^2)')    
%     legend('Encoder','X+Y Axis Accelerometer ')
%      set(figure(5),'Position',figuretoshow)
%     savingfilename=sprintf('data_%d_4_Acceleration(x,y).tif',h);
%     saveas(gcf,savingfilename)
    %     

    figure(5)
    subplot(1,1,1,'Fontsize',13)
    plot(Accel(:,1),Accel(:,2),'.');
    xlabel('Longitudinal Accleration [m/s^2]')
    ylabel('Lateral Accleration [m/s^2]')    
        grid on
    axis equal
%     legend('Encoder','X+Y Axis Accelerometer ')
%     axis([-3 3 -2 3])
    set(figure(5),'Position',figuretoshow)
    savingfilename=sprintf('data_%d_4_Acceleration(x,y).tif',h);
    saveas(gcf,savingfilename)
%     
    figure(6)
    subplot(1,1,1,'Fontsize',13)
    plot(x,y,'.-');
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
    
        figure(8)
    subplot(2,1,1,'Fontsize',16)
    plot(Time,rawdata(:,21));
    xlabel('Time (sec)') 
    ylabel('Voltage_b_u_s (V)')
    axis([0 max(Time) 0 185]);
        grid on
    subplot(2,1,2,'Fontsize',16)
    plot(Time,rawdata(:,22));
    xlabel('Time (sec)') 
    ylabel('Current_b_u_s (A)')
    axis([0 max(Time) -100 100]);
        grid on
    set(figure(8),'Position',figuretoshow)
    savingfilename=sprintf('data_%d_7_Voltage_Current_BMS.tif',h);
    saveas(gcf,savingfilename) 
    
        figure(9)
    subplot(2,1,1,'Fontsize',16)
    plot(Time,(rawdata(:,2)-3000)*0.016);
    xlabel('Time (sec)') 
    ylabel('Wheel Steering Angle(deg)')
    axis([0 max(Time) -40 40]);
    subplot(2,1,2,'Fontsize',16)
    plot(Time,Gyro(:,3));
    xlabel('Time (sec)') 
    ylabel('Yaw Rate (deg/s)')
    axis([0 max(Time) -40 40]);
    set(figure(9),'Position',figuretoshow)
    savingfilename=sprintf('data_%d_8_Steering Angle_Yaw rate.tif',h);
    saveas(gcf,savingfilename)         
    
    figure(10)
    subplot(4,1,1,'Fontsize',13)
    plot(Time,Power_Batt/1000);
    xlabel('Time (sec)') 
    ylabel('Power (kW)')
%     legend('Battery','Vehicle')
    grid on
%     axis([0 max(Time) -40 40]);
    subplot(4,1,2,'Fontsize',13)
    plot(Time,Energy_Batt/3.6);
    xlabel('Time (sec)') 
    ylabel('Energy Consumption (kWh)')
    grid on
%     legend('Battery','Vehicle')
    subplot(4,1,3,'Fontsize',13)
    plot(Time,TD/1000);
    xlabel('Time (sec)') 
    ylabel('Travel distance (km)')
    grid on
    subplot(4,1,4,'Fontsize',13)
    plot(Time,TD./Energy_Batt*3600);
    xlabel('Time (sec)') 
    ylabel('Travel distance per Wh (km/kWh)')
    grid on    
%     axis([0 max(Time) -40 40]);
    set(figure(10),'Position',figuretoshow)
    savingfilename=sprintf('data_%d_9_Power_Energy.tif',h);
    saveas(gcf,savingfilename)         
    
%         subplot(2,1,2,'Fontsize',13)
%     plot(Time,y,'.-');

%     figure(9)
%     plot(Time,y,'.-');
%     xlabel('Time [sec]')
%     ylabel('Y [m]')
%     figure(1)

    
     clear all
     close all

end
