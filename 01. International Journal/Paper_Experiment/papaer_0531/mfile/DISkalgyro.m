function [xx]=DISkalgyro(mes_theta,i,length,dt,init)
%
% 
persistent A H Q R
persistent x P 
persistent firstRun

if isempty(firstRun)
    firstRun=1;
%     dt=0.02;
    A=1;
    H=1; 
    Q=15;
    R=150;
    x=init;
    P=1;
%     P(2,2)=0;
end
% A=[1 dt; 0 1];
xp=A*x;
Pp=A*P*A'+Q;
K=Pp*H'*inv(H*Pp*H'+R);
x=xp+K*(mes_theta-H*xp);
% disp(x)
P=Pp-K*H*Pp;
% xx=x(1);
% xxprime=x(2);
xx=x;
if(i==length)
    clear firstRun;
end
end


% persistent A H Q R
% persistent x P 
% persistent firstRun
% 
% if isempty(firstRun)
%     firstRun=1;
% %     dt=0.02;
%     A=[1 dt; 0 1];
%     H=[1 0];
%     Q=[5 0; 0 100];
%     R=150;
%     x=[0 0]';
%     P=1*eye(2);
% %     P(2,2)=0;
% end
% xp=A*x;
% Pp=A*P*A'+Q;
% K=Pp*H'*inv(H*Pp*H'+R);
% x=xp+K*(mes_theta-H*xp);
% % disp(x)
% P=Pp-K*H*Pp;
% xx=x(1);
% xxprime=x(2);
% if(i==length)
%     clear firstRun;
% end
% end