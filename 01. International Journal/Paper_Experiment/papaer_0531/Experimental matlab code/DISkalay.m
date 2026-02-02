function [xx xxprime]=DISkalay(mes_theta,i,length,dt)
%
% 
persistent A H Q R
persistent x P 
persistent firstRun

if isempty(firstRun)
    firstRun=1;
%     dt=0.02;
    A=[1 dt; 0 1];
    H=[0 1];
    Q=[200 0; 0 100];
    R=10;
    x=[0 0]';
    P=10000*eye(2);
%     P(2,2)=0;
end
xp=A*x;
Pp=A*P*A'+Q;
K=Pp*H'*inv(H*Pp*H'+R);
x=xp+K*(mes_theta-H*xp);
% disp(x)
P=Pp-K*H*Pp;
xx=x(1);
xxprime=x(2);
if(i==length)
    clear firstRun;
end
end