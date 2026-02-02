clc;
clear all;
x1=0;
y1=0;
x2=0;
y2=0;
Vs=360/sqrt(3);
Is=250*sqrt(2);
Ld=0.0003;
Lq=0.0006;
we=3000;
psi_m=0.093;
V=Vs/we;

N=1000;                         	  %개수
theta=linspace(0,2*pi,N);       %원(라디안)
x1=V*cos(theta);       
y1=V*sin(theta);      

x2=0:05.001:0.01;
y2=Lq*sqrt(1-((x2.-psi_m)/(Is*Ld))^2);

plot(x2,y2);hold on;
plot(x2,-y2);

hold on;
plot(x1,y1);                      

 axis equal;                         %좌표축.
