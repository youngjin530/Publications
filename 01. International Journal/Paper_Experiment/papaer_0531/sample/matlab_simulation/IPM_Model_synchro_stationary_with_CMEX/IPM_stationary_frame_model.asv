function [sys,x0,str,ts] = IPM_stationary_frame_model(t,x,u,flag,Lc,L2,Rs,phi,P,Inertia,Viscous)
switch flag,
    case 0
        [sys,x0,str,ts] = mdlInitializeSizes(Lc,L2,Rs,phi,P,Inertia,Viscous);
    case 1
        sys = mdlDerivatives(t,x,u,Lc,L2,Rs,phi,P,Inertia,Viscous);
    case 3
        sys = mdlOutputs(t,x,u,Lc,L2,Rs,phi,P,Inertia,Viscous);
    case {2,4,9}
        sys = [];
    otherwise
        error(['Unhandled flag = ',num2str(flag)]);
end;

%**************************************************************************
%           Initialization
%**************************************************************************

function [sys,x0,str,ts] = mdlInitializeSizes(Lc,L2,Rs,phi,P,Inertia,Viscous);

% Call function simsized to creat the sizes structure.
sizes = simsizes;

% Load the sizes structure with the initialization information
sizes.NumContStates = 3;
sizes.NumDiscStates = 0;
sizes.NumOutputs = 4;
sizes.NumInputs = 4;
sizes.DirFeedthrough = 1;
sizes.NumSampleTimes = 1;

% Load the sys vector with the sizes information
sys = simsizes(sizes);
x0 = [0 0 0];
str = [];                       % Let always empty matrix
ts = [-1 0];

% End of mdlInitializeSizes.


%**************************************************************************
%           Function mdlUpdate performs the calculation
%**************************************************************************

function sys = mdlDerivatives(t,x,u,Lc,L2,Rs,phi,P,Inertia,Viscous);

% u(1)=vds, u(2)=vqs, u(3)=theta, u(4)=TL
% x(1)=ids, x(2)=iqs, x(3)=omega [eletrical frequency]

%sys(1)=( (Lc + 3/2*L2*cos(2*u(3)))*u(1) + 3/2*L2*sin(2*u(3))*u(2) ...
%    - ((Lc + 3/2*L2*cos(2*u(3)))*(Rs + 2*x(3)*3/2*L2*sin(2*u(3))) - 3/2*L2*sin(2*u(3))*2*x(3)*3/2*L2*cos(2*u(3)))*x(1)...
%    - (-(Lc + 3/2*L2*cos(2*u(3)))*2*x(3)*3/2*L2*cos(2*u(3)) + (Rs - 2*x(3)*3/2*L2*sin(2*u(3)))*3/2*L2*sin(2*u(3)))*x(2) ... 
%    -x(3)*phi*((Lc + 3/2*L2*cos(2*u(3)))*(-sin(u(3))) + 3/2*L2*sin(2*u(3))*(cos(u(3)))) ) / (Lc*Lc-9/4*L2*L2);
%sys(2)=( 3/2*L2*sin(2*u(3))*u(1) + (Lc - 3/2*L2*cos(2*u(3)))*u(2) ...
%    - ((Rs + 2*x(3)*3/2*L2*sin(2*u(3)))*3/2*L2*sin(2*u(3)) - (Lc - 3/2*L2*sin(2*u(3)))*2*x(3)*3/2*L2*cos(2*u(3)))*x(1) ...
%    - (-3/2*L2*sin(2*u(3))*2*x(3)*3/2*L2*cos(2*u(3)) + (Lc - 3/2*L2*sin(2*u(3)))*(Rs - 2*x(3)*3/2*L2*sin(2*u(3))))*x(2)...
%    - x(3)*phi*(3/2*L2*sin(2*u(3))*(-sin(u(3))) + (Lc - 3/2*L2*cos(2*u(3)))*(cos(u(3)))) ) / (Lc*Lc-9/4*L2*L2);
%sys(3)=(P/2.0)*( (3.0*P/4.0*(((Lc - 3/2*L2*cos(2*u(3)))*x(1) - 3/2*L2*sin(2*u(3))*x(2) + phi*cos(u(3))) * x(2) ...
%    - ((Lc + 3/2*L2*cos(2*u(3)))*x(2) - 3/2*L2*sin(2*u(3))*x(1) + phi*sin(u(3)))*x(1)) - u(4) -Viscous*x(3)*2/P) / Inertia ); 
c2=cos(2*u(3));
s2=sin(2*u(3));
a11=Lc-1.5*L2*c2;
a12=-1.5*L2*s2;
a22=Lc+1.5*L2*c2;
a21=-1.5*L2*s2;
deta=a11*a22-a12*a21;
ain11=a22/deta;
ain12=-a21/deta;
ain21=-a12/deta;
ain22=a11/deta;
ff1=-Rs*x(1)+x(3)*phi*sin(u(3))+3*L2*x(3)*(x(2)*c2-x(1)*s2)+u(1);
ff2=-Rs*x(2)-x(3)*phi*cos(u(3))+3*L2*x(3)*(x(2)*s2+x(1)*c2)+u(2);
lamd=Lc*x(1)-1.5*L2*(c2*x(1)+s2*x(2))+phi*cos(u(3));
lamq=Lc*x(2)-1.5*L2*(s2*x(1)-c2*x(2))+phi*sin(u(3));
Tor=3/4*P*(lamd*x(2)-lamq*x(1));
sys(1)=ain11*ff1+ain12*ff2;
sys(2)=ain21*ff1+ain22*ff2;
sys(3)=(P/2.0)*(Tor-u(4)-Viscous*x(3)*2/P)/Inertia ; 

% End of mdlUpdate.


%**************************************************************************
%           Function mdlOutputs
%**************************************************************************

function sys = mdlOutputs(t,x,u,Lc,L2,Rs,phi,P,Inertia,Viscous);

c2=cos(2*u(3));
s2=sin(2*u(3));
lamd=Lc*x(1)-1.5*L2*(c2*x(1)+s2*x(2))+phi*cos(u(3));
lamq=Lc*x(2)-1.5*L2*(s2*x(1)-c2*x(2))+phi*sin(u(3));
Tor=3/4*P*(lamd*x(2)-lamq*x(1));

sys(1) = x(1);
sys(2) = x(2);
sys(3) = x(3);
%sys(4) = 3.0*P/4.0*(((Lc - 3/2*L2*cos(2*u(3)))*x(1) - 3/2*L2*sin(2*u(3))*x(2) + phi*cos(u(3))) * x(2) ...
%    - ((Lc + 3/2*L2*cos(2*u(3)))*x(2) - 3/2*L2*sin(2*u(3))*x(1) + phi*sin(u(3)))*x(1));
sys(4)= Tor;
% End of mdlOutputs.


