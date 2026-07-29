clc
clear
Tsb_initial=[1 0 0 0;0 1 0 0;0 0 1 0.0963;0 0 0 1];
Tb0=[1 0 0 0.1662;0 1 0 0;0 0 1 0.0026;0 0 0 1];
M=[1 0 0 0.033;0 1 0 0;0 0 1 0.6545;0 0 0 1];
Tse_initial=Tsb_initial*Tb0*M;
Tsc_initial=[1 0 0 2;0 1 0 1;0 0 1 0.025;0 0 0 1];
Tsc_goal=[sqrt(2)/2 sqrt(2)/2 0 0;-sqrt(2)/2 sqrt(2)/2 0 -2;0 0 1 0.025;0 0 0 1];
Tceg=inv(Tsc_initial)*[0 0 1 2.01;0 1 0 1.01;-1 0 0 0.025;0 0 0 1];
Tcestand=inv(Tsc_initial)*[0 0 1 2.01 ;0 1 0 1.01;-1 0 0 0.225;0 0 0 1];

k=1;
[ T ] = TrajectoryGenerator(Tsb_initial,Tse_initial,Tsc_initial,Tsc_goal,Tceg,Tcestand,k  );
length(T)
Xinit=zeros(12,1);
Xinit(1:3)=0.2;
Xinit(1)=pi/6;
X=Xinit;
Tsim=zeros(1929,13);
Xd=zeros(4,4);
Xdn=zeros(4,4);
Xee=zeros(1929,6);
SUM=zeros(6,1);
for i=1:1929
          
          Tsim(i,1:12)=X;
          Tsim(i,13)=T(i,13);
          Xd(1,1:3)=T(i,1:3);
          Xd(2,1:3)=T(i,4:6);
          Xd(3,1:3)=T(i,7:9);
          Xd(4,1:4)=[0 0 0 1];
          Xd(1:3,4)=T(i,10:12);
          Xdn(1,1:3)=T(i+1,1:3);
          Xdn(2,1:3)=T(i+1,4:6);
          Xdn(3,1:3)=T(i+1,7:9);
          Xdn(4,1:4)=[0 0 0 1];
          Xdn(1:3,4)=T(i+1,10:12);
          Kp=100*eye(6);
          Ki=0.0001*eye(6);
          
          [ u,Xerr ] =FeedbackControl  (X(1:8,1),Xd,Xdn,Kp,Ki,0.01,SUM);
          SUM=SUM+Xerr;
          [ next_configuration ] = NextState( X,u,0.01,0.8);
          X=next_configuration;
          Xee(i,:)=Xerr;
end
t=1:1929;
plot(t,Xee)
disp('plot error')