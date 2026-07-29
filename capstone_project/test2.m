clc
clear
Tsb_initial=[1 0 0 0;0 1 0 0;0 0 1 0.0963;0 0 0 1];
Tb0=[1 0 0 0.1662;0 1 0 0;0 0 1 0.0026;0 0 0 1];
M=[1 0 0 0.033;0 1 0 0;0 0 1 0.6545;0 0 0 1];
Tse_initial=Tsb_initial*Tb0*M
Tsc_initial=[1 0 0 1;0 1 0 0;0 0 1 0.025;0 0 0 1];
Tsc_goal=[0 1 0 0;-1 0 0 -1;0 0 1 0.025;0 0 0 1];
Tceg=inv(Tsc_initial)*[0 0 1 1;0 1 0 0;-1 0 0 0.025;0 0 0 1];
Tcestand=inv(Tsc_initial)*[0 0 1 1;0 1 0 0;-1 0 0 0.225;0 0 0 1]

k=1;
[ T ] = TrajectoryGenerator(Tsb_initial*Tb0*M,Tse_initial,Tsc_initial,Tsc_goal,Tceg,Tcestand,k  );

