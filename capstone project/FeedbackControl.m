function [ u,Xerr,SS ] =FeedbackControl  (X,Xd,Xdn,Kp,Ki,timestep,SUM)

   










Blist=[[0 ;0; 1;0;0.033;0],[0;-1;0;-0.5076;0;0],[0;-1;0;-0.3526;0;0],[0;-1;0;-0.2176;0;0],[0;0;1;0;0;0]];
M=[1 0 0 0.033;0 1 0 0;0 0 1 0.6546;0 0 0 1];
thetalist=X(4:8);
T0e=FKinBody(M, Blist, thetalist);
phi=X(1);
x=X(2);
y=X(3);

Tsb=[cos(phi) -sin(phi) 0 x;sin(phi) cos(phi) 0 y;0 0  1 0.0963;0 0 0 1];
Tb0=[1 0 0 0.1662;0 1 0 0;0 0 1 0.0026;0 0 0 1];
Tse=Tsb*Tb0*T0e;
Tsed=Xd;
Tsedn=Xdn;
Xerr=se3ToVec(MatrixLog6(inv(Tse)*Tsed));
Vd=1/0.01*se3ToVec(MatrixLog6(inv(Tsed)*Tsedn));

V=Adjoint(inv(Tse)*Tsed)*Vd+Kp*Xerr+Ki*SUM;
r=0.0475;
l=0.47/2;
w=0.15;
Jarm=JacobianBody(Blist, X(4:8,1));
H=pinv((1/r)*[-l-w 1 -1;l+w 1 1 ;l+w 1 -1;-l-w 1 1]);
F=[0 0 0 0 ;0 0 0 0 ;H(1,1:4);H(2,1:4);H(3,1:4);0 0 0 0];
Jb=Adjoint(inv(Tse)*Tsb)*F;
Je=[Jb Jarm];

SS=svd(Je);
FF=SS<0.1;
if sum(FF)>1
lamda=0.2;
else
lamda=0;
end
Je=Je'*inv(Je*Je'+lamda^2*eye(6));

u=Je*V;



end

