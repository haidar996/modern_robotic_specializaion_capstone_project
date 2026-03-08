clc
clear
X=[0;0;0;0;0;0.2;-1.6;0];
Kp=eye(6)
Xd=[0;0;0;0;0;0.5;-1.6;0];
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
thetalistd=Xd(4:8);
T0ed=FKinBody(M, Blist, thetalistd);
phid=Xd(1);
xd=Xd(2);
yd=Xd(3);

Tsbd=[cos(phid) -sin(phid) 0 xd;sin(phid) cos(phid) 0 yd;0 0  1 0.0963;0 0 0 1];
Tb0=[1 0 0 0.1662;0 1 0 0;0 0 1 0.0026;0 0 0 1];
Tsed=[0 0 1 0.5;0 1 0 0;-1 0 0 0.5;0 0 0 1];
Tsedn=[0 0 1 0.6;0 1 0 0;-1 0 0 0.3;0 0 0 1];
Xerr=se3ToVec(MatrixLog6(inv(Tse)*Tsed))
Vd=se3ToVec(MatrixLog6(inv(Tsed)*Tsedn)/0.01)

V=Adjoint(inv(Tse)*Tsed)*Vd+Kp*Xerr
r=0.0475;
l=0.47/2;
w=0.15;
Jarm=JacobianBody(Blist, X(4:8,1))
H=pinv((1/r)*[-l-w 1 -1;l+w 1 1 ;l+w 1 -1;-l-w 1 1]);
F=[0 0 0 0 ;0 0 0 0 ;H(1,1:4);H(2,1:4);H(3,1:4);0 0 0 0];
Jb=Adjoint(inv(Tse)*Tsb)*F;
Je=[Jb Jarm];
u=pinv(Je,1e-5)*V

