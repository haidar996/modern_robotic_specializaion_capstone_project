function [ T] = TrajectoryGenerator(Tsb_initial,Tse_initial,Tsc_initial,Tsc_goal,Tceg,Tcestand,k  )
T1=ScrewTrajectory(Tse_initial,Tsc_initial*Tcestand,5,5/0.01,5);
T2=CartesianTrajectory(Tsc_initial*Tcestand,Tsc_initial*Tceg,2,2/0.01,5);
T3=CartesianTrajectory(Tsc_initial*Tceg,Tsc_initial*Tcestand,2,2/0.01,5);
T4=CartesianTrajectory(Tsc_initial*Tcestand,Tsc_goal*Tcestand,5,5/0.01,5);
T5=CartesianTrajectory(Tsc_goal*Tcestand,Tsc_goal*Tceg,2,2/0.01,5);
T6=CartesianTrajectory(Tsc_goal*Tceg,Tsc_goal*Tcestand,2,2/0.01,5);
t1=5/0.01;
t2=2/0.01;
T=zeros(2*t1+4*t2+2*65,13);

j=0;
for i=1:t1
          j=j+1;
          TT=T1{i};
       T(j,1:3)=TT(1,1:3);
       T(j,4:6)=TT(2,1:3);
        T(j,7:9)=TT(3,1:3);
        T(j,10:12)=TT(1:3,4);
        T(j,13)=0;
end
for i=1:t2
          j=j+1;
          TT=T2{i};
       T(j,1:3)=TT(1,1:3);
       T(j,4:6)=TT(2,1:3);
        T(j,7:9)=TT(3,1:3);
        T(j,10:12)=TT(1:3,4);
        T(j,13)=0;
end
for i=1:65
          j=j+1;
          TT=T2{end};
       T(j,1:3)=TT(1,1:3);
       T(j,4:6)=TT(2,1:3);
        T(j,7:9)=TT(3,1:3);
        T(j,10:12)=TT(1:3,4);
        T(j,13)=1;
end

for i=1:t2
          j=j+1;
          TT=T3{i};
       T(j,1:3)=TT(1,1:3);
       T(j,4:6)=TT(2,1:3);
        T(j,7:9)=TT(3,1:3);
        T(j,10:12)=TT(1:3,4);
        T(j,13)=1;
end
for i=1:t1
          j=j+1;
          TT=T4{i};
       T(j,1:3)=TT(1,1:3);
       T(j,4:6)=TT(2,1:3);
        T(j,7:9)=TT(3,1:3);
        T(j,10:12)=TT(1:3,4);
        T(j,13)=1;
end
for i=1:t2
          j=j+1;
          TT=T5{i};
       T(j,1:3)=TT(1,1:3);
       T(j,4:6)=TT(2,1:3);
        T(j,7:9)=TT(3,1:3);
        T(j,10:12)=TT(1:3,4);
        T(j,13)=1;
end
for i=1:65
          j=j+1;
          TT=T5{end};
       T(j,1:3)=TT(1,1:3);
       T(j,4:6)=TT(2,1:3);
        T(j,7:9)=TT(3,1:3);
        T(j,10:12)=TT(1:3,4);
        T(j,13)=0;
end
for i=1:t2
          j=j+1;
          TT=T6{i};
       T(j,1:3)=TT(1,1:3);
       T(j,4:6)=TT(2,1:3);
        T(j,7:9)=TT(3,1:3);
        T(j,10:12)=TT(1:3,4);
        T(j,13)=0;
end
FF=T(1:965+500,:);
end