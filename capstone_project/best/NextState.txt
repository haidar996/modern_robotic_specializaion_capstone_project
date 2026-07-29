function [ next_configuration ] = NextState( current_configuration,controls,time_step,speed_limit )
old_arm_joint_angles= current_configuration(4:8,1);
old_wheel_angles=current_configuration(9:12,1);
for i=1:length(controls)
          if controls(i)>speed_limit
                    controls(i)=speed_limit;
          else if controls(i)<-speed_limit
                       controls(i)=-speed_limit;      
          end
          end

new_arm_joint_angles=old_arm_joint_angles+controls(5:9,1)*time_step;
new_wheel_angles=old_wheel_angles+controls(1:4,1)*time_step;
r=0.0475;
l=0.47/2;
w=0.15;
H=(1/r)*[-l-w 1 -1;l+w 1 1 ;l+w 1 -1;-l-w 1 1];
V=pinv(H)*controls(1:4,1);
x=current_configuration(2,1);
y=current_configuration(3,1);
phi=current_configuration(1,1);
current_chasis_configuration=[cos(phi) -sin(phi) 0 x;sin(phi) cos(phi) 0 y;0 0 1 0.0963;0 0 0 1];

next_chasis_configuration=current_chasis_configuration*MatrixExp6(VecTose3([0;0;V(1);V(2);V(3);0]));
next_configuration=zeros(12,1);
next_configuration(1,1)=atan2(next_chasis_configuration(2,1),next_chasis_configuration(1,1));
next_configuration(2,1)=next_chasis_configuration(1,4);
next_configuration(3,1)=next_chasis_configuration(2,4);
next_configuration(4:8,1)=new_arm_joint_angles;
next_configuration(9:12,1)=new_wheel_angles;

end

