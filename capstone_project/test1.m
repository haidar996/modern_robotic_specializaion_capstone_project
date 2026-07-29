clc
clear
u=[-10;10;10;-10];
current_configuration=zeros(12,1);
controls=[-10;10;10;-10;0;0;0;0;0];
csvd=zeros(1/0.01,12);

for i=1:1/0.01
          csvd(i,:)=current_configuration';
          [ next_configuration ] = NextState( current_configuration,controls,0.01,10 );
          current_configuration=next_configuration;
end