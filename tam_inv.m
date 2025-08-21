mass=5.0;
g=9.81;
d_by_b = 0.02;

tam=[1, -1,  1, -1;...
 1,  1, -1, -1;...
-d_by_b,  d_by_b,  d_by_b, -d_by_b;...
-1, -1, -1, -1];



tbm = [1;0;0;-mass*g];

tam_inv1=inv(tam);

tam_inv1*tbm;


mass=210;

tam2=zeros(12,12);
d_by_b = 0.044;

tam2(1,:)= [1,-1,1,-1,1,-1,1,-1,1,-1,1,-1].*2;
tam2(2,:)= [1,1,0,0,-1,-1,1,1,0,0,-1,-1].*3 ;
tam2(3,:)= [-d_by_b,d_by_b,-d_by_b,d_by_b,d_by_b,-d_by_b,d_by_b,-d_by_b,d_by_b,-d_by_b,-d_by_b,d_by_b];
tam2(4,:)= [-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1,-1];

tbm2=[0;0;10;-mass*g;0;0;0;0;0;0;0;0];
pinv(tam2);
pinv(tam2)*tbm2


