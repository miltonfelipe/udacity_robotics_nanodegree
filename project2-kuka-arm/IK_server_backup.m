% Define DH param symbols
d01 =  0.2000;
a12 =  0.7500;
d12 =  0.5000;
d23 =  1.2500;
d34 =  1.5000;
d56 =  0.2800;

% Joint angle symbols
syms a01 d01 d12 d23 d34 d56 q1 q2 q3 q4 q5 q6 d1 d2 d3 d4 d5 d6 d7 a0 a1 a2 a3 a4 a5 a6 alpha0 alpha1 alpha2 alpha3 alpha4 alpha5 alpha6 theta1 theta2 theta3 theta4 theta5 theta6 theta7 r11 r21 r31 r21 r22 r32 r31 r32 r33;


% % Modified DH params
% % s = {alpha0:     0,  a0: a01, d1:  d01, theta1:     pi+q1, 
% %      alpha1:  pi/2,  a1:   0, d2:  d12, theta2: pi/2 + q2, 
% %      alpha2:     0,  a2: d23, d3:    0, theta3:-pi/2 + q3,
% %      alpha3: -pi/2,  a3:   0, d4:  d34, theta4:        q4,
% %      alpha4:  pi/2,  a4:   0, d5:    0, theta5:        q5, 
% %      alpha5: -pi/2,  a5:   0, d6:  d56, theta6: pi/2 + q6}
% alpha0 = 0;
% a0 = a01;
% d1 = d01; 
% theta1 = pi+q1;
% alpha1 = pi/2;
% a1 = 0;
% d2 = d12;
% theta2 = pi/2+q2; 
% alpha2 = 0;
% a2 = d23;
% d3 = 0;
% theta3 = -pi/2 + q3;
% alpha3 = -pi/2;
% a3 = 0;
% d4 = d34;
% theta4 = q4;
% alpha4 = pi/2;
% a4 = 0;
% d5 = 0;
% theta5 = q5; 
% alpha5 = -pi/2;
% a5 = 0;
% d6 = d56;
% theta6 = pi/2 + q6;

% % Modified DH params
% % s = {alpha0:     0,  a0:   0, d1:  d01, theta1:        q1, 
% %                  alpha1: -pi/2,  a1: d12, d2:    0, theta2:-(pi/2-q2), 
% %                  alpha2:     0,  a2: d23, d3:    0, theta3:        q3,
% %                  alpha3: -pi/2,  a3:   0, d4:  d34, theta4:        q4,
% %                  alpha4:  pi/2,  a4:   0, d5:    0, theta5:        q5, 
% %                  alpha5: -pi/2,  a5:   0, d6:    0, theta6:        q6,
% %                  alpha6:     0,  a6:   0, d7:  d56, theta7:         0}
% 
% alpha0 = 0;
% a0 = 0;
% d1 = d01; 
% theta1 = q1;
% alpha1 = -pi/2;
% a1 = d12;
% d2 = 0;
% theta2 = -(pi/2-q2); 
% alpha2 = 0;
% a2 = d23;
% d3 = 0;
% theta3 = q3;
% alpha3 = -pi/2;
% a3 = 0;
% d4 = d34;
% theta4 = q4;
% alpha4 = pi/2;
% a4 = 0;
% d5 = 0;
% theta5 = q5; 
% alpha5 = -pi/2;
% a5 = 0;
% d6 = 0;
% theta6 = q6;
% alpha6 = 0;
% a6 = 0;
% d7 = d56;
% theta7 = 0;



% Modified DH params
% s = {alpha0:     0,  a0:   0, d1:  d01, theta1:        q1, 
%       alpha1: -pi/2,  a1: a12, d2:  d12, theta2:-(pi/2)+q2, 
%       alpha2:     0,  a2: d23, d3:    0, theta3:        q3,
%       alpha3: -pi/2,  a3:   0, d4:  d34, theta4:        q4,
%       alpha4:  pi/2,  a4:   0, d5:    0, theta5:        q5, 
%       alpha5: -pi/2,  a5:   0, d6:    0, theta6:         0, 
%       alpha6:     0,  a6:   0, d7:  d56, theta7:        q6}

alpha0 = 0;
a0 = 0;
d1 = d01; 
theta1 = q1;
alpha1 = -pi/2;
a1 = a12;
d2 = d12;
theta2 = -(pi/2+q2); 
alpha2 = 0;
a2 = d23;
d3 = 0;
theta3 = q3;
alpha3 = -pi/2;
a3 = 0;
d4 = d34;
theta4 = q4;
alpha4 = pi/2;
a4 = 0;
d5 = 0;
theta5 = q5; 
alpha5 = -pi/2;
a5 = 0;
d6 = 0;
theta6 = 0;
alpha6 = 0;
a6 = 0;
d7 = d56;
theta7 = q6;

% Define Modified DH Transformation matrix
%Ti-1_i = Rx(alphai-1)*Tx(ai-1)*Rz(thetai)*Tz(di)
%
%Ti-1_i = Matrix([[               cos(thetai),              -sin(thetai),             0,              ai-1],
%                 [ sin(thetai)*cos(alphai-1), cos(thetai)*cos(alphai-1),-sin(alphai-1), -sin(alphai-1)*di],
%                 [ sin(thetai)*sin(alphai-1), cos(thetai)*sin(alphai-1), cos(alphai-1),  cos(alphai-1)*di],
%                 [                         0,                         0,             0,                 1]])

T0_1 = [             cos(theta1),            -sin(theta1),            0,              a0;
         sin(theta1)*cos(alpha0), cos(theta1)*cos(alpha0), -sin(alpha0), -sin(alpha0)*d1;
         sin(theta1)*sin(alpha0), cos(theta1)*sin(alpha0),  cos(alpha0),  cos(alpha0)*d1;
                               0,                       0,            0,               1];
% T0_1 = T0_1.subs(s)  %.subs({q1:q1+pi})

T1_2 = [             cos(theta2),            -sin(theta2),            0,              a1;
         sin(theta2)*cos(alpha1), cos(theta2)*cos(alpha1), -sin(alpha1), -sin(alpha1)*d2;
         sin(theta2)*sin(alpha1), cos(theta2)*sin(alpha1),  cos(alpha1),  cos(alpha1)*d2;
                               0,                       0,            0,               1];
% T1_2 = T1_2.subs(s)  %.subs({q2:q2+pi/2})

T2_3 = [             cos(theta3),            -sin(theta3),            0,              a2;
         sin(theta3)*cos(alpha2), cos(theta3)*cos(alpha2), -sin(alpha2), -sin(alpha2)*d3;
         sin(theta3)*sin(alpha2), cos(theta3)*sin(alpha2),  cos(alpha2),  cos(alpha2)*d3;
                               0,                       0,            0,               1];
% T2_3 = T2_3.subs(s)

T3_4 = [             cos(theta4),            -sin(theta4),            0,              a3;
         sin(theta4)*cos(alpha3), cos(theta4)*cos(alpha3), -sin(alpha3), -sin(alpha3)*d4;
         sin(theta4)*sin(alpha3), cos(theta4)*sin(alpha3),  cos(alpha3),  cos(alpha3)*d4;
                               0,                       0,            0,               1];
% T3_4 = T3_4.subs(s)

T4_5 = [             cos(theta5),            -sin(theta5),            0,              a4;
         sin(theta5)*cos(alpha4), cos(theta5)*cos(alpha4), -sin(alpha4), -sin(alpha4)*d5;
         sin(theta5)*sin(alpha4), cos(theta5)*sin(alpha4),  cos(alpha4),  cos(alpha4)*d5;
                               0,                       0,            0,               1];
% T4_5 = T4_5.subs(s)

T5_6 = [             cos(theta6),            -sin(theta6),            0,              a5;
         sin(theta6)*cos(alpha5), cos(theta6)*cos(alpha5), -sin(alpha5), -sin(alpha5)*d6;
         sin(theta6)*sin(alpha5), cos(theta6)*sin(alpha5),  cos(alpha5),  cos(alpha5)*d6;
                               0,                       0,            0,               1];
                           
T6_7 = [             cos(theta7),            -sin(theta7),            0,              a6;
         sin(theta7)*cos(alpha6), cos(theta7)*cos(alpha6), -sin(alpha6), -sin(alpha6)*d7;
         sin(theta7)*sin(alpha6), cos(theta7)*sin(alpha6),  cos(alpha6),  cos(alpha6)*d7;
                               0,                       0,            0,               1];
% T5_6 = T5_6.subs(s)    %.subs({q6:q6+pi})



% Create individual transformation matrices
T0_3 = simplify(T0_1 * T1_2 * T2_3);
% T0_6 = simplify(T0_3 * T3_4 * T4_5 * T5_6);
R0_3 = T0_3(1:3,1:3);
% R0_6 = T0_6(1:3,1:3);
% 
% R0_3 = [r11,r21,r31;r21,r22,r32;r31,r32,r33];
% 
% R3_6 = R0_3'*R0_6;
T3_6 = simplify(T3_4 * T4_5 * T5_6);
T3_7 = simplify(T3_4 * T4_5 * T5_6 * T6_7);
R3_6 = T3_6(1:3,1:3);
R3_7 = T3_7(1:3,1:3);
% keyboard

T3_6
keyboard

% Extract end-effector position and orientation from request
%print("x requested position x: ",req.poses[x].position.x)
%print("x requested quaternion w: ",req.poses[x].orientation.w)
xp = 2.089949; %2.042999; %req.poses[x].position.x
yp = -1.269636e-5; %2.3448512e-7; %req.poses[x].position.yR
zp = 2.34506677; %1.945999; %req.poses[x].position.z
P = [xp, yp, zp];

Ox = 0.0001659960338382; %-7.1973177e-8;
Oy = 0.000427169066643; %1.3999e-7;
Oz = 0.00031288627637; %5.7387469e-8;
Ow = 0.999999846043; %1.0;
O = [Ox, Oy, Oz];

rot_angle=2*acos(Ow);
rot_axis_x=Ox/sqrt(1-Ow^2);
rot_axis_y=Oy/sqrt(1-Ow^2);
rot_axis_z=Oz/sqrt(1-Ow^2);
rot_axis = [rot_axis_x, rot_axis_y, rot_axis_z];

rot_matrix=quat2rotm([Ox,Oy,Oz,Ow]);

% r_wc = T0_6(1:3,3) - d56*R0_6*[0;0;1];
xc = xp - d56*rot_matrix(1,3); %r_wc(1);
yc = yp - d56*rot_matrix(2,3); %r_wc(2);
zc = zp - d56*rot_matrix(3,3); %r_wc(3);

R0_6 = rot_matrix;
T0_6 = [rot_matrix P'];
T0_6 = [T0_6; 0, 0, 0, 1];

% Calculate joint angles using Geometric IK method
%print(T0_6.evalf(subs={q1: 0, q2: 0, q3: 0, q4: 0, q5: 0, q6: 0}))
sc = sqrt(xc*xc + yc*yc);
rc = sqrt(sc*sc + zc*zc);
beta = atan2(zc,rc);
zc1 = zc - d01;
sc1 = sc - a01;
rc1 = sqrt(sc1*sc1 + zc1*zc1);
beta1 = atan2(zc1,sc1);
zc2 = zc1 - d12;
rc2 = sqrt(sc1*sc1 + zc2*zc2);
beta2 = atan2(zc2,sc1);
delta = acos((d23*d23 + d34*d34 - rc2*rc2)/(2*d23*d34));
alpha = acos((rc2*rc2 + d23*d23 - d34*d34)/(2*d23*rc2));
gama = acos((rc2*rc2 + d34*d34 - d23*d23)/(2*d34*rc2));

q1 = atan2(yc,xc);
q2 = pi - delta;
q3 = pi/2 - beta2 - alpha;
R0_3 = subs(R0_3);

R3_6values = inv(R0_3)*R0_6;
R3_6values = eval(R3_6values);

q5 = acos(R3_6values(2,3));
q4=eval(asin(R3_6values(3,3)/sin(q5)));
q6=eval(acos(R3_6values(2,1)/sin(q5)));

