## Project: Robotic Arm: Pick & Place
### Writeup report from Milton FS Santos

---
This project is part of Robotics NanoDegree program of Udacity.
---

**The goals / steps of this project are the following:**  

**Kinematic Analysis**  

* Run the forward_kinematics demo and evaluate the kr210.urdf.xacro file to perform kinematic analysis of Kuka KR210 robot and derive its DH parameters. *

* Using the DH parameter table you derived earlier, create individual transformation matrices about each joint. In addition, also generate a generalized homogeneous transform between base_link and gripper_link using only end-effector(gripper) pose. *

* Decouple Inverse Kinematics problem into Inverse Position Kinematics and inverse Orientation Kinematics; doing so derive the equations to calculate all individual joint angles. *


**Project Implementation**

* Fill in the IK_server.py file with properly commented python code for calculating Inverse Kinematics based on previously performed Kinematic Analysis. Your code must guide the robot to successfully complete 8/10 pick and place cycles. *


[//]: # (Image References)

[image1]: ./dh_table_estimation.jpg
[image2]: ./modifiedDH.png
[image3]: ./geometric_calculation.jpg
[image4]: ./DH_table.jpg


---
### Writeup

"The writeup / README should include a statement and supporting figures / images that explain how each rubric item was addressed, and specifically where in the code each step was handled."
You're reading it!


### Kinematic Analysis
"Populate the process_image() function with the appropriate analysis steps to map pixels identifying navigable terrain, obstacles and rock samples into a worldmap. Run process_image() on your test data using the moviepy functions provided to create video output of your result."

#### Modified Denavit-Hartenberg parameters
This was a very confusing step on this project.
After several tests I got the table shown below.

![alt text][image1]

![alt text][image4]

#### Individual transfom matrices
The modified Denavit-Hartenberg parameters are related to a rotation on X axis, a translation on X axis, a rotation on Z axis and a translation on Z axis. 
This transformation is simplified by the expression below.

![alt text][image2]

    T0_1 = Rx(alpha0)*Dx(a0)*Rz(theta1)*Dz(d1)
    T0_1 = Matrix([[             cos(theta1),            -sin(theta1),            0,              a0],
                   [ sin(theta1)*cos(alpha0), cos(theta1)*cos(alpha0), -sin(alpha0), -sin(alpha0)*d1],
                   [ sin(theta1)*sin(alpha0), cos(theta1)*sin(alpha0),  cos(alpha0),  cos(alpha0)*d1],
                   [                       0,                       0,            0,               1]])

    T1_2 = Rx(alpha1)*Dx(a1)*Rz(theta2)*Dz(d2)
    T1_2 = Matrix([[             cos(theta2),            -sin(theta2),            0,              a1],
                   [ sin(theta2)*cos(alpha1), cos(theta2)*cos(alpha1), -sin(alpha1), -sin(alpha1)*d2],
                   [ sin(theta2)*sin(alpha1), cos(theta2)*sin(alpha1),  cos(alpha1),  cos(alpha1)*d2],
                   [                       0,                       0,            0,               1]])

    T2_3 = Rx(alpha2)*Dx(a2)*Rz(theta3)*Dz(d3)
    T2_3 = Matrix([[             cos(theta3),            -sin(theta3),            0,              a2],
                   [ sin(theta3)*cos(alpha2), cos(theta3)*cos(alpha2), -sin(alpha2), -sin(alpha2)*d3],
                   [ sin(theta3)*sin(alpha2), cos(theta3)*sin(alpha2),  cos(alpha2),  cos(alpha2)*d3],
                   [                       0,                       0,            0,               1]])

    T3_4 = Rx(alpha3)*Dx(a3)*Rz(theta4)*Dz(d4)
    T3_4 = Matrix([[             cos(theta4),            -sin(theta4),            0,              a3],
                   [ sin(theta4)*cos(alpha3), cos(theta4)*cos(alpha3), -sin(alpha3), -sin(alpha3)*d4],
                   [ sin(theta4)*sin(alpha3), cos(theta4)*sin(alpha3),  cos(alpha3),  cos(alpha3)*d4],
                   [                       0,                       0,            0,               1]])

    T4_5 = Rx(alpha4)*Dx(a4)*Rz(theta5)*Dz(d5)
    T4_5 = Matrix([[             cos(theta5),            -sin(theta5),            0,              a4],
                   [ sin(theta5)*cos(alpha4), cos(theta5)*cos(alpha4), -sin(alpha4), -sin(alpha4)*d5],
                   [ sin(theta5)*sin(alpha4), cos(theta5)*sin(alpha4),  cos(alpha4),  cos(alpha4)*d5],
                   [                       0,                       0,            0,               1]])

    T5_6 = Rx(alpha5)*Dx(a5)*Rz(theta6)*Dz(d6)
    T5_6 = Matrix([[             cos(theta6),            -sin(theta6),            0,              a5],
                   [ sin(theta6)*cos(alpha5), cos(theta6)*cos(alpha5), -sin(alpha5), -sin(alpha5)*d6],
                   [ sin(theta6)*sin(alpha5), cos(theta6)*sin(alpha5),  cos(alpha5),  cos(alpha5)*d6],
                   [                       0,                       0,            0,               1]])

    T6_7 = Rx(alpha6)*Dx(a6)*Rz(theta7)*Dz(d7)
    T6_EE = Matrix([[             cos(theta7),            -sin(theta7),            0,              a6],
                    [ sin(theta7)*cos(alpha6), cos(theta7)*cos(alpha6), -sin(alpha6), -sin(alpha6)*d7],
                    [ sin(theta7)*sin(alpha6), cos(theta7)*sin(alpha6),  cos(alpha6),  cos(alpha6)*d7],
                    [                       0,                       0,            0,               1]])

where:
    Rz(theta) = Matrix([[cos(theta),-sin(theta),0,0],
                        [sin(theta), cos(theta),0,0],
                        [         0,          0,1,0],
                        [         0,          0,0,1]])

    Rx(alpha) = Matrix([[1,         0,          0,0],
                        [0,cos(alpha),-sin(alpha),0],
                        [0,sin(alpha), cos(alpha),0],
                        [0,         0,          0,1]])                              

    Dz(d) = Matrix([[1,0,0,0],
                   [0,1,0,0],
                   [0,0,1,d],
                   [0,0,0,1]])

    Dx(a) = Matrix([[1,0,0,a],
                    [0,1,0,0],
                    [0,0,1,0],
                    [0,0,0,1]])


In order to obtain the transformation matrix from base_link (link 0) to griper_link (link 7) we can multiply the transformation matrices:

T0_7 = T0_1*T1_2*T2_3*T3_4*T4_5*T5_6*T6_7

Or simply use the position and orientation given by the project.

    xp = req.poses[x].position.x
    yp = req.poses[x].position.y
    zp = req.poses[x].position.z

    ox = req.poses[x].orientation.x
    oy = req.poses[x].orientation.y
    oz = req.poses[x].orientation.z
    ow = req.poses[x].orientation.w    
    
    A0_6 = quaternion_matrix([ox,oy,oz,ow]) # Function for transforming the quaternion in rotation matrix
    R0_6 = A0_6[0:3,0:3]
    
    T0_7 = [R0_6, P_EE]
    T0_7 = [T0_7; 0, 0, 0, 1]
    
    T0_7 = Matrix([[1-2*(oz**2+ow**2),  2*(oy*oz-ox*ow),  2*(ox*oz+oy*oz), xp],
                   [  2*(oy*oz+ox*ow),1-2*(oy**2+oz**2),  2*(oz*ow-ox*oy), yp],
                   [  2*(oy*ow-ox*oz),  2*(ox*oy+oz*ow),1-2*(oy**2+ox**2), zp],
                   [                0,                0,                0,  1]])
                   
    
#### Geometric IK 
Based on geometry of the kuka arm, it is possible to estimate the arm angles of the 3 first junctions.
In fact, this is an exaustive calculation. 

![alt text][image3]

The system provides position and the orientation of the end effector.
    xp = req.poses[x].position.x
    yp = req.poses[x].position.y
    zp = req.poses[x].position.z
    P_EE = Matrix([xp, yp, zp])

    ox = req.poses[x].orientation.x
    oy = req.poses[x].orientation.y
    oz = req.poses[x].orientation.z
    ow = req.poses[x].orientation.w 

    
Using the position of end effector and the orientation of the gripper it is possible to move the target position for the wirst center:
    A0_6 = quaternion_matrix([ox,oy,oz,ow])  # Function for transforming the quaternion in rotation matrix
    R0_6 = A0_6[0:3,0:3]

    xc = xp - d56*R0_6[0,2]  
    yc = yp - d56*R0_6[1,2]  
    zc = zp - d56*R0_6[2,2]  

    sc = sqrt(xc*xc + yc*yc)
    rc = sqrt(sc*sc + zc*zc)
    beta = atan2(zc,rc)
    zc1 = zc - d01
    sc1 = sc - a01
    rc1 = sqrt(sc1*sc1 + zc1*zc1)
    beta1 = atan2(zc1,sc1)
    zc2 = zc1 - d12
    rc2 = sqrt(sc1*sc1 + zc2*zc2)
    beta2 = atan2(zc2,sc1)
    delta = acos((d23*d23 + d34*d34 - rc2*rc2)/(2*d23*d34))
    alpha = acos((rc2*rc2 + d23*d23 - d34*d34)/(2*d23*rc2))
    gama = acos((rc2*rc2 + d34*d34 - d23*d23)/(2*d34*rc2))

    q1 = atan2(yc,xc)
    q2 = pi/2 - beta2 - alpha
    q3 = 3*pi/2 - delta
 
But, many other parameters must be considered for checking all constraints.
Using the euler angles kinematics over the transformation matrix T0_4 that indicates the transformation from the base_link to the wrist center (link 4).

expand(vpa(T0_4(:,4),5))
    [                              a12*cos(q1) - d12*sin(q1) + d34*cos(q1)*sin(q2)*sin(q3);
     d12*cos(q1) + a12*sin(q1) + d34*cos(q2)*cos(q3)*sin(q1) + d34*sin(q1)*sin(q2)*sin(q3);
                             d01 + d23*cos(q2) - d34*cos(q2)*sin(q3) + d34*cos(q3)*sin(q2);
                                                                                        1]

Solve this equation system have the same difficulty level than the geometric analysis above.


### Project Implementation

The project was implemented in the file IK_server.py and has 7 steps listed below:

#### 1) Define DH param symbols 
To define the variables regarding the size of the robotic arm

#### 2) Joint angle symbols
To define the denavit-hartenberg parameters for symbolic calculation

#### 3) Define Modified DH Transformation matrix
To define and calculate symbolic the transformation matrices based on modified denavit-hartenberg parameters     
     
#### 4) Create individual transformation matrices
Compose the transformation matrices based on the link-to-link transformation matrices

#### 5) Extract end-effector position and orientation from request
Extract position and orientation information and compose the T0_7 matrix that transforms the base_link to the gripper_link

#### 6) Calculate joint angles using Geometric IK method
Geometric calculation of q1, q2 and q3. Using T3_7 calculate q4, a5 and q6.

#### 7) Populate response for the IK request           
Populate the joint_trajectory_point with the robotic arm angles



### Discussion

This was a very challenging project with many important topics for industry:
1. Modified denavit-hartenberg parameters
2. Forward kinematics
3. Geometric inverse kinematics
I will discuss about all these items below:

#### 1. Modified denavit-hartenberg parameters
This first item is the main task of this problem. Very confusing and few material available online. I only can find material about the regular Denavit-Hartenberg parameters. Not the modified. This took many hours trying to understand and testing.

#### 2. Forward kinematics
The usage of DH parameters for finding the forward kinematics was very interesting and easy. 

#### 3. Geometric inverse kinematics
This was the most challenging part of this project. Many variables and several ways to develop an answer. This also taken several hours of understanding and proposing solutions.



#### Final Thoughts
This interesting project can exercise several knowledge areas and allow students to feel how important and challenging is the inverse kinematics. I would recommend more information for the students regarding the modified denavit-hartenberg parameters (a video executing a coordinate positioning and parameter calculation will be excellent) and the geometric inverse kinematics. 

At my code, I still need some constraint analysis on geometric inverse kinematics for increasing the precision of the robotic arm movement.

