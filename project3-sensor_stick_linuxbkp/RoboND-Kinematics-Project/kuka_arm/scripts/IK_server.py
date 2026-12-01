#!/usr/bin/env python

# Copyright (C) 2017 Electric Movement Inc.
#
# This file is part of Robotic Arm: Pick and Place project for Udacity
# Robotics nano-degree program
#
# All Rights Reserved.

# Author: Harsh Pandya
#
# Project2 implementation: Milton FS Santos

# import modules
import rospy
import tf
from kuka_arm.srv import *
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from geometry_msgs.msg import Pose
from mpmath import *
from sympy import *
#from sympy import symbols, cos, sin, pi, simplify
from sympy.matrices import Matrix
import math
import numpy
_EPS = numpy.finfo(float).eps * 4.0

def quaternion_matrix(quaternion):
    """Return homogeneous rotation matrix from quaternion.
    REF: http://www.lfd.uci.edu/~gohlke/code/transformations.py.html
    >>> M = quaternion_matrix([0.99810947, 0.06146124, 0, 0])
    >>> numpy.allclose(M, rotation_matrix(0.123, [1, 0, 0]))
    True
    >>> M = quaternion_matrix([1, 0, 0, 0])
    >>> numpy.allclose(M, numpy.identity(4))
    True
    >>> M = quaternion_matrix([0, 1, 0, 0])
    >>> numpy.allclose(M, numpy.diag([1, -1, -1, 1]))
    True

    """
    q = numpy.array(quaternion, dtype=numpy.float64, copy=True)
    n = numpy.dot(q, q)
    if n < _EPS:
        return numpy.identity(4)
    q *= math.sqrt(2.0 / n)
    q = numpy.outer(q, q)
    #return numpy.array([
    #    [1.0-q[2, 2]-q[3, 3],     q[1, 2]-q[3, 0],     q[1, 3]+q[2, 0], 0.0],
    #    [    q[1, 2]+q[3, 0], 1.0-q[1, 1]-q[3, 3],     q[2, 3]-q[1, 0], 0.0],
    #    [    q[1, 3]-q[2, 0],     q[2, 3]+q[1, 0], 1.0-q[1, 1]-q[2, 2], 0.0],
    #    [                0.0,                 0.0,                 0.0, 1.0]])
    return Matrix([
        [1.0-q[2, 2]-q[3, 3],     q[1, 2]-q[3, 0],     q[1, 3]+q[2, 0], 0.0],
        [    q[1, 2]+q[3, 0], 1.0-q[1, 1]-q[3, 3],     q[2, 3]-q[1, 0], 0.0],
        [    q[1, 3]-q[2, 0],     q[2, 3]+q[1, 0], 1.0-q[1, 1]-q[2, 2], 0.0],
        [                0.0,                 0.0,                 0.0, 1.0]])

def handle_calculate_IK(req):
    rospy.loginfo("Received %s eef-poses from the plan" % len(req.poses))
    if len(req.poses) < 1:
        print "No valid poses received"
        return -1
    else:
        # Initialize service response
        joint_trajectory_list = []
        for x in xrange(0, len(req.poses)):
            # IK code starts here
            joint_trajectory_point = JointTrajectoryPoint()
            print("x requested: ",req.poses[x])

            # Define DH param symbols
            a01 =  0.7500   # meters
            a12 =  0.7500   # meters
            d01 =  0.2000   # meters
            d12 =  0.5000   # meters
            d23 =  1.2500   # meters
            d34 =  1.5000   # meters
            d56 =  0.3000   # 0.2300 meters
      
            # Joint angle symbols
            q1, q2, q3, q4, q5, q6 = symbols('q1:7')
            d1, d2, d3, d4, d5, d6, d7 = symbols('d1:8')
            a0, a1, a2, a3, a4, a5, a6 = symbols('a0:7')
            alpha0, alpha1, alpha2, alpha3, alpha4, alpha5, alpha6 = symbols('alpha0:7')
            theta1, theta2, theta3, theta4, theta5, theta6, theta7 = symbols('alpha1:8')

            s = {alpha0:     0,  a0:   0, d1:  d01, theta1:        q1, 
                 alpha1: -pi/2,  a1: a12, d2:  d12, theta2:-(pi/2)+q2, 
                 alpha2:     0,  a2: d23, d3:    0, theta3:        q3,
                 alpha3: -pi/2,  a3:   0, d4:  d34, theta4:        q4,
                 alpha4:  pi/2,  a4:   0, d5:    0, theta5:        q5, 
                 alpha5: -pi/2,  a5:   0, d6:    0, theta6:         0,
                 alpha6:     0,  a6:   0, d7:  d56, theta7:        q6}


            # Define Modified DH Transformation matrix
            #Ti-1_i = Rx(alphai-1)*Tx(ai-1)*Rz(thetai)*Tz(di)
            #
            #Ti-1_i = Matrix([[               cos(thetai),              -sin(thetai),             0,              ai-1],
            #                 [ sin(thetai)*cos(alphai-1), cos(thetai)*cos(alphai-1),-sin(alphai-1), -sin(alphai-1)*di],
            #                 [ sin(thetai)*sin(alphai-1), cos(thetai)*sin(alphai-1), cos(alphai-1),  cos(alphai-1)*di],
            #                 [                         0,                         0,             0,                 1]])

            T0_1 = Matrix([[             cos(theta1),            -sin(theta1),            0,              a0],
                           [ sin(theta1)*cos(alpha0), cos(theta1)*cos(alpha0), -sin(alpha0), -sin(alpha0)*d1],
                           [ sin(theta1)*sin(alpha0), cos(theta1)*sin(alpha0),  cos(alpha0),  cos(alpha0)*d1],
                           [                       0,                       0,            0,               1]])
            T0_1 = T0_1.subs(s)  #.subs({q1:q1+pi})

            T1_2 = Matrix([[             cos(theta2),            -sin(theta2),            0,              a1],
                           [ sin(theta2)*cos(alpha1), cos(theta2)*cos(alpha1), -sin(alpha1), -sin(alpha1)*d2],
                           [ sin(theta2)*sin(alpha1), cos(theta2)*sin(alpha1),  cos(alpha1),  cos(alpha1)*d2],
                           [                       0,                       0,            0,               1]])
            T1_2 = T1_2.subs(s)  #.subs({q2:q2+pi/2})

            T2_3 = Matrix([[             cos(theta3),            -sin(theta3),            0,              a2],
                           [ sin(theta3)*cos(alpha2), cos(theta3)*cos(alpha2), -sin(alpha2), -sin(alpha2)*d3],
                           [ sin(theta3)*sin(alpha2), cos(theta3)*sin(alpha2),  cos(alpha2),  cos(alpha2)*d3],
                           [                       0,                       0,            0,               1]])
            T2_3 = T2_3.subs(s)

            T3_4 = Matrix([[             cos(theta4),            -sin(theta4),            0,              a3],
                           [ sin(theta4)*cos(alpha3), cos(theta4)*cos(alpha3), -sin(alpha3), -sin(alpha3)*d4],
                           [ sin(theta4)*sin(alpha3), cos(theta4)*sin(alpha3),  cos(alpha3),  cos(alpha3)*d4],
                           [                       0,                       0,            0,               1]])
            T3_4 = T3_4.subs(s)

            T4_5 = Matrix([[             cos(theta5),            -sin(theta5),            0,              a4],
                           [ sin(theta5)*cos(alpha4), cos(theta5)*cos(alpha4), -sin(alpha4), -sin(alpha4)*d5],
                           [ sin(theta5)*sin(alpha4), cos(theta5)*sin(alpha4),  cos(alpha4),  cos(alpha4)*d5],
                           [                       0,                       0,            0,               1]])
            T4_5 = T4_5.subs(s)

            T5_6 = Matrix([[             cos(theta6),            -sin(theta6),            0,              a5],
                           [ sin(theta6)*cos(alpha5), cos(theta6)*cos(alpha5), -sin(alpha5), -sin(alpha5)*d6],
                           [ sin(theta6)*sin(alpha5), cos(theta6)*sin(alpha5),  cos(alpha5),  cos(alpha5)*d6],
                           [                       0,                       0,            0,               1]])
            T5_6 = T5_6.subs(s)    #.subs({q6:q6+pi})

            T6_EE = Matrix([[             cos(theta7),            -sin(theta7),            0,              a6],
                           [ sin(theta7)*cos(alpha6), cos(theta7)*cos(alpha6), -sin(alpha6), -sin(alpha6)*d7],
                           [ sin(theta7)*sin(alpha6), cos(theta7)*sin(alpha6),  cos(alpha6),  cos(alpha6)*d7],
                           [                       0,                       0,            0,               1]])
            T6_EE = T6_EE.subs(s)

            # Create individual transformation matrices
            T0_3 = simplify(T0_1 * T1_2 * T2_3) 
            R0_3 = T0_3[0:3,0:3]

            # Extract end-effector position and orientation from request
            #print("x requested position x: ",req.poses[x].position.x)
            #print("x requested quaternion w: ",req.poses[x].orientation.w)
            xp = req.poses[x].position.x
            yp = req.poses[x].position.y
            zp = req.poses[x].position.z

            ox = req.poses[x].orientation.x
            oy = req.poses[x].orientation.y
            oz = req.poses[x].orientation.z
            ow = req.poses[x].orientation.w            

            A0_EE = quaternion_matrix([ox,oy,oz,ow])
            R0_EE = A0_EE[0:3,0:3]

            xc = xp - d56*R0_EE[0,2]  #r_wc(1);
            yc = yp - d56*R0_EE[1,2]  #r_wc(2);
            zc = zp - d56*R0_EE[2,2]  #r_wc(3);

            # Calculate joint angles using Geometric IK method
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
            q3 = pi/2 - delta
            q2 = pi/2 - beta2 - alpha

            R0_3values = R0_3.subs({q1: q1, q2: q2, q3: q3})
            R3_EEvalues = R0_3values.transpose()*R0_EE

            q5 = acos(R3_EEvalues[1,2])
            if sin(q5)>0.2:   # check if sin(q5) is too small
                q4 = N(asin(R3_EEvalues[2,2]/sin(q5)))                
                q6 = N(acos(R3_EEvalues[1,0]/sin(q5)))  
            else:
                q4 = N(atan(-R3_EEvalues[2,2]/R3_EEvalues[0,2]))
                q6 = N(atan(-R3_EEvalues[1,1]/R3_EEvalues[1,0]))                


            # Populate response for the IK request           
            joint_trajectory_point.positions = [q1, q2, q3, q4, q5, q6]
       	    joint_trajectory_list.append(joint_trajectory_point)

        rospy.loginfo("length of Joint Trajectory List: %s" % len(joint_trajectory_list))
        return CalculateIKResponse(joint_trajectory_list)


def IK_server():
    # initialize node and declare calculate_ik service
    rospy.init_node('IK_server')
    s = rospy.Service('calculate_ik', CalculateIK, handle_calculate_IK)
    print "Ready to receive an IK request"
    rospy.spin()

if __name__ == "__main__":
    IK_server()
