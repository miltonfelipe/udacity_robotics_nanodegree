#!/usr/bin/env python

# Import modules
import math
import rospy
import numpy as np
import sklearn
from sklearn.preprocessing import LabelEncoder

import pickle

from sensor_stick.srv import GetNormals
from sensor_stick.features import compute_color_histograms
from sensor_stick.features import compute_normal_histograms
from visualization_msgs.msg import Marker

from sensor_stick.marker_tools import *
from sensor_stick.msg import DetectedObjectsArray
from sensor_stick.msg import DetectedObject

from geometry_msgs.msg import Pose
from std_msgs.msg import Int32
from std_msgs.msg import String
from pr2_robot.srv import *
from pcl_helper import *

from std_msgs.msg import Float64

def get_normals(cloud):
    get_normals_prox = rospy.ServiceProxy('/feature_extractor/get_normals', GetNormals)
    return get_normals_prox(cloud).cluster

# Callback function for your Point Cloud Subscriber
def pcl_callback(pcl_msg):

# Exercise-2 TODOs:

    # TODO: Convert ROS msg to PCL data
    cloud = ros_to_pcl(pcl_msg)

    # TODO: Voxel Grid Downsampling
    vox = cloud.make_voxel_grid_filter()
    LEAF_SIZE = 0.005
    vox.set_leaf_size(LEAF_SIZE, LEAF_SIZE, LEAF_SIZE)
    cloud_filtered = vox.filter()

    # TODO: PassThrough Filter
    passthrough = cloud_filtered.make_passthrough_filter()
    filter_axis = 'z'
    passthrough.set_filter_field_name (filter_axis)
    axis_min = 0.6
    axis_max = 1.1
    passthrough.set_filter_limits (axis_min, axis_max)
    cloud_filtered = passthrough.filter()

    # TODO: RANSAC Plane Segmentation
    seg = cloud_filtered.make_segmenter()
    seg.set_model_type(pcl.SACMODEL_PLANE)
    seg.set_method_type(pcl.SAC_RANSAC)
    max_distance = 0.02
    seg.set_distance_threshold(max_distance)
    inliers, coefficients = seg.segment()
    extracted_table = cloud_filtered.extract(inliers, negative=False)
    extracted_notable = cloud_filtered.extract(inliers, negative=True)
    filename = 'extracted_notable.pcd'
    pcl.save(extracted_notable, filename)

    # TODO: Extract inliers and outliers
    extracted_notable2 = pcl.load(filename)
    outlier_filter = extracted_notable2.make_statistical_outlier_filter()
    outlier_filter.set_mean_k(50)
    outlier_filter.set_std_dev_mul_thresh(0.1)
    cloud_filtered_inliers = outlier_filter.filter()

    # TODO: Euclidean Clustering
    white_cloud = XYZRGB_to_XYZ(cloud_filtered_inliers) 
    tree = white_cloud.make_kdtree()
    ec = white_cloud.make_EuclideanClusterExtraction()
    ec.set_ClusterTolerance(0.05)
    ec.set_MinClusterSize(200)
    ec.set_MaxClusterSize(3500)
    ec.set_SearchMethod(tree)
    cluster_indices = ec.Extract()

    # TODO: Create Cluster-Mask Point Cloud to visualize each cluster separately
    cluster_color = get_color_list(len(cluster_indices))
    color_cluster_point_list = []

    for j, indices in enumerate(cluster_indices):
        for i, indice in enumerate(indices):
            color_cluster_point_list.append([white_cloud[indice][0],
                                        white_cloud[indice][1],
                                        white_cloud[indice][2],
                                         rgb_to_float(cluster_color[j])])
    cluster_cloud = pcl.PointCloud_PointXYZRGB()
    cluster_cloud.from_list(color_cluster_point_list)

    # TODO: Convert PCL data to ROS messages
    ros_cloud_objects = pcl_to_ros(extracted_notable) #cloud_filtered_inliers) 
    ros_cloud_table = pcl_to_ros(extracted_table)
    ros_cluster_cloud = pcl_to_ros(cluster_cloud)

    # TODO: Publish ROS messages
    pcl_objects_pub.publish(ros_cloud_objects)
    pcl_table_pub.publish(ros_cloud_table)
    pcl_cluster_pub.publish(ros_cluster_cloud)

# Exercise-3 TODOs:

    # Classify the clusters! (loop through each detected cluster one at a time)
    detected_objects_labels = []
    detected_objects = []

    for index, pts_list in enumerate(cluster_indices):
        # Grab the points for the cluster
        pcl_cluster = cluster_cloud.extract(pts_list)

        # TODO: convert the cluster from pcl to ROS using helper function
	ros_cluster = pcl_to_ros(pcl_cluster)

        # Extract histogram features / Compute the associated feature vector
        # TODO: complete this step just as you did before in capture_features.py
        chists_rgb = compute_color_histograms(ros_cluster, using_hsv=False)
        chists_hsv = compute_color_histograms(ros_cluster, using_hsv=True)
        normals = get_normals(ros_cluster)
        nhists = compute_normal_histograms(normals)
        feature = np.concatenate((chists_rgb, chists_hsv, nhists))

        # Make the prediction, retrieve the label for the result
        # and add it to detected_objects_labels list
        prediction = clf.predict(scaler.transform(feature.reshape(1,-1)))
	#rospy.sleep(0.5)
        label = encoder.inverse_transform(prediction)[0]
        detected_objects_labels.append(label)

        # Publish a label into RViz
        label_pos = list(white_cloud[pts_list[0]])
        label_pos[2] += .4
        object_markers_pub.publish(make_label(label,label_pos, index))

        # Add the detected object to the list of detected objects.
        do = DetectedObject()
        do.label = label
        do.cloud = ros_cluster
        detected_objects.append(do)
	
	#rospy.sleep(0.1)

    rospy.loginfo('Detected {} objects: {}'.format(len(detected_objects_labels), detected_objects_labels))

    # Publish the list of detected objects
    # This is the output you'll need to complete the upcoming project!
    detected_objects_pub.publish(detected_objects)


# function to load parameters and request PickPlace service
def pr2_mover():

    # TODO: Initialize variables
    test_scene_num = Int32()
    object_name = String() 
    object_group = String() 
    arm_name = String()
    pick_pose = Pose()
    place_pose = Pose()

    # TODO: Get/Read parameters
    object_list_param = rospy.get_param('object_list')
    test_scene_num.data = 1
        
    # Add the detected object to the list of detected objects.
    detected_objects = DetectedObject()

    # TODO: Parse parameters into individual variables
    #for i in range(0, len(object_list_param)):
        #object_name.data = object_list_param[i]['name']
        #object_group.data = object_list_param[i]['group']

    # TODO: Rotate PR2 in place to capture side tables for the collision map
    pub_wjc.publish(90*math.pi/180)
    rospy.sleep(20.)
    pub_wjc.publish(-90*math.pi/180)
    rospy.sleep(20.)
    pub_wjc.publish(0)

    # TODO: Loop through the pick list

    # TODO: Parse parameters into individual variables
    for i in range(0, len(object_list_param)):
        object_name.data = object_list_param[i]['name']
        object_group.data = object_list_param[i]['group']

        # TODO: Get the PointCloud for a given object and obtain it's centroid
        labels = []
        centroids = [] # to be list of tuples (x, y, z)
        for object in detected_objects: #objects:
            labels.append(object.label)
            points_arr = ros_to_pcl(object.cloud).to_array()
            centroids.append(np.mean(points_arr, axis=0)[:3])

        # TODO: Create 'place_pose' for the object
        if object_group.data == "red":
            place_pose.position.x = 0
            place_pose.position.y = 0.71
            place_pose.position.z = 0.605
            place_pose.orientation.x = 0
            place_pose.orientation.y = 0
            place_pose.orientation.z = 0
            place_pose.orientation.w = 0
        else:
            place_pose.position.x = 0
            place_pose.position.y = -0.71
            place_pose.position.z = 0.605
            place_pose.orientation.x = 0
            place_pose.orientation.y = 0
            place_pose.orientation.z = 0
            place_pose.orientation.w = 0
       

        # TODO: Assign the arm to be used for pick_place
        if object_group.data == "red":
            arm_name.data = "left"
        else:
            arm_name.data = "right"

        # Wait for 'pick_place_routine' service to come up
        rospy.wait_for_service('pick_place_routine')

        try:
            pick_place_routine = rospy.ServiceProxy('pick_place_routine', PickPlace)

            # TODO: Insert your variables to be sent as a service request
            resp = pick_place_routine(test_scene_num, object_name, arm_name, pick_pose, place_pose)

            print ("Response: ",resp.success)

        except rospy.ServiceException, e:
            print "Service call failed: %s"%e

        # TODO: Output your request parameters into output yaml file
        dict_list = []
        for j in range(0, len(object_list_param)):
            # Populate various ROS messages
            yaml_dict = make_yaml_dict(test_scene_num, arm_name, object_name, pick_pose, place_pose)
            dict_list.append(yaml_dict)
        send_to_yaml("output.yaml", dict_list)

if __name__ == '__main__':

    # TODO: ROS node initialization
    rospy.init_node('perception', anonymous=True)

    # TODO: Create Subscribers
    pcl_sub = rospy.Subscriber("/pr2/world/points", pc2.PointCloud2, pcl_callback, queue_size=1)

    # TODO: Create Publishers
    object_markers_pub = rospy.Publisher("/object_markers", Marker, queue_size=100)
    detected_objects_pub = rospy.Publisher("/detected_objects", PointCloud2, queue_size=1)
    pcl_objects_pub = rospy.Publisher("/pcl_objects", PointCloud2, queue_size=1)
    pcl_table_pub = rospy.Publisher("/pcl_table", PointCloud2, queue_size=1)
    pcl_cluster_pub = rospy.Publisher("/pcl_cluster", PointCloud2, queue_size=1)
    pub_wjc = rospy.Publisher('/pr2/world_joint_controller/command', Float64, queue_size=10)

    # TODO: Load Model From disk
    model = pickle.load(open('model.sav', 'rb'))
    clf = model['classifier']
    encoder = LabelEncoder()
    encoder.classes_ = model['classes']
    scaler = model['scaler']

    # Initialize color_list
    get_color_list.color_list = []

    try:
        pr2_mover()
    except rospy.ROSInterruptException:
        pass

    # TODO: Spin while node is not shutdown
    while not rospy.is_shutdown():
       rospy.spin()
