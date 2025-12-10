#!/usr/bin/env python3
import rospy
import tf.transformations as tf
from apriltag_ros.msg import AprilTagDetectionArray
from geometry_msgs.msg import Pose

def callback(msg):
    print("Callback triggered!")  

    if len(msg.detections) == 0:
        print("No detections.")
        return

    # Take the first detected tag
    det = msg.detections[0]
    tag_pose = det.pose.pose.pose   # Pose of TAG in CAMERA frame

    # Extract position 
    tx = tag_pose.position.x
    ty = tag_pose.position.y
    tz = tag_pose.position.z

    # Extract rotation quaternion 
    qx = tag_pose.orientation.x
    qy = tag_pose.orientation.y
    qz = tag_pose.orientation.z
    qw = tag_pose.orientation.w

    # Build transformation matrix T_cam_tag 
    T_cam_tag = tf.quaternion_matrix([qx, qy, qz, qw])
    T_cam_tag[0, 3] = tx
    T_cam_tag[1, 3] = ty
    T_cam_tag[2, 3] = tz

    # Invert the transform → camera  in TAG frame
    T_tag_cam = tf.inverse_matrix(T_cam_tag)

    # Extract translation
    inv_t = T_tag_cam[:3, 3]

    # Extract rotation quaternion
    inv_q = tf.quaternion_from_matrix(T_tag_cam)

    # Build ROS Pose message
    cam_pose = Pose()
    cam_pose.position.x = inv_t[0]
    cam_pose.position.y = inv_t[1]
    cam_pose.position.z = inv_t[2]

    cam_pose.orientation.x = inv_q[0]
    cam_pose.orientation.y = inv_q[1]
    cam_pose.orientation.z = inv_q[2]
    cam_pose.orientation.w = inv_q[3]

    print("Publishing CAMERA pose w.r.t TAG:")
    print(cam_pose)

    camera_pose_pub.publish(cam_pose)

def main():
    rospy.init_node('camera_pose_publisher')
    print("Camera pose publisher running...")

    rospy.Subscriber("/tag_detections", AprilTagDetectionArray, callback)

    global camera_pose_pub
    camera_pose_pub = rospy.Publisher("/camera_pose", Pose, queue_size=10)

    rospy.spin()
if __name__ == "__main__":
    main()

