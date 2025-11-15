#include "ros/ros.h"
#include "std_msgs/String.h"
#include <ros/time.h>
#include <tf/transform_broadcaster.h>
#include <geometry_msgs/Twist.h>
#include <std_msgs/Int64MultiArray.h>
#include <std_msgs/Float32MultiArray.h>

#include "commen.h"

// std_msgs::Int64MultiArray counters;     // 编码器计数值
// std_msgs::Float32MultiArray omegas;     // 两个车轮的角速度
// std_msgs::Float32MultiArray omegas;     // 两个车轮的角速度

ros::Time last_time;

double x_last = 0.0;
double y_last = 0.0;
double theta_last = 0.0;

bool is_init = false;

void wheelOmegasCallback(const std_msgs::Float32MultiArray::ConstPtr& omegas)
{
    static tf::TransformBroadcaster broadcaster;         // TF广播器
    geometry_msgs::TransformStamped TF_odo2base;  // TF话题消息

    // calculate TF odom -> baselink
    ros::Time current_time = ros::Time::now();

    if (!is_init)
    {
        TF_odo2base.header.frame_id = "odom";
        TF_odo2base.child_frame_id = "base_link";
        TF_odo2base.header.stamp = current_time;
        TF_odo2base.transform.rotation.w =1;
        TF_odo2base.transform.rotation.x =0;
        TF_odo2base.transform.rotation.y =0;
        TF_odo2base.transform.rotation.z =0;

        is_init = true;
        ROS_INFO("init ok");
    }
    else
    {
        double dt = (current_time - last_time).toSec();
        double vl = omegas->data[0] * RADIUS;
        double vr = omegas->data[1] * RADIUS;
        double dtheta = (vr-vl)/WIDTH * dt;

        // pub  TF(odom --> base_link)
        TF_odo2base.header.frame_id = "odom";
        TF_odo2base.child_frame_id = "base_link";
        TF_odo2base.header.stamp = current_time;

        double theta = theta_last + dtheta;
        TF_odo2base.transform.rotation = tf::createQuaternionMsgFromRollPitchYaw(0.0, 0.0, theta);   //Quaternion

        double dx = (vr+vl)/2 * dt * cos(theta);
        double dy = (vr+vl)/2 * dt * sin(theta);
        TF_odo2base.transform.translation.x = x_last + dx;
        TF_odo2base.transform.translation.y = y_last + dy;

        ROS_INFO("theta: %f",theta);

        // update x y yaw
        x_last = TF_odo2base.transform.translation.x;
        y_last = TF_odo2base.transform.translation.y;
        theta_last = theta;
    }

    broadcaster.sendTransform(TF_odo2base); // pub TF    
    last_time = current_time;

}

int main(int argc, char **argv)
{

    ros::init(argc, argv, "bringup_base");

    ros::NodeHandle n;

    ros::Subscriber sub = n.subscribe("/wheel_omegas", 10, wheelOmegasCallback);

    ros::spin();


    return 0;
}