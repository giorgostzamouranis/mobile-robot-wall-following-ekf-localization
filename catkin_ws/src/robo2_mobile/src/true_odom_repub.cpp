#include <ros/ros.h>
#include <nav_msgs/Odometry.h>

ros::Publisher pub;
void cb(const nav_msgs::Odometry::ConstPtr& m) {
  nav_msgs::Odometry o = *m;
  o.header.frame_id = "odom";  // force the frame to "odom"
  pub.publish(o);
}

int main(int argc, char** argv) {
  ros::init(argc, argv, "true_odom_repub");
  ros::NodeHandle nh;
  pub = nh.advertise<nav_msgs::Odometry>("/true_odom", 10);
  ros::Subscriber sub = nh.subscribe("/mymobibot/odom", 10, cb);
  ros::spin();
  return 0;
}
