#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <chrono>
#include <iostream>
#include "astra_camera/point_cloud_proc/point_cloud_xyz.h"
using namespace std::chrono_literals;
class Generator : public rclcpp::Node {
 public:
  Generator():Node("synthetic_depth") {
    depth_ = create_publisher<sensor_msgs::msg::Image>("/camera/depth/image_raw", rclcpp::SensorDataQoS());
    info_ = create_publisher<sensor_msgs::msg::CameraInfo>("/camera/depth/camera_info", rclcpp::QoS(1).best_effort());
    timer_ = create_wall_timer(std::chrono::nanoseconds(66666667), [this] {
      auto stamp=now(); sensor_msgs::msg::Image im; im.header.stamp=stamp; im.header.frame_id="camera_depth_optical_frame";
      im.width=640; im.height=400; im.encoding="16UC1"; im.step=1280; im.data.resize(512000);
      for(size_t i=0;i<im.data.size();i+=2){im.data[i]=0xe8;im.data[i+1]=0x03;}
      sensor_msgs::msg::CameraInfo info; info.header=im.header; info.width=640; info.height=400;
      info.k={476.,0.,319.,0.,476.,196.,0.,0.,1.}; info.p={476.,0.,319.,0.,0.,476.,196.,0.,0.,0.,1.,0.};
      depth_->publish(im); info_->publish(info);
      std::cout<<"INPUT,"<<stamp.seconds()<<","<<im.data.size()<<std::endl;
    });
  }
 private:
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_;
  rclcpp::TimerBase::SharedPtr timer_;
};
class Sink : public rclcpp::Node {
 public:
  Sink():Node("xyz_cpp_sink") { sub_=create_subscription<sensor_msgs::msg::PointCloud2>("/camera/depth/points",rclcpp::SensorDataQoS(),[this](sensor_msgs::msg::PointCloud2::ConstSharedPtr m){
    std::cout<<"RECV,"<<now().nanoseconds()<<","<<m->header.stamp.sec<<","<<m->header.stamp.nanosec<<","<<m->point_step<<","<<m->row_step<<","<<m->data.size();
    for(const auto &f:m->fields) std::cout<<","<<f.name;
    std::cout<<std::endl;
  }); }
 private: rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
};
int main(int argc,char **argv){
  if(argc<2)return 2;
  std::string mode=argv[1]; rclcpp::init(0,nullptr);
  if(mode=="producer") rclcpp::spin(std::make_shared<Generator>());
  else if(mode=="sink") rclcpp::spin(std::make_shared<Sink>());
  else if(mode=="xyz") {rclcpp::NodeOptions o; o.arguments({"--ros-args","-r","__ns:=/camera"}); rclcpp::spin(std::make_shared<astra_camera::PointCloudXyzNode>(o));}
  rclcpp::shutdown();
}
