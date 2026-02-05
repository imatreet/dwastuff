#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/crop_box.h>

#include <Eigen/Core>
#include <functional>
#include <memory>
#include <limits>
#include <rclcpp/qos.hpp>


using std::placeholders::_1;

class MyNode : public rclcpp::Node
{
public:
  MyNode()
  : Node("points_filter_node")
  {
    rclcpp::QoS sensor_qos(5);          
    sensor_qos.best_effort();           
    sensor_qos.keep_last(5);          
    sensor_qos.durability_volatile();   

    subscription_ =
      this->create_subscription<sensor_msgs::msg::PointCloud2>(
        "/world/runway/model/wildthumper_4wd/link/depth_camera_link/sensor/rs_front/points",
        sensor_qos,
        std::bind(&MyNode::cloudCallback, this, _1)
      );

    cloud_publisher_ =
      this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "Filtered_points",
        sensor_qos
      );
  }

private:
  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    pcl::fromROSMsg(*msg, *cloud);

    auto cropped = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();

    pcl::CropBox<pcl::PointXYZ> crop;
    crop.setInputCloud(cloud);

  

    crop.setMin(Eigen::Vector4f(
     -7.00f,   // X min left
     -0.25f,   // Y min up
      0.30f,   // Z min forward 
      1.0f
    ));

    crop.setMax(Eigen::Vector4f(
     7.00f,   // X max right
     1.50f,   // Y max down 
     6.0f,    // Z max forward 
     1.0f
    ));
    crop.filter(*cropped);

    sensor_msgs::msg::PointCloud2 output;
    pcl::toROSMsg(*cropped, output);

    output.header = msg->header;

    cloud_publisher_->publish(output);
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_publisher_;
  };
 
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MyNode>());
  rclcpp::shutdown();
  return 0;
}

