// Markerless detection of the wall from the depth image of the wrist camera, with PCL (phase 6.3).
// Structure of the publisher/subscriber nodes of the course package ros2_package.
//
// Point cloud from the depth image, moved into the reference frame of the arm; down-sampled (VoxelGrid), floor
// removed (PassThrough on the height), split into objects (Euclidean clustering). For each object, the horizontal
// plane of its top (RANSAC) and the oriented bounding box of the top (moment of inertia) give centre, sizes and
// direction; the object whose top is 0.40 x 0.10 m at 0.35 m above the floor is the wall. Its pose is published
// as the ArUco one: PoseStamped in arm_base_link, at the height of the grasp plate.

#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "cv_bridge/cv_bridge.h"
#include "image_geometry/pinhole_camera_model.h"
#include "tf2/exceptions.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_eigen/tf2_eigen.hpp"
#include "pcl_conversions/pcl_conversions.h"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/passthrough.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/features/moment_of_inertia_estimation.h>

using std::placeholders::_1;
using Cloud = pcl::PointCloud<pcl::PointXYZ>;

class WallDetectorNode : public rclcpp::Node
{
public:
  WallDetectorNode()
  : Node("wall_detector_node")
  {
    reference_frame_ = this->declare_parameter("reference_frame", std::string("arm_base_link"));  // frame of the pose
    floor_frame_ = this->declare_parameter("floor_frame", std::string("base_footprint"));  // on the ground
    stride_ = this->declare_parameter("stride", 2);                   // one pixel every stride, in u and v
    leaf_size_ = this->declare_parameter("leaf_size", 0.005);         // m, cell of the VoxelGrid
    min_height_ = this->declare_parameter("min_height", 0.20);        // m above the floor: lower points removed
    max_height_ = this->declare_parameter("max_height", 1.00);        // m above the floor
    cluster_tolerance_ = this->declare_parameter("cluster_tolerance", 0.03);  // m between points of one object
    min_points_ = this->declare_parameter("min_points", 100);         // points of an object and of its top
    plane_distance_ = this->declare_parameter("plane_distance", 0.01);  // m from the plane of the top (RANSAC)
    plane_angle_ = this->declare_parameter("plane_angle", 0.15);      // rad between the top normal and the vertical
    long_side_ = this->declare_parameter("long_side", 0.40);          // m, top of the wall
    short_side_ = this->declare_parameter("short_side", 0.10);        // m
    height_ = this->declare_parameter("height", 0.355);               // m, top of the grasp plate above the floor
    size_tolerance_ = this->declare_parameter("size_tolerance", 0.04);  // m, on sides and height

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Relative topic names, remapped by the launch file to the topics of the wrist camera
    info_subscription_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      "camera_info", 10, std::bind(&WallDetectorNode::info_callback, this, _1));
    // Queue of one image: the newest one is processed and the older ones are dropped.
    depth_subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
      "depth_image", 1, std::bind(&WallDetectorNode::depth_callback, this, _1));
    pose_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("wall_detector/pose", 10);
    // Top of the wall found, to be seen in RViz
    top_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("wall_detector/top", 10);

    RCLCPP_INFO(this->get_logger(), "Wall detection from the depth image (PCL), pose on wall_detector/pose");
  }

private:
  // Intrinsic parameters of the camera (pinhole model), from camera_info
  void info_callback(const sensor_msgs::msg::CameraInfo & msg)
  {
    camera_model_.fromCameraInfo(msg);
    camera_ready_ = true;
  }

  void depth_callback(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    if (!camera_ready_) {
      return;
    }
    // Pose of the camera (optical frame) and of the floor in the reference frame of the arm
    Eigen::Isometry3d camera, floor;
    if (!lookup_pose(reference_frame_, msg->header.frame_id, camera) ||
      !lookup_pose(reference_frame_, floor_frame_, floor))
    {
      return;
    }
    const double floor_z = floor.translation().z();

    // 1. Point cloud in the optical frame: the ray of each pixel (z = 1) scaled by its depth
    cv_bridge::CvImageConstPtr depth = cv_bridge::toCvShare(msg, "32FC1");
    Cloud::Ptr cloud(new Cloud);
    for (int v = 0; v < depth->image.rows; v += stride_) {
      for (int u = 0; u < depth->image.cols; u += stride_) {
        const float d = depth->image.at<float>(v, u);
        if (std::isfinite(d) && d > 0.0f) {
          const cv::Point3d ray = camera_model_.projectPixelTo3dRay(cv::Point2d(u, v));
          cloud->push_back(pcl::PointXYZ(ray.x * d, ray.y * d, d));
        }
      }
    }

    // 2. Into the reference frame of the arm
    Cloud::Ptr cloud_arm(new Cloud);
    pcl::transformPointCloud(*cloud, *cloud_arm, camera.matrix().cast<float>());

    // 3. One point per cell of leaf_size
    Cloud::Ptr down(new Cloud);
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(cloud_arm);
    voxel.setLeafSize(leaf_size_, leaf_size_, leaf_size_);
    voxel.filter(*down);

    // 4. Floor and low points removed: only the points between min_height and max_height above the floor
    Cloud::Ptr above(new Cloud);
    pcl::PassThrough<pcl::PointXYZ> pass;
    pass.setInputCloud(down);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(floor_z + min_height_, floor_z + max_height_);
    pass.filter(*above);
    if (static_cast<int>(above->size()) < min_points_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Nothing above the floor");
      return;
    }

    // 5. Objects: groups of points closer than cluster_tolerance to each other
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>);
    tree->setInputCloud(above);
    std::vector<pcl::PointIndices> objects;
    pcl::EuclideanClusterExtraction<pcl::PointXYZ> clustering;
    clustering.setClusterTolerance(cluster_tolerance_);
    clustering.setMinClusterSize(min_points_);
    clustering.setMaxClusterSize(static_cast<int>(above->size()));
    clustering.setSearchMethod(tree);
    clustering.setInputCloud(above);
    clustering.extract(objects);

    for (const auto & indices : objects) {
      Cloud::Ptr object(new Cloud);
      pcl::copyPointCloud(*above, indices, *object);

      // 6. Top of the object: the horizontal plane (normal within plane_angle of the vertical), with RANSAC
      pcl::SACSegmentation<pcl::PointXYZ> ransac;
      ransac.setOptimizeCoefficients(true);
      ransac.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
      ransac.setMethodType(pcl::SAC_RANSAC);
      ransac.setAxis(Eigen::Vector3f::UnitZ());
      ransac.setEpsAngle(plane_angle_);
      ransac.setDistanceThreshold(plane_distance_);
      ransac.setInputCloud(object);
      pcl::PointIndices top_indices;
      pcl::ModelCoefficients plane;
      ransac.segment(top_indices, plane);
      if (static_cast<int>(top_indices.indices.size()) < min_points_) {
        continue;
      }
      Cloud::Ptr top(new Cloud);
      pcl::copyPointCloud(*object, top_indices, *top);

      // 7. Oriented bounding box of the top: x axis along the major eigenvector, y along the middle one
      pcl::MomentOfInertiaEstimation<pcl::PointXYZ> moment;
      moment.setInputCloud(top);
      moment.compute();
      pcl::PointXYZ min_obb, max_obb, centre;
      Eigen::Matrix3f rotation;
      moment.getOBB(min_obb, max_obb, centre, rotation);
      Eigen::Vector3f major, middle, minor;
      moment.getEigenVectors(major, middle, minor);
      const double length = max_obb.x - min_obb.x;
      const double width = max_obb.y - min_obb.y;

      // 8. Height of the top: its highest point, the grasp plate
      pcl::PointXYZ min_pt, max_pt;
      pcl::getMinMax3D(*top, min_pt, max_pt);
      const double height = max_pt.z - floor_z;

      // 9. Is it the wall? Top of long_side x short_side at height above the floor
      if (std::abs(length - long_side_) > size_tolerance_ || std::abs(width - short_side_) > size_tolerance_ ||
        std::abs(height - height_) > size_tolerance_)
      {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
          "Object with a top of %.3f x %.3f m at %.3f m: not the wall, or seen only in part", length, width, height);
        continue;
      }

      // Yaw of the x axis of the wall, perpendicular to the long side (major eigenvector); a rectangle is the same
      // turned by pi, so the yaw is brought into (-pi/2, pi/2]
      double yaw = std::atan2(major.y(), major.x()) - M_PI / 2.0;
      yaw = std::atan2(std::sin(yaw), std::cos(yaw));
      if (yaw > M_PI / 2.0) {
        yaw -= M_PI;
      } else if (yaw <= -M_PI / 2.0) {
        yaw += M_PI;
      }

      geometry_msgs::msg::PoseStamped pose;
      pose.header.stamp = msg->header.stamp;
      pose.header.frame_id = reference_frame_;
      pose.pose.position.x = centre.x;
      pose.pose.position.y = centre.y;
      pose.pose.position.z = max_pt.z;
      tf2::Quaternion q;
      q.setRPY(0.0, 0.0, yaw);
      pose.pose.orientation.x = q.x();
      pose.pose.orientation.y = q.y();
      pose.pose.orientation.z = q.z();
      pose.pose.orientation.w = q.w();
      pose_publisher_->publish(pose);

      sensor_msgs::msg::PointCloud2 top_msg;
      pcl::toROSMsg(*top, top_msg);
      top_msg.header = pose.header;
      top_publisher_->publish(top_msg);

      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "Wall at [%.4f, %.4f, %.4f], yaw %.3f rad, top %.3f x %.3f m at %.3f m (%zu objects, %zu top points)",
        centre.x, centre.y, max_pt.z, yaw, length, width, height, objects.size(), top->size());
      return;   // one wall: the first object that passes the check
    }
  }

  // Pose of `child` in `parent` from TF; false, with a warning, if it is not available
  bool lookup_pose(const std::string & parent, const std::string & child, Eigen::Isometry3d & pose)
  {
    try {
      pose = tf2::transformToEigen(tf_buffer_->lookupTransform(parent, child, tf2::TimePointZero));
      return true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "Pose of %s in %s not available: %s", child.c_str(), parent.c_str(), ex.what());
      return false;
    }
  }

  std::string reference_frame_, floor_frame_;
  int stride_, min_points_;
  double leaf_size_, min_height_, max_height_, cluster_tolerance_;
  double plane_distance_, plane_angle_, long_side_, short_side_, height_, size_tolerance_;

  image_geometry::PinholeCameraModel camera_model_;
  bool camera_ready_ = false;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr depth_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr top_publisher_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WallDetectorNode>());
  rclcpp::shutdown();
  return 0;
}