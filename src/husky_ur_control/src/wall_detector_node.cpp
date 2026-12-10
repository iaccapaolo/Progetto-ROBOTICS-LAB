// Markerless detection of the wall from the depth image of the wrist camera, with PCL (phase 6.3).
// Structure of the publisher/subscriber nodes of the course package ros2_package.
//
// Point cloud from the depth image, moved into the reference frame of the arm, floor removed (band of heights),
// down-sampled (VoxelGrid), split into objects (Euclidean clustering). Two checks for each object:
// - from afar (travel pose, camera looking ahead): the whole object stands on the floor, its highest point is at
//   the height of the wall, its horizontal size is not above that of the wall, and most of its points are red in
//   the colour image (phase 6.4: the removable walls are red, the walls of the building are not); its position
//   is published on wall_detector/far, to tell that the obstacle ahead is the wall;
// - from above (observation pose): the horizontal plane of its top (RANSAC) and the oriented bounding box of the
//   top (principal axes of its horizontal coordinates) give centre, sizes and direction; the object whose top is
//   0.40 x 0.10 m at 0.35 m above the floor is the wall. Its pose is published as the ArUco one: PoseStamped in arm_base_link, at the
//   height of the grasp plate.

#include <algorithm>
#include <cmath>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Eigenvalues>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "geometry_msgs/msg/pose_array.hpp"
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
#include <pcl/filters/voxel_grid.h>
#include <pcl/search/kdtree.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/console/print.h>

using std::placeholders::_1;
// Point of the cloud: position, and in the intensity 1 if its pixel is red, 0 if not. The VoxelGrid averages the
// intensity of the points of a cell, so the mean intensity of an object is the fraction of its points that are red
using Point = pcl::PointXYZI;
using Cloud = pcl::PointCloud<Point>;

class WallDetectorNode : public rclcpp::Node
{
public:
  WallDetectorNode()
  : Node("wall_detector_node")
  {
    reference_frame_ = this->declare_parameter("reference_frame", std::string("arm_base_link"));  // frame of the pose
    floor_frame_ = this->declare_parameter("floor_frame", std::string("base_footprint"));  // on the ground
    stride_ = this->declare_parameter("stride", 1);                   // one pixel every stride, in u and v (320 x 240
                                                                      // image: the same points as 640 x 480 with 2)
    leaf_size_ = this->declare_parameter("leaf_size", 0.005);         // m, cell of the VoxelGrid
    min_height_ = this->declare_parameter("min_height", 0.20);        // m above the floor: lower points removed
    max_height_ = this->declare_parameter("max_height", 1.00);        // m above the floor
    cluster_tolerance_ = this->declare_parameter("cluster_tolerance", 0.03);  // m between points of one object
    min_points_ = this->declare_parameter("min_points", 50);          // points of an object and of its top
    plane_distance_ = this->declare_parameter("plane_distance", 0.01);  // m from the plane of the top (RANSAC)
    plane_angle_ = this->declare_parameter("plane_angle", 0.15);      // rad between the top normal and the vertical
    long_side_ = this->declare_parameter("long_side", 0.40);          // m, top of the wall
    short_side_ = this->declare_parameter("short_side", 0.10);        // m
    height_ = this->declare_parameter("height", 0.355);               // m, top of the grasp plate above the floor
    size_tolerance_ = this->declare_parameter("size_tolerance", 0.04);  // m, on sides and height
    // Colour of the removable walls (diffuse 0.7, 0.2, 0.1 in the model: hue 10 degrees, saturation 0.86)
    min_red_fraction_ = this->declare_parameter("min_red_fraction", 0.5);  // red points of a wall seen from afar
    red_hue_tolerance_ = this->declare_parameter("red_hue_tolerance", 25.0);  // degrees from pure red (hue 0)
    min_saturation_ = this->declare_parameter("min_saturation", 0.5);  // white, grey and black are not red
    min_value_ = this->declare_parameter("min_value", 0.15);           // brightness: too dark to tell the colour
    max_color_delay_ = this->declare_parameter("max_color_delay", 0.15);  // s between the colour and depth images

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
  
    // PCL prints an error when RANSAC finds no top (wall seen from afar, top edge-on): the node already checks the
    // result, so only the PCL messages that are always printed are kept
    pcl::console::setVerbosityLevel(pcl::console::L_ALWAYS);
    // Relative topic names, remapped by the launch file to the topics of the wrist camera
    info_subscription_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      "camera_info", 10, std::bind(&WallDetectorNode::info_callback, this, _1));
    // Colour images: the last few are kept, to find the one taken with each depth image
    color_subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
      "color_image", 1, std::bind(&WallDetectorNode::color_callback, this, _1));
    // Queue of one image: the newest one is processed and the older ones are dropped.
    depth_subscription_ = this->create_subscription<sensor_msgs::msg::Image>(
      "depth_image", 1, std::bind(&WallDetectorNode::depth_callback, this, _1));
    pose_publisher_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("wall_detector/pose", 10);
    // Walls seen from afar in one image: position and yaw, in the reference frame of the arm
    far_publisher_ = this->create_publisher<geometry_msgs::msg::PoseArray>("wall_detector/far", 10);
    // Top of the wall found, to be seen in RViz
    top_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("wall_detector/top", 10);

    RCLCPP_INFO(this->get_logger(),
      "Wall detection from the depth image (PCL): pose on wall_detector/pose, from afar on wall_detector/far");
  }

private:
  // Ray of a sampled pixel in the optical frame (z = 1): the point of the pixel is the ray scaled by its depth
  struct PixelRay
  {
    int u, v;
    float x, y, z;
  };

  // Intrinsic parameters of the camera (pinhole model), from camera_info. They do not change: the rays of the
  // sampled pixels are computed once, not at every image
  void info_callback(const sensor_msgs::msg::CameraInfo & msg)
  {
    if (camera_ready_) {
      return;
    }
    image_geometry::PinholeCameraModel camera_model;
    camera_model.fromCameraInfo(msg);
    fx_ = camera_model.fx();
    for (int v = 0; v < static_cast<int>(msg.height); v += stride_) {
      for (int u = 0; u < static_cast<int>(msg.width); u += stride_) {
        const cv::Point3d ray = camera_model.projectPixelTo3dRay(cv::Point2d(u, v));
        rays_.push_back({u, v, static_cast<float>(ray.x), static_cast<float>(ray.y), static_cast<float>(ray.z)});
      }
    }
    camera_ready_ = true;
  }

  void color_callback(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    colors_.push_back(msg);
    if (colors_.size() > 3) {
      colors_.pop_front();
    }
  }

  // Colour image taken with the depth image of stamp: the same stamp (the RGB-D camera renders both at once),
  // otherwise the closest one within max_color_delay; nullptr if there is none
  sensor_msgs::msg::Image::ConstSharedPtr color_for(const rclcpp::Time & stamp) const
  {
    sensor_msgs::msg::Image::ConstSharedPtr best;
    double best_delay = max_color_delay_;
    for (const auto & color : colors_) {
      const double delay = std::abs((rclcpp::Time(color->header.stamp) - stamp).seconds());
      if (delay <= best_delay) {
        best = color;
        best_delay = delay;
      }
    }
    return best;
  }

  // Is the colour red? Hue within red_hue_tolerance of red, saturated and bright enough. Hue and saturation do not
  // change with the light on the face (a face in shadow is darker, not less red)
  bool is_red(float r, float g, float b) const
  {
    const float high = std::max(r, std::max(g, b));
    const float low = std::min(r, std::min(g, b));
    if (high < min_value_ || high - low < min_saturation_ * high || r < high) {
      return false;
    }
    const float hue = 60.0f * (g - b) / (high - low);   // degrees, red is 0 (red is the largest component)
    return std::abs(hue) <= red_hue_tolerance_;
  }

  // Oriented bounding box of a cloud seen from above, along the principal axes of its horizontal coordinates
  // (eigenvectors of their 2 x 2 covariance): the major axis is along the long side. Used for the footprint of an
  // object (flattened on the floor) and for the top of the wall (a horizontal plane)
  struct Box
  {
    Eigen::Vector2f centre, major;
    float length, width;
  };

  static Box horizontal_box(const Cloud & cloud)
  {
    Eigen::Vector2f mean = Eigen::Vector2f::Zero();
    for (const auto & point : cloud.points) {
      mean += Eigen::Vector2f(point.x, point.y);
    }
    mean /= static_cast<float>(cloud.size());
    Eigen::Matrix2f covariance = Eigen::Matrix2f::Zero();
    for (const auto & point : cloud.points) {
      const Eigen::Vector2f d = Eigen::Vector2f(point.x, point.y) - mean;
      covariance += d * d.transpose();
    }
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix2f> solver(covariance);
    Box box;
    box.major = solver.eigenvectors().col(1);   // eigenvalues in increasing order
    const Eigen::Vector2f minor(-box.major.y(), box.major.x());
    float major_low = 0.0f, major_high = 0.0f, minor_low = 0.0f, minor_high = 0.0f;
    for (const auto & point : cloud.points) {
      const Eigen::Vector2f d = Eigen::Vector2f(point.x, point.y) - mean;
      major_low = std::min(major_low, d.dot(box.major));
      major_high = std::max(major_high, d.dot(box.major));
      minor_low = std::min(minor_low, d.dot(minor));
      minor_high = std::max(minor_high, d.dot(minor));
    }
    box.length = major_high - major_low;
    box.width = minor_high - minor_low;
    box.centre = mean + 0.5f * (major_low + major_high) * box.major + 0.5f * (minor_low + minor_high) * minor;
    return box;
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
    // Colour image of the same instant, of the same size as the depth image (pixels with the same u, v)
    auto color_msg = color_for(rclcpp::Time(msg->header.stamp));
    if (color_msg && (color_msg->width != msg->width || color_msg->height != msg->height)) {
      color_msg = nullptr;
    }
    if (!color_msg) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "No colour image for the depth image: no wall seen from afar in this image");
    }
    cv_bridge::CvImageConstPtr color = color_msg ? cv_bridge::toCvShare(color_msg, "rgb8") : nullptr;

    // 1-3. Point cloud in the reference frame of the arm, in one pass: the ray of each sampled pixel scaled by its
    //      depth (optical frame), moved by the camera pose, kept only between min_height and max_height above the
    //      floor (floor and low points removed), marked as red or not from the pixel of the colour image. The band is cut before the VoxelGrid: with the camera range of 10 m
    //      the whole cloud has too many cells of leaf_size to be indexed (more than 2^31), the band does not.
    //      Plain float operations, not Eigen: the package is built without optimisations, and Eigen products
    //      for each of the many pixels of an image are then slow enough to delay the wall pose
    cv_bridge::CvImageConstPtr depth = cv_bridge::toCvShare(msg, "32FC1");
    const Eigen::Matrix3f r = camera.linear().cast<float>();
    const Eigen::Vector3f t = camera.translation().cast<float>();
    const float r00 = r(0, 0), r01 = r(0, 1), r02 = r(0, 2), r10 = r(1, 0), r11 = r(1, 1), r12 = r(1, 2);
    const float r20 = r(2, 0), r21 = r(2, 1), r22 = r(2, 2), tx = t.x(), ty = t.y(), tz = t.z();
    const float z_low = floor_z + min_height_;
    const float z_high = floor_z + max_height_;
    Cloud::Ptr band(new Cloud);
    for (const auto & ray : rays_) {
      const float d = depth->image.ptr<float>(ray.v)[ray.u];
      if (std::isfinite(d) && d > 0.0f) {
        const float x = ray.x * d, y = ray.y * d, z = ray.z * d;
        const float pz = r20 * x + r21 * y + r22 * z + tz;
        if (pz >= z_low && pz <= z_high) {
          Point point;
          point.x = r00 * x + r01 * y + r02 * z + tx;
          point.y = r10 * x + r11 * y + r12 * z + ty;
          point.z = pz;
          point.intensity = 0.0f;
          if (color) {
            const cv::Vec3b & rgb = color->image.ptr<cv::Vec3b>(ray.v)[ray.u];
            point.intensity = is_red(rgb[0] / 255.0f, rgb[1] / 255.0f, rgb[2] / 255.0f) ? 1.0f : 0.0f;
          }
          band->push_back(point);
        }
      }
    }

    // 4. One point per cell of leaf_size
    Cloud::Ptr above(new Cloud);
    pcl::VoxelGrid<Point> voxel;
    voxel.setInputCloud(band);
    voxel.setLeafSize(leaf_size_, leaf_size_, leaf_size_);
    voxel.filter(*above);
    if (static_cast<int>(above->size()) < min_points_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Nothing above the floor");
      return;
    }

    // 5. Objects: groups of points closer than cluster_tolerance to each other
    pcl::search::KdTree<Point>::Ptr tree(new pcl::search::KdTree<Point>);
    tree->setInputCloud(above);
    std::vector<pcl::PointIndices> objects;
    pcl::EuclideanClusterExtraction<Point> clustering;
    clustering.setClusterTolerance(cluster_tolerance_);
    clustering.setMinClusterSize(min_points_);
    clustering.setMaxClusterSize(static_cast<int>(above->size()));
    clustering.setSearchMethod(tree);
    clustering.setInputCloud(above);
    clustering.extract(objects);

    geometry_msgs::msg::PoseArray far_walls;
    far_walls.header.stamp = msg->header.stamp;
    far_walls.header.frame_id = reference_frame_;
    for (const auto & indices : objects) {
      Cloud::Ptr object(new Cloud);
      pcl::copyPointCloud(*above, indices, *object);

      // 6. Check from afar, on the whole object: it stands on the floor (it reaches down to the cut at
      //    min_height), its highest point is at the height of the wall, it is at least as large in the image as
      //    the smallest face of the wall above the cut (short side x visible height) at its distance (pieces of
      //    other objects, left by occlusions or by the image border, are smaller; points per square metre: one per
      //    sampled pixel, at most one per VoxelGrid cell), its footprint is not larger than the top of the wall, and
      //    at least min_red_fraction of its points are red. The checks from the bounding box come first, the
      //    footprint and the colour only for the objects that pass them
      Point object_min, object_max;
      pcl::getMinMax3D(*object, object_min, object_max);
      const double object_top = object_max.z - floor_z;
      const double object_bottom = object_min.z - floor_z;
      const Eigen::Vector3d object_centre(0.5 * (object_min.x + object_max.x), 0.5 * (object_min.y + object_max.y),
        0.5 * (object_min.z + object_max.z));
      const double range = (object_centre - camera.translation()).norm();
      const double spacing = std::max(stride_ * range / fx_, leaf_size_);
      const double min_points_far = short_side_ * (height_ - min_height_) / (spacing * spacing);
      bool seen = std::abs(object_top - height_) <= size_tolerance_ &&
        object_bottom <= min_height_ + size_tolerance_ &&
        static_cast<double>(object->size()) >= min_points_far;
      double far_yaw = 0.0;
      if (seen) {
        // Footprint: oriented bounding box of the object flattened on the floor, so the check does not depend on the
        // yaw of the wall
        const Box footprint = horizontal_box(*object);
        seen = footprint.length <= long_side_ + size_tolerance_ && footprint.width <= short_side_ + size_tolerance_;
        far_yaw = wall_yaw(footprint.major);
      }
      double red_fraction = 0.0;
      if (seen) {
        for (const auto & point : object->points) {
          red_fraction += point.intensity;
        }
        red_fraction /= static_cast<double>(object->size());
        if (red_fraction < min_red_fraction_) {
          seen = false;
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "Object of the size of the wall at [%.2f, %.2f], but only %.0f%% of it is red: not a removable wall",
            object_centre.x(), object_centre.y(), 100.0 * red_fraction);
        }
      }
      if (seen) {
        geometry_msgs::msg::Pose far;
        far.position.x = object_centre.x();
        far.position.y = object_centre.y();
        far.position.z = object_max.z;
        far.orientation = yaw_to_quaternion(far_yaw);
        far_walls.poses.push_back(far);
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
          "Wall seen from afar at [%.2f, %.2f], yaw %.2f rad, %.2f m from the arm base (top at %.3f m, %zu points, "
          "at least %.0f, %.0f%% red)", far.position.x, far.position.y, far_yaw,
          std::hypot(far.position.x, far.position.y), object_top, object->size(), min_points_far,
          100.0 * red_fraction);
      }

      // 7. Top of the object: the horizontal plane (normal within plane_angle of the vertical), with RANSAC
      pcl::SACSegmentation<Point> ransac;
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

      // 8. Oriented bounding box of the top: centre, sides, direction of the long side
      const Box box = horizontal_box(*top);
      const double length = box.length;
      const double width = box.width;

      // 9. Height of the top: its highest point, the grasp plate
      Point min_pt, max_pt;
      pcl::getMinMax3D(*top, min_pt, max_pt);
      const double height = max_pt.z - floor_z;

      // 10. Is it the wall? Top of long_side x short_side at height above the floor
      if (std::abs(length - long_side_) > size_tolerance_ || std::abs(width - short_side_) > size_tolerance_ ||
        std::abs(height - height_) > size_tolerance_)
      {
        // From afar the top is seen nearly edge-on: it is the wall, but its top cannot be measured
        if (!seen) {
          RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
            "Object with a top of %.3f x %.3f m at %.3f m: not the wall, or seen only in part",
            length, width, height);
        }
        continue;
      }

      // Yaw of the wall from the long side of the top
      const double yaw = wall_yaw(box.major);

      geometry_msgs::msg::PoseStamped pose;
      pose.header.stamp = msg->header.stamp;
      pose.header.frame_id = reference_frame_;
      pose.pose.position.x = box.centre.x();
      pose.pose.position.y = box.centre.y();
      pose.pose.position.z = max_pt.z;
      pose.pose.orientation = yaw_to_quaternion(yaw);
      pose_publisher_->publish(pose);

      sensor_msgs::msg::PointCloud2 top_msg;
      pcl::toROSMsg(*top, top_msg);
      top_msg.header = pose.header;
      top_publisher_->publish(top_msg);

      RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "Wall at [%.4f, %.4f, %.4f], yaw %.3f rad, top %.3f x %.3f m at %.3f m (%zu objects, %zu top points)",
        box.centre.x(), box.centre.y(), max_pt.z, yaw, length, width, height, objects.size(), top->size());
      break;   // one wall under the gripper: the first object that passes the check
    }
    if (!far_walls.poses.empty()) {
      far_publisher_->publish(far_walls);
    }
  }

  // Yaw of the x axis of the wall, perpendicular to the long side (major axis of the top or of the
  // footprint); a rectangle is the same turned by pi, so the yaw is brought into (-pi/2, pi/2]
  static double wall_yaw(const Eigen::Vector2f & major)
  {
    double yaw = std::atan2(major.y(), major.x()) - M_PI / 2.0;
    yaw = std::atan2(std::sin(yaw), std::cos(yaw));
    if (yaw > M_PI / 2.0) {
      yaw -= M_PI;
    } else if (yaw <= -M_PI / 2.0) {
      yaw += M_PI;
    }
    return yaw;
  }

  static geometry_msgs::msg::Quaternion yaw_to_quaternion(double yaw)
  {
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    geometry_msgs::msg::Quaternion msg;
    msg.x = q.x();
    msg.y = q.y();
    msg.z = q.z();
    msg.w = q.w();
    return msg;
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
  double min_red_fraction_, red_hue_tolerance_, min_saturation_, min_value_, max_color_delay_;
  std::deque<sensor_msgs::msg::Image::ConstSharedPtr> colors_;   // last colour images

  std::vector<PixelRay> rays_;       // rays of the sampled pixels, from camera_info
  double fx_ = 0.0;                  // focal length in pixels
  bool camera_ready_ = false;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr color_subscription_, depth_subscription_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr far_publisher_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr top_publisher_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<WallDetectorNode>());
  rclcpp::shutdown();
  return 0;
}