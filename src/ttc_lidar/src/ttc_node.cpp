#include <cmath>
#include <limits>
#include <memory>
#include <mutex>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/search/kdtree.h>
#include <pcl_conversions/pcl_conversions.h>

using std::placeholders::_1;
using PointT = pcl::PointXYZ;
using CloudT = pcl::PointCloud<PointT>;

class TtcNode : public rclcpp::Node
{
public:
  TtcNode() : Node("ttc_node")
  {
    // Input point cloud topic and estimation frequency
    cloud_topic_ = declare_parameter<std::string>("cloud_topic", "/lidar3d_0/points");
    loop_hz_     = declare_parameter<double>("loop_hz", 100.0);
  // ROI limits
    min_range_   = declare_parameter<double>("min_range", 0.5);
    max_range_  = declare_parameter<double>("max_range", 25.0);
    corridor_y_  = declare_parameter<double>("corridor_y", 4.0);
    min_z_       = declare_parameter<double>("min_z", -0.8);
    max_z_       = declare_parameter<double>("max_z", 2.0);
  // Downsampling and clustering parameters
    voxel_leaf_  = declare_parameter<double>("voxel_leaf", 0.10);
    cluster_tol_ = declare_parameter<double>("cluster_tolerance", 0.5);
    min_cluster_ = declare_parameter<int>("min_cluster_size", 10);
    max_cluster_ = declare_parameter<int>("max_cluster_size", 10000);
    // TTC tracking parameters
    path_halfwidth_ = declare_parameter<double>("path_halfwidth", 1.2);
    min_closing_    = declare_parameter<double>("min_closing_speed", 0.05);
    gate_dist_      = declare_parameter<double>("track_gate", 2.0);
    ema_alpha_      = declare_parameter<double>("ema_alpha", 0.4);

     // Subscribe to incoming LiDAR point clouds
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      cloud_topic_, rclcpp::SensorDataQoS(),
      std::bind(&TtcNode::cloudCb, this, _1));
    // Publisher for RViz visualization
    marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/ttc/markers", 10);
    // Timer periodically runs TTC estimation
    const auto period = std::chrono::duration<double>(1.0 / loop_hz_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&TtcNode::estimate, this));

    RCLCPP_INFO(get_logger(), "ttc_node up. cloud='%s' loop=%.0f Hz",
                cloud_topic_.c_str(), loop_hz_);
  }

private:
 // Store the latest LiDAR scan received
  void cloudCb(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    latest_ = msg;
  }
// Measure actual estimation loop frequency
  void estimate()
  {
    ++loop_count_;
    const auto rnow = std::chrono::steady_clock::now();
    if (loop_t0_.time_since_epoch().count() == 0) loop_t0_ = rnow;
    const double rel = std::chrono::duration<double>(rnow - loop_t0_).count();
    if (rel >= 1.0) {
      RCLCPP_INFO(get_logger(), "estimation loop rate: %.1f Hz", loop_count_ / rel);
      loop_count_ = 0;
      loop_t0_ = rnow;
    }
// Retrieve the latest cloud
    sensor_msgs::msg::PointCloud2::SharedPtr msg;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      msg = latest_;
    }
    if (!msg) return;
    // Skip if this scan was already processed
    const double stamp = rclcpp::Time(msg->header.stamp).seconds();
    if (stamp == last_stamp_) return;
    // Convert ROS PointCloud2 to PCL format
    CloudT::Ptr cloud(new CloudT);
    pcl::fromROSMsg(*msg, *cloud);
    if (cloud->empty()) return;
    // Crop the cloud to the Region Of Interest
    CloudT::Ptr roi = cropROI(cloud);
    if (roi->size() < static_cast<size_t>(min_cluster_)) {
      report(msg->header, false, {}, 0, 0, 0);
      last_stamp_ = stamp;
      return;
    }

    //downsampling step
    CloudT::Ptr ds(new CloudT);
    pcl::VoxelGrid<PointT> vg;
    vg.setInputCloud(roi);
    vg.setLeafSize(voxel_leaf_, voxel_leaf_, voxel_leaf_);
    vg.filter(*ds);
    //KDTree
    std::vector<pcl::PointIndices> clusters;
    auto tree = std::make_shared<pcl::search::KdTree<PointT>>();
    tree->setInputCloud(ds);
    //clustering
    pcl::EuclideanClusterExtraction<PointT> ec;
    ec.setClusterTolerance(cluster_tol_);
    ec.setMinClusterSize(min_cluster_);
    ec.setMaxClusterSize(max_cluster_);
    ec.setSearchMethod(tree);
    ec.setInputCloud(ds);
    ec.extract(clusters);

    if (clusters.empty()) {
      report(msg->header, false, {}, 0, 0, 0);
      last_stamp_ = stamp;
      return;
    }


    //find the closest obstacle
    bool found = false;
    Eigen::Vector3f best_c(0, 0, 0);
    double best_range = std::numeric_limits<double>::max();
    // Compute centroid of every cluster
    for (const auto & idx : clusters) {
      Eigen::Vector3f c(0, 0, 0);
      for (int i : idx.indices) c += ds->points[i].getVector3fMap();
      // Compute centroid
      c /= static_cast<float>(idx.indices.size());
      // Distance from robot
      const double range = std::hypot(c.x(), c.y());
      // Check if obstacle lies inside driving corridor
      const bool in_path = std::abs(c.y()) <= path_halfwidth_ && c.x() > 0.0;
      // Keep the closest obstacle
      if (in_path && range < best_range) {
        best_range = range;
        best_c = c;
        found = true;
      }
    }
    // TTC Estimation
    bool closing = false;
    double closing_speed = 0.0, ttc = 0.0;

    if (found) {
      if (have_prev_) {
        const double dt = stamp - prev_stamp_;
        // Distance between current and previous centroid
        const double assoc = (best_c - prev_c_).norm();
        if (dt > 1e-4 && assoc < gate_dist_) {
           // Previous obstacle distance
          const double prev_range = std::hypot(prev_c_.x(), prev_c_.y());
          // Closing speed (positive if obstacle approaches)
          double raw = (prev_range - best_range) / dt;
          // Smooth speed estimate using EMA
          closing_speed = ema_init_ ? (ema_alpha_ * raw + (1 - ema_alpha_) * closing_speed_ema_) : raw;
          closing_speed_ema_ = closing_speed;
          ema_init_ = true;
          // Compute TTC only if approaching faster than threshold
          if (closing_speed > min_closing_) {
            closing = true;
            ttc = best_range / closing_speed;
          }
        }
      }
      prev_c_ = best_c;
      prev_stamp_ = stamp;
      have_prev_ = true;
    } else {
      have_prev_ = false;
      ema_init_ = false;
    }

    report(msg->header, found, best_c, best_range, closing_speed, ttc, closing);
    last_stamp_ = stamp;
  }
 // Crop point cloud to the region in front of the robot
  CloudT::Ptr cropROI(const CloudT::Ptr & in)
  {
    CloudT::Ptr a(new CloudT), b(new CloudT), c(new CloudT);
    pcl::PassThrough<PointT> pass;

    pass.setInputCloud(in);
    pass.setFilterFieldName("z");
    pass.setFilterLimits(min_z_, max_z_);
    pass.filter(*a);

    pass.setInputCloud(a);
    pass.setFilterFieldName("y");
    pass.setFilterLimits(-corridor_y_, corridor_y_);
    pass.filter(*b);

    pass.setInputCloud(b);
    pass.setFilterFieldName("x");
    pass.setFilterLimits(min_range_, max_range_);
    pass.filter(*c);
    return c;
  }
// Print TTC information and visualize detected obstacle
  void report(const std_msgs::msg::Header & hdr, bool found,
              const Eigen::Vector3f & c, double range,
              double closing_speed, double ttc, bool closing = false)
  {
    if (found && closing) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 200,
        "Obstacle detected - distance: %.2f m, closing speed: %.2f m/s, "
        "estimated TTC: %.1f s", range, closing_speed, ttc);
    } else if (found) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 200,
        "Obstacle at %.2f m, not on collision course - No collision risk", range);
    } else {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 200,
        "No obstacle in corridor - No collision risk");
    }

    visualization_msgs::msg::MarkerArray arr;

    visualization_msgs::msg::Marker sphere;
    sphere.header = hdr;
    sphere.ns = "ttc_obstacle";
    sphere.id = 0;
    sphere.type = visualization_msgs::msg::Marker::SPHERE;
    sphere.action = found ? visualization_msgs::msg::Marker::ADD
                          : visualization_msgs::msg::Marker::DELETE;
    if (found) {
      sphere.pose.position.x = c.x();
      sphere.pose.position.y = c.y();
      sphere.pose.position.z = c.z();
      sphere.pose.orientation.w = 1.0;
      sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.6;
      sphere.color.a = 0.9;
      sphere.color.r = closing ? 1.0 : 0.1;
      sphere.color.g = closing ? 0.1 : 1.0;
      sphere.color.b = 0.1;
    }
    arr.markers.push_back(sphere);

    visualization_msgs::msg::Marker text;
    text.header = hdr;
    text.ns = "ttc_text";
    text.id = 1;
    text.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    text.action = found ? visualization_msgs::msg::Marker::ADD
                        : visualization_msgs::msg::Marker::DELETE;
    if (found) {
      text.pose.position.x = c.x();
      text.pose.position.y = c.y();
      text.pose.position.z = c.z() + 0.8;
      text.pose.orientation.w = 1.0;
      text.scale.z = 0.4;
      text.color.a = 1.0;
      text.color.r = text.color.g = text.color.b = 1.0;
      char buf[128];
      if (closing)
        std::snprintf(buf, sizeof(buf), "TTC: %.1f s\n%.2f m", ttc, range);
      else
        std::snprintf(buf, sizeof(buf), "No risk\n%.2f m", range);
      text.text = buf;
    }
    arr.markers.push_back(text);

    marker_pub_->publish(arr);
  }

  std::string cloud_topic_;
  double loop_hz_, min_range_, max_range_, corridor_y_, min_z_, max_z_;
  double voxel_leaf_, cluster_tol_, path_halfwidth_, min_closing_, gate_dist_, ema_alpha_;
  int min_cluster_, max_cluster_;

  std::mutex mtx_;
  sensor_msgs::msg::PointCloud2::SharedPtr latest_;
  double last_stamp_{-1.0};

  bool have_prev_{false}, ema_init_{false};
  Eigen::Vector3f prev_c_{0, 0, 0};
  double prev_stamp_{0.0}, closing_speed_ema_{0.0};
  uint64_t loop_count_{0};
  std::chrono::steady_clock::time_point loop_t0_{};

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TtcNode>());
  rclcpp::shutdown();
  return 0;
}

