#include "common.h"

#include "OctoMap.h"
#include "DepthPreprocessing.h"
#include "UVPathPlanning.h"

std::mutex tf_mutex;
tf2_msgs::TFMessage::ConstPtr latest_tf_msg;

pcl::PointCloud<pcl::PointXYZRGBA> cloudG;
pcl::PointCloud<pcl::PointXYZRGBA> cloudHT;
Eigen::Isometry3d pose;

pcl::PointCloud<pcl::PointNormal>::Ptr objectNormalCloud(new pcl::PointCloud<pcl::PointNormal>());
pcl::PointCloud<pcl::PointXYZ>::Ptr objectCloud(new pcl::PointCloud<pcl::PointXYZ>());

pcl::PointCloud<pcl::PointNormal>::Ptr normalCloud(new pcl::PointCloud<pcl::PointNormal>());

pcl::PointCloud<pcl::PointXYZ>::Ptr Gcloud(new pcl::PointCloud<pcl::PointXYZ>());
pcl::PointCloud<pcl::PointNormal>::Ptr GnormalCloud(new pcl::PointCloud<pcl::PointNormal>());

pcl::PointCloud<pcl::PointXYZ>::Ptr HTcloud(new pcl::PointCloud<pcl::PointXYZ>());
pcl::PointCloud<pcl::PointNormal>::Ptr HTnormalCloud(new pcl::PointCloud<pcl::PointNormal>());

std::vector<int> minimumDosages;