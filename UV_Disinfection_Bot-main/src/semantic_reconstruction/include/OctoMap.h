#include "common.h"

class OctoMap {
public:
    OctoMap(double resolution) : tree(resolution) {}

    void updateMap(const Eigen::Isometry3d pose, const pcl::PointCloud<pcl::PointXYZRGBA> currentCloud, bool bht);
    void octo2pcl(pcl::PointCloud<pcl::PointXYZ>::Ptr& pc, bool bfiltered);

    void pclEstimateNormal(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, pcl::PointCloud<pcl::PointNormal>::Ptr& normalCloud);

    //void pclNormalFilter(pcl::PointCloud<pcl::PointXYZI>::Ptr& inputCloud, pcl::PointCloud<pcl::Normal>::Ptr& normalCloud);


    // bool octoIsSpeckleNode(const octomap::ColorOcTree& tree, const octomap::OcTreeKey& key, int n=3);

    void saveMap();

    void printMapInfo();

    void savePointCloudToTxt(const pcl::PointCloud<pcl::PointXYZ>::Ptr& pc, const std::string& filename);

private:
    octomap::ColorOcTree tree; 
};