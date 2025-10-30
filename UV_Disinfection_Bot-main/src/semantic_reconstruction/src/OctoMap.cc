#include "OctoMap.h"

void OctoMap::updateMap(const Eigen::Isometry3d pose, const pcl::PointCloud<pcl::PointXYZRGBA> currentCloud, bool bht) 
{
    pcl::PointCloud<pcl::PointXYZRGBA>::Ptr temp(new pcl::PointCloud<pcl::PointXYZRGBA>());
    pcl::transformPointCloud(currentCloud, *temp, pose.matrix());

    octomap::Pointcloud cloud_octo;
    for (auto p : temp->points)
        cloud_octo.push_back(p.x, p.y, p.z);

    tree.insertPointCloud(cloud_octo, octomap::point3d(pose(0,3), pose(1,3), pose(2,3)));

    if (bht == true) {
        for (auto p : temp->points)
            tree.integrateNodeColor(p.x, p.y, p.z, 255, 0, 0);
    } else {
        for (auto p : temp->points)
            tree.integrateNodeColor(p.x, p.y, p.z, 0, 0, 255);
    }
}

void OctoMap::octo2pcl(pcl::PointCloud<pcl::PointXYZ>::Ptr& pc, bool bfiltered)
{
    pc->clear(); 
    for (octomap::ColorOcTree::leaf_iterator it = tree.begin_leafs(), end = tree.end_leafs(); it != end; ++it) {
        pcl::PointXYZ octoCube;
        octoCube.x = it.getX();
        octoCube.y = it.getY();
        octoCube.z = it.getZ();

        if (tree.isNodeOccupied(*it)) {
            pc->points.push_back(octoCube);
        }
    }

    pc->width = pc->points.size();
    pc->height = 1;
    pc->is_dense = true;
    pc->header.frame_id = "hotspot"; 

    pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_filtered(new pcl::PointCloud<pcl::PointXYZ>());

    if(bfiltered == true){
        // 使用統計濾波器移除離群點
        pcl::StatisticalOutlierRemoval<pcl::PointXYZ> sor;
        sor.setInputCloud(pc);        
        sor.setMeanK(30);              
        sor.setStddevMulThresh(1.0);  
        sor.filter(*cloud_filtered);    
        *pc = *cloud_filtered;
    }else{
        // 使用半徑濾波器移除離群點
        pcl::RadiusOutlierRemoval<pcl::PointXYZ> ror;
        ror.setInputCloud(pc);             
        ror.setRadiusSearch(0.05);        
        ror.setMinNeighborsInRadius(10);   
        ror.filter(*cloud_filtered);   
        *pc = *cloud_filtered;
    }
}

void OctoMap::pclEstimateNormal(pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, pcl::PointCloud<pcl::PointNormal>::Ptr& normalCloud)
{
    if (cloud->points.empty()) {
        std::cerr << "Input cloud is empty!" << std::endl;
        return;
    }

    // Step 1: Estimate normals using MovingLeastSquares
    pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>());

    pcl::MovingLeastSquares<pcl::PointXYZ, pcl::PointNormal> mls;
    mls.setComputeNormals(true);
    mls.setInputCloud(cloud);
    mls.setPolynomialOrder(2);
    mls.setSearchMethod(tree);
    mls.setSearchRadius(0.1);
    mls.process(*normalCloud);

    // Step 2: Visualize the normals
    if (!normalCloud->points.empty()) {
        pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("Normal Cloud Viewer"));

        // Set background color
        viewer->setBackgroundColor(0, 0, 0);

        // Add the input cloud to the viewer
        pcl::visualization::PointCloudColorHandlerCustom<pcl::PointXYZ> cloudColor(cloud, 255, 255, 255);
        viewer->addPointCloud<pcl::PointXYZ>(cloud, cloudColor, "input cloud");

        // Add normals to the viewer
        viewer->addPointCloudNormals<pcl::PointNormal>(normalCloud, 1, 0.0, "normals");

        // Set rendering properties
        viewer->setPointCloudRenderingProperties(pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 2, "input cloud");
        viewer->initCameraParameters();

        // Start the visualizer
        while (!viewer->wasStopped()) {
            viewer->spinOnce(100);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    } else {
        std::cerr << "Normal cloud is empty after processing!" << std::endl;
    }
}


void OctoMap::saveMap() 
{
    tree.updateInnerOccupancy();
    tree.write( "./map.ot" );
    std::cout << "Map saved" << std::endl;
}

void OctoMap::printMapInfo() 
{
    std::cout << "OctoMap has " << tree.size() << " nodes." << std::endl;
}

void OctoMap::savePointCloudToTxt(const pcl::PointCloud<pcl::PointXYZ>::Ptr& pc, const std::string& filename)
{
    std::ofstream outFile(filename);
    pcl::PointCloud<pcl::PointXYZ>::Ptr downsampledCloud(new pcl::PointCloud<pcl::PointXYZ>());;
    pcl::VoxelGrid<pcl::PointXYZ> voxelGrid;
    voxelGrid.setInputCloud(pc);
    voxelGrid.setLeafSize(0.02, 0.02, 0.02);
    voxelGrid.filter(*downsampledCloud);

    if (!outFile.is_open()) {
        std::cerr << "Failed to open file: " << filename << std::endl;
        return;
    }

    for (const auto& point : downsampledCloud->points) {
        outFile << point.x << " " << point.y << " " << point.z << "\n";
    }

    outFile.close();
    std::cout << "Point cloud saved to " << filename << std::endl;
}
