#include "UVPathPlanning.h"

/*
* ******************* path planning function *********************
*/

void UVPathPlanning::chairPlanning(pcl::PointCloud<pcl::PointNormal>::Ptr& normalCloud, std::vector<int>& minimumDosages) 
{
    std::cout << "Input normalCloud size: " << normalCloud->size() << std::endl;
    std::cout << "Input minimumDosages size: " << minimumDosages.size() << std::endl;
    std::cout << "ChairPlanning" << std::endl;

    /* 
    * first step: generate manipulator's trajectory
    */

    // Divide in two sections
    pcl::PointCloud<pcl::PointNormal>::Ptr cnSection1(new pcl::PointCloud<pcl::PointNormal>());
    //pcl::PointCloud<pcl::PointNormal>::Ptr cnSection2(new pcl::PointCloud<pcl::PointNormal>());

    // the trajectory's search boundary
    //std::vector<float> boundary = {minY + 0.15f, maxY - 0.15f};
    std::vector<float> boundary = {(minY + maxY) / 2};
    // searching range
    float range = 0.01f;

    for (const auto& cloud : normalCloud->points) {
        if (cloud.y > boundary[0] - range && cloud.y < boundary[0] + range)
            cnSection1->push_back(cloud);
        //if (cloud.y > boundary[1] - range && cloud.y < boundary[1] + range)
        //   cnSection2->push_back(cloud);
    }

    // regenerate normal
    pcl::PointXYZ targetpoint1 = getNormalTargetChair(cnSection1);
    //pcl::PointXYZ targetpoint2 = getNormalTargetChair(cnSection2);
    // targetpoint1.x -= 0.2;
    // targetpoint2.x -= 0.2;

    regenerateNormal(cnSection1, targetpoint1);
    //regenerateNormal(cnSection2, targetpoint2);

    // downsample
    downsamplePointCloud(cnSection1, 0.15f);
    //downsamplePointCloud(cnSection2, 0.15f);

    // shift upward towards the normal direction
    float shiftDistance = 0.35f;
    auto shiftPointCloud = [shiftDistance](pcl::PointCloud<pcl::PointNormal>::Ptr& cloud) {
        for(auto& point: cloud->points) {
            point.x += point.normal_x * shiftDistance;
            point.y += point.normal_y * shiftDistance;
            point.z += point.normal_z * shiftDistance;
        }
    };

    shiftPointCloud(cnSection1);
    //shiftPointCloud(cnSection2);

    if (bVisual) {
        // Visualization
        pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("3D Viewer"));
        viewer->setBackgroundColor(0, 0, 0);

        // Visualize sections with different colors
        pcl::visualization::PointCloudColorHandlerCustom<pcl::PointNormal> color1(cnSection1, 255, 0, 0); // Red
        viewer->addPointCloud<pcl::PointNormal>(cnSection1, color1, "section1");

        //pcl::visualization::PointCloudColorHandlerCustom<pcl::PointNormal> color2(cnSection2, 0, 255, 0); // Green
        //viewer->addPointCloud<pcl::PointNormal>(cnSection2, color2, "section2");

        // Visualize normals
        float normal_scale = 0.02f; // Scale factor for normals

        // Add normals for section 1
        viewer->addPointCloudNormals<pcl::PointNormal, pcl::PointNormal>(cnSection1, cnSection1, 1, normal_scale, "normals_section1");

        // Add normals for section 2
        //viewer->addPointCloudNormals<pcl::PointNormal, pcl::PointNormal>(cnSection2, cnSection2, 1, normal_scale, "normals_section2");

        // viewer->addCoordinateSystem(1.0);
        viewer->initCameraParameters();

        while (!viewer->wasStopped()) {
            viewer->spinOnce(100);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    // path planning
    SortWayPoints(cnSection1, GetStartPoint(cnSection1, SearchDirection::Direction_maxZ), 0.2);
    //SortWayPoints(cnSection2, GetStartPoint(cnSection2, SearchDirection::Direction_minX), 0.2);

    /*
    * second step: optimization
    */

    // dosage & velocity optimization 1
    uv_trajectory = setTrajectory(cnSection1);
    surface_point_flag = setSurfacePointFlag(normalCloud, uv_trajectory, true);
    D_min_values = setDMinValues(minimumDosages, surface_point_flag);
    surface_points = setSurfacePoints(normalCloud, surface_point_flag);
    cnSection1_t = solve_optimization(uv_trajectory, D_min_values, surface_points);
    speed1 = getVelocity(cnSection1, cnSection1_t);

    // dosage & velocity optimization 2
    //uv_trajectory = setTrajectory(cnSection2);
    //surface_point_flag = setSurfacePointFlag(normalCloud, uv_trajectory, true);
    //D_min_values = setDMinValues(minimumDosages, surface_point_flag);
    //surface_points = setSurfacePoints(normalCloud, surface_point_flag);
    //cnSection2_t = solve_optimization(uv_trajectory, D_min_values, surface_points);
    //speed2 = getVelocity(cnSection2, cnSection2_t);

    // speed1 + speed2
    //total_speed.reserve(speed1.size() + speed2.size()); 
    //total_speed.insert(total_speed.end(), speed1.begin(), speed1.end());
    //total_speed.insert(total_speed.end(), speed2.begin(), speed2.end());

    // cnSection1 + cnSction2
    //cnSection1->insert(cnSection1->end(), cnSection2->begin(), cnSection2->end());

    if (bVisual==true){
        visualizePointCloudWithQuaternions(cnSection1);
    }

    // waypoints -> .txt file
    // savePathtoTxt(cnSection1, "sorted_path_with_normals1.txt");
    // savePathtoTxt(cnSection2, "sorted_path_with_normals2.txt");
    saveTrajectorytoTxt(cnSection1,speed1);
}


void UVPathPlanning::tablePlanning(pcl::PointCloud<pcl::PointNormal>::Ptr& normalCloud, std::vector<int>& minimumDosages) 
{
    // Divide into sections
    pcl::PointCloud<pcl::PointNormal>::Ptr cnSection1(new pcl::PointCloud<pcl::PointNormal>());
    float boundary = minX + 0.05;
    float range = 0.01f;

    for (const auto& cloud : normalCloud->points) {
        if (cloud.x > boundary - range && cloud.x < boundary + range)
            cnSection1->push_back(cloud);
    }

    // regenerate normal
    pcl::PointXYZ targetpoint1;
    targetpoint1.x = -1;
    targetpoint1.y = 0;
    targetpoint1.z = 1;
    regenerateNormal(cnSection1, targetpoint1);

    // downsample
    downsamplePointCloud(cnSection1, 0.1f);

    // shift upward towards the normal direction
    float shiftDistance = 0.3f;
    auto shiftPointCloud = [shiftDistance](pcl::PointCloud<pcl::PointNormal>::Ptr& cloud) {
        for(auto& point: cloud->points) {
            point.x += point.normal_x * shiftDistance;
            point.y += point.normal_y * shiftDistance;
            point.z += point.normal_z * shiftDistance;
        }
    };

    shiftPointCloud(cnSection1);

    if (bVisual=true) {
        // Visualization
        pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("3D Viewer"));
        viewer->setBackgroundColor(0, 0, 0);

        // Visualize sections with different colors
        pcl::visualization::PointCloudColorHandlerCustom<pcl::PointNormal> color1(cnSection1, 255, 0, 0); // Red
        viewer->addPointCloud<pcl::PointNormal>(cnSection1, color1, "section1");

        // Visualize normals
        float normal_scale = 0.02f; // Scale factor for normals

        // Add normals for section 1
        viewer->addPointCloudNormals<pcl::PointNormal, pcl::PointNormal>(cnSection1, cnSection1, 1, normal_scale, "normals_section1");

        // viewer->addCoordinateSystem(1.0);
        viewer->initCameraParameters();

        while (!viewer->wasStopped()) {
            viewer->spinOnce(100);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    // section1: path planning
    SortWayPoints(cnSection1, GetStartPoint(cnSection1, SearchDirection::Direction_maxY), 1);
    // section2: velocity planning
    

    // arrange path
    if (bVisual==true){
        visualizePointCloudWithQuaternions(cnSection1);
    }

    // dosage & velocity optimization 1
    uv_trajectory = setTrajectory(cnSection1);
    surface_point_flag = setSurfacePointFlag(normalCloud, uv_trajectory, true);
    D_min_values = setDMinValues(minimumDosages, surface_point_flag);
    surface_points = setSurfacePoints(normalCloud, surface_point_flag);
    cnSection1_t = solve_optimization(uv_trajectory, D_min_values, surface_points);
    speed1 = getVelocity(cnSection1, cnSection1_t);

    saveTrajectorytoTxt(cnSection1,speed1);

    // waypoints -> .txt file
    //savePathtoTxt(cnSection1, "sorted_path_with_normals1.txt");
}

void UVPathPlanning::bedPlanning(pcl::PointCloud<pcl::PointNormal>::Ptr& normalCloud, std::vector<int>& minimumDosages) 
{
    // Divide into sections
    pcl::PointCloud<pcl::PointNormal>::Ptr cnSection1(new pcl::PointCloud<pcl::PointNormal>());
    float boundary = minX + 0.1;
    float range = 0.01f;
        
    for (const auto& cloud : normalCloud->points) {
        float distance = std::sqrt(cloud.x * cloud.x + cloud.y * cloud.y);
        if (distance <= 0.7 + range && distance >= 0.7-range) {
            if (cloud.x  > minX + 0.2) {
                cnSection1->push_back(cloud);
            }  
        }
    }

    // regenerate normal
    pcl::PointXYZ targetpoint1;
    targetpoint1.x = 0.2;
    targetpoint1.y = 0;
    targetpoint1.z = 1;
    regenerateNormal(cnSection1, targetpoint1);

    // downsample
    downsamplePointCloud(cnSection1, 0.2f);

    // shift upward towards the normal direction
    float shiftDistance = 0.3f;
    auto shiftPointCloud = [shiftDistance](pcl::PointCloud<pcl::PointNormal>::Ptr& cloud) {
        for(auto& point: cloud->points) {
            point.x += point.normal_x * shiftDistance;
            point.y += point.normal_y * shiftDistance;
            point.z += point.normal_z * shiftDistance;
        }
    };

    shiftPointCloud(cnSection1);

    if (bVisual=true) {
        // Visualization
        pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("3D Viewer"));
        viewer->setBackgroundColor(0, 0, 0);

        // Visualize sections with different colors
        pcl::visualization::PointCloudColorHandlerCustom<pcl::PointNormal> color1(cnSection1, 255, 0, 0); // Red
        viewer->addPointCloud<pcl::PointNormal>(cnSection1, color1, "section1");

        // Visualize normals
        float normal_scale = 0.02f; // Scale factor for normals

        // Add normals for section 1
        viewer->addPointCloudNormals<pcl::PointNormal, pcl::PointNormal>(cnSection1, cnSection1, 1, normal_scale, "normals_section1");

        // viewer->addCoordinateSystem(1.0);
        viewer->initCameraParameters();

        while (!viewer->wasStopped()) {
            viewer->spinOnce(100);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    // section1: path planning
    SortWayPoints(cnSection1, GetStartPoint(cnSection1, SearchDirection::Direction_minY), 0.25);
    // section2: velocity planning
    

    // arrange path
    if (bVisual==true){
        visualizePointCloudWithQuaternions(cnSection1);
    }

    // dosage & velocity optimization 1
    uv_trajectory = setTrajectory(cnSection1);
    surface_point_flag = setSurfacePointFlag(normalCloud, uv_trajectory, true);
    D_min_values = setDMinValues(minimumDosages, surface_point_flag);
    surface_points = setSurfacePoints(normalCloud, surface_point_flag);
    cnSection1_t = solve_optimization(uv_trajectory, D_min_values, surface_points);
    speed1 = getVelocity(cnSection1, cnSection1_t);

    saveTrajectorytoTxt(cnSection1,speed1);

    // waypoints -> .txt file
    savePathtoTxt(cnSection1, "sorted_path_with_normals1.txt");
}

void UVPathPlanning::sinkPlanning(pcl::PointCloud<pcl::PointNormal>::Ptr& normalCloud, std::vector<int>& minimumDosages) 
{
    // Divide into sections
    pcl::PointCloud<pcl::PointNormal>::Ptr cnSection1(new pcl::PointCloud<pcl::PointNormal>());
    float boundary = minX + 0.05;
    float range = 0.01f;

    for (const auto& cloud : normalCloud->points) {
        if (cloud.x > boundary - range && cloud.x < boundary + range)
            cnSection1->push_back(cloud);
    }

    // regenerate normal
    pcl::PointXYZ targetpoint1;
    targetpoint1.x = -1;
    targetpoint1.y = 0;
    targetpoint1.z = 1;
    regenerateNormal(cnSection1, targetpoint1);

    // downsample
    downsamplePointCloud(cnSection1, 0.1f);

    // shift upward towards the normal direction
    float shiftDistance = 0.3f;
    auto shiftPointCloud = [shiftDistance](pcl::PointCloud<pcl::PointNormal>::Ptr& cloud) {
        for(auto& point: cloud->points) {
            point.x += point.normal_x * shiftDistance;
            point.y += point.normal_y * shiftDistance;
            point.z += point.normal_z * shiftDistance;
        }
    };

    shiftPointCloud(cnSection1);

    if (bVisual=true) {
        // Visualization
        pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("3D Viewer"));
        viewer->setBackgroundColor(0, 0, 0);

        // Visualize sections with different colors
        pcl::visualization::PointCloudColorHandlerCustom<pcl::PointNormal> color1(cnSection1, 255, 0, 0); // Red
        viewer->addPointCloud<pcl::PointNormal>(cnSection1, color1, "section1");

        // Visualize normals
        float normal_scale = 0.02f; // Scale factor for normals

        // Add normals for section 1
        viewer->addPointCloudNormals<pcl::PointNormal, pcl::PointNormal>(cnSection1, cnSection1, 1, normal_scale, "normals_section1");

        // viewer->addCoordinateSystem(1.0);
        viewer->initCameraParameters();

        while (!viewer->wasStopped()) {
            viewer->spinOnce(100);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    // section1: path planning
    SortWayPoints(cnSection1, GetStartPoint(cnSection1, SearchDirection::Direction_maxY), 1);
    // section2: velocity planning
    

    // arrange path
    if (bVisual==true){
        visualizePointCloudWithQuaternions(cnSection1);
    }

    // dosage & velocity optimization 1
    uv_trajectory = setTrajectory(cnSection1);
    surface_point_flag = setSurfacePointFlag(normalCloud, uv_trajectory, true);
    D_min_values = setDMinValues(minimumDosages, surface_point_flag);
    surface_points = setSurfacePoints(normalCloud, surface_point_flag);
    cnSection1_t = solve_optimization(uv_trajectory, D_min_values, surface_points);
    speed1 = getVelocity(cnSection1, cnSection1_t);

    saveTrajectorytoTxt(cnSection1,speed1);

    // waypoints -> .txt file
    //savePathtoTxt(cnSection1, "sorted_path_with_normals1.txt");
}

void UVPathPlanning::machinePlanning(pcl::PointCloud<pcl::PointNormal>::Ptr& normalCloud, std::vector<int>& minimumDosages) 
{
    // Divide into sections
    pcl::PointCloud<pcl::PointNormal>::Ptr cnSection1(new pcl::PointCloud<pcl::PointNormal>());
    float boundary = minZ + 0.1;
    float range = 0.01f;

    for (const auto& cloud : normalCloud->points) {
        if (cloud.z > boundary - range && cloud.z < boundary + range)
            cnSection1->push_back(cloud);
    }

    // regenerate normal
    pcl::PointXYZ targetpoint1;
    targetpoint1.x = -1;
    targetpoint1.y = 0;
    targetpoint1.z = 1;

    // mirror
    // pcl::PointCloud<pcl::PointNormal>::Ptr mirror(new pcl::PointCloud<pcl::PointNormal>());

    // for (const auto& point : cnSection1->points) {
    //     pcl::PointNormal mirrored_point;
    //     mirrored_point.x = point.x;
    //     mirrored_point.y = -point.y; // 反转 y 坐标
    //     mirrored_point.z = point.z;
    //     mirrored_point.normal_x = point.normal_x;
    //     mirrored_point.normal_y = -point.normal_y; // 法向量 y 方向也要取反
    //     mirrored_point.normal_z = point.normal_z;

    //     mirror->push_back(mirrored_point);
    // }

    // cnSection1->points.insert(cnSection1->points.end(), mirror->points.begin(), mirror->points.end());

    regenerateNormal(cnSection1, targetpoint1);

    // downsample
    downsamplePointCloud(cnSection1, 0.15f);

    // shift upward towards the normal direction
    float shiftDistance = 0.4f;
    auto shiftPointCloud = [shiftDistance](pcl::PointCloud<pcl::PointNormal>::Ptr& cloud) {
        for(auto& point: cloud->points) {
            point.x += point.normal_x * shiftDistance;
            point.y += point.normal_y * shiftDistance;
            point.z += point.normal_z * shiftDistance;
        }
    };

    shiftPointCloud(cnSection1);

    if (bVisual=true) {
        // Visualization
        pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("3D Viewer"));
        viewer->setBackgroundColor(0, 0, 0);

        // Visualize sections with different colors
        pcl::visualization::PointCloudColorHandlerCustom<pcl::PointNormal> color1(cnSection1, 255, 0, 0); // Red
        viewer->addPointCloud<pcl::PointNormal>(cnSection1, color1, "section1");

        // Visualize normals
        float normal_scale = 0.02f; // Scale factor for normals

        // Add normals for section 1
        viewer->addPointCloudNormals<pcl::PointNormal, pcl::PointNormal>(cnSection1, cnSection1, 1, normal_scale, "normals_section1");

        // viewer->addCoordinateSystem(1.0);
        viewer->initCameraParameters();

        while (!viewer->wasStopped()) {
            viewer->spinOnce(100);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    // section1: path planning
    SortWayPoints(cnSection1, GetStartPoint(cnSection1, SearchDirection::Direction_minY), 1);
    // section2: velocity planning
    

    // arrange path
    if (bVisual==true){
        visualizePointCloudWithQuaternions(cnSection1);
    }

    // dosage & velocity optimization 1
    uv_trajectory = setTrajectory(cnSection1);
    surface_point_flag = setSurfacePointFlag(normalCloud, uv_trajectory, true);
    D_min_values = setDMinValues(minimumDosages, surface_point_flag);
    surface_points = setSurfacePoints(normalCloud, surface_point_flag);
    cnSection1_t = solve_optimization(uv_trajectory, D_min_values, surface_points);
    speed1 = getVelocity(cnSection1, cnSection1_t);

    saveTrajectorytoTxt(cnSection1,speed1);

    // waypoints -> .txt file
    savePathtoTxt(cnSection1, "sorted_path_with_normals1.txt");
}

void UVPathPlanning::sideRailPlanning(pcl::PointCloud<pcl::PointNormal>::Ptr& normalCloud, std::vector<int>& minimumDosages) 
{   
    pcl::PointCloud<pcl::PointNormal>::Ptr newNormalCloud(new pcl::PointCloud<pcl::PointNormal>());
    float deleteBoundary = maxY - 0.1;
    for (const auto& cloud : normalCloud->points) {
        if (cloud.y > deleteBoundary) {
            newNormalCloud->push_back(cloud);
        }
    }

    std::cout << "fuck" << newNormalCloud->size() << std::endl;
    // 设置 minimumDosages 长度与 newNormalCloud 一致，所有值设为 250
    std::vector<int> miniDosages(newNormalCloud->size(), 250);

    // waypoint
    float maxx_z = 0;
    for (const auto& cloud : normalCloud->points) {
        if(cloud.z > maxx_z) {
            maxx_z = cloud.z;
        }
    }

    pcl::PointNormal point1;
    point1.x = -0.0;
    point1.y = maxY;
    point1.z = maxx_z-0.5;

    pcl::PointNormal point2;
    point2.x = -0.4;
    point2.y = maxY;
    point2.z = maxx_z-0.5;

    pcl::PointCloud<pcl::PointNormal>::Ptr cnSection1(new pcl::PointCloud<pcl::PointNormal>());
    cnSection1->push_back(point1);
    cnSection1->push_back(point2);

    // regenerate normal
    pcl::PointXYZ targetpoint1;
    targetpoint1.x = -0.2;
    targetpoint1.y = 0.2;
    targetpoint1.z = 0.7;
    regenerateNormal(cnSection1, targetpoint1);

    // downsample
    //downsamplePointCloud(cnSection1, 0.1f);

    // shift upward towards the normal direction
    float shiftDistance = 0.3f;
    auto shiftPointCloud = [shiftDistance](pcl::PointCloud<pcl::PointNormal>::Ptr& cloud) {
        for(auto& point: cloud->points) {
            point.x += point.normal_x * shiftDistance;
            point.y += point.normal_y * shiftDistance;
            point.z += point.normal_z * shiftDistance;
        }
    };

    shiftPointCloud(cnSection1);

    if (bVisual=true) {
        // Visualization
        pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("3D Viewer"));
        viewer->setBackgroundColor(0, 0, 0);

        // Visualize sections with different colors
        pcl::visualization::PointCloudColorHandlerCustom<pcl::PointNormal> color1(cnSection1, 255, 0, 0); // Red
        viewer->addPointCloud<pcl::PointNormal>(cnSection1, color1, "section1");

        // Visualize normals
        float normal_scale = 0.02f; // Scale factor for normals

        // Add normals for section 1
        viewer->addPointCloudNormals<pcl::PointNormal, pcl::PointNormal>(cnSection1, cnSection1, 1, normal_scale, "normals_section1");

        // viewer->addCoordinateSystem(1.0);
        viewer->initCameraParameters();

        while (!viewer->wasStopped()) {
            viewer->spinOnce(100);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }

    // section1: path planning
    SortWayPoints(cnSection1, GetStartPoint(cnSection1, SearchDirection::Direction_minX), 1);
    // section2: velocity planning
    

    // arrange path
    if (bVisual==true){
        visualizePointCloudWithQuaternions(cnSection1);
    }

    // dosage & velocity optimization 1
    uv_trajectory = setTrajectory(cnSection1);
    surface_point_flag = setSurfacePointFlag(newNormalCloud, uv_trajectory, false);
    D_min_values = setDMinValues(miniDosages, surface_point_flag);
    surface_points = setSurfacePoints(newNormalCloud, surface_point_flag);
    cnSection1_t = solve_optimization(uv_trajectory, D_min_values, surface_points);
    speed1 = getVelocity(cnSection1, cnSection1_t);

    saveTrajectorytoTxt(cnSection1,speed1);

    // waypoints -> .txt file
    //savePathtoTxt(cnSection1, "sorted_path_with_normals1.txt");
}

/*
* ******************* function *********************
*/

void UVPathPlanning::downsamplePointCloud(pcl::PointCloud<pcl::PointNormal>::Ptr& inputCloud, float leafSize) 
{
    pcl::PointCloud<pcl::PointNormal>::Ptr downsampleCloud(new pcl::PointCloud<pcl::PointNormal>());
    pcl::VoxelGrid<pcl::PointNormal> voxelGrid;
    voxelGrid.setInputCloud(inputCloud);
    voxelGrid.setLeafSize(leafSize, leafSize, leafSize);
    voxelGrid.filter(*downsampleCloud);
    inputCloud.swap(downsampleCloud); 
}

void UVPathPlanning::regenerateNormal(pcl::PointCloud<pcl::PointNormal>::Ptr& cloud, pcl::PointXYZ targetpoint)
{
    if (cloud->points.empty()) {
        std::cerr << "Input cloud is empty!" << std::endl;
        return;
    }

    for (auto& point : cloud->points) {
        Eigen::Vector3f direction(targetpoint.x - point.x,
                                  targetpoint.y - point.y,
                                  targetpoint.z - point.z);

        direction.normalize();

        point.normal_x = direction.x();
        point.normal_y = direction.y();
        point.normal_z = direction.z();
    }
}

pcl::PointXYZ UVPathPlanning::getNormalTargetChair(const pcl::PointCloud<pcl::PointNormal>::Ptr cloud)
{
    float min_x = std::numeric_limits<float>::max();
    float max_z = -std::numeric_limits<float>::max();
    float total_y = 0;
    for(const auto& point: cloud->points) {
        if(point.x < min_x)
            min_x = point.x;
    }
    
    for(const auto& point: cloud->points) {
        if(point.z > max_z)
            max_z = point.z;
    }

    for(const auto& point: cloud->points) {
        total_y += point.y;
    }

    float average_y = total_y / cloud->points.size();

    return pcl::PointXYZ(min_x-0.1, average_y, max_z+0.1);
}

void UVPathPlanning::getPointCloudBoundary(const pcl::PointCloud<pcl::PointNormal>::Ptr& pc)
{
    for(const auto& point: pc->points) {
        if(point.x < minX)
            minX = point.x;
    }

    for(const auto& point: pc->points) {
        if(point.y < minY)
            minY = point.y;
    }

    for(const auto& point: pc->points) {
        if(point.z < minZ)
            minZ = point.z;
    }

    for(const auto& point: pc->points) {
        if(point.x > maxX)
            maxX = point.x;
    }

    for(const auto& point: pc->points) {
        if(point.y > maxY)
            maxY = point.y;
    }

    for(const auto& point: pc->points) {
        if(point.z > maxZ)
            maxZ = point.z;
    }

    //std::cout << minX << " " << minY << " " << minZ << " " << maxX << " " << maxY << " " << maxZ << std::endl;
}

pcl::PointNormal UVPathPlanning::GetStartPoint(const pcl::PointCloud<pcl::PointNormal>::Ptr cloud, SearchDirection direction)
{
    pcl::PointNormal startPoint;

    switch (direction) {
        case Direction_maxX: {
            float max = -std::numeric_limits<float>::max();
            for (const auto& point : cloud->points) {
                if (point.x > max) {
                    max = point.x;
                    startPoint = point;
                }
            }
            break;
        }
        case Direction_minX: {
            float min = std::numeric_limits<float>::max();
            for (const auto& point : cloud->points) {
                if (point.x < min) {
                    min = point.x;
                    startPoint = point;
                }
            }
            break;
        }
        case Direction_maxY: {
            float max = -std::numeric_limits<float>::max();
            for (const auto& point : cloud->points) {
                if (point.y > max) {
                    max = point.y;
                    startPoint = point;
                }
            }
            break;
        }
        case Direction_minY: {
            float min = std::numeric_limits<float>::max();
            for (const auto& point : cloud->points) {
                if (point.y < min) {
                    min = point.y;
                    startPoint = point;
                }
            }
            break;
        }
        case Direction_maxZ: {
            float max = -std::numeric_limits<float>::max();
            for (const auto& point : cloud->points) {
                if (point.z > max) {
                    max = point.z;
                    startPoint = point;
                }
            }
            break;
        }
        case Direction_minZ: {
            float min = std::numeric_limits<float>::max();
            for (const auto& point : cloud->points) {
                if (point.z < min) {
                    min = point.z;
                    startPoint = point;
                }
            }
            break;
        }
        default:
            throw std::invalid_argument("Invalid SearchDirection");
    }

    return startPoint;
}


void UVPathPlanning::SortWayPoints(pcl::PointCloud<pcl::PointNormal>::Ptr cloud, pcl::PointNormal startPoint, float searchRange) 
{
    // initialize
    std::vector<PointWithSelectedFlag> pointsWithSelectedFlag;
    pcl::PointCloud<pcl::PointNormal>::Ptr sortedCloud(new pcl::PointCloud<pcl::PointNormal>());
    for (const auto& point : cloud->points) {
        if(point.x == startPoint.x && point.y == startPoint.y && point.z == startPoint.z){
            pointsWithSelectedFlag.push_back({point, true});
        }else{
            pointsWithSelectedFlag.push_back({point, false});
        }
    }

    pcl::PointNormal nowPoint = startPoint;
    sortedCloud->push_back(nowPoint);

    for (size_t i = 0; i < pointsWithSelectedFlag.size(); ++i) {
        float minDistance = std::numeric_limits<float>::max();
        int nearestIndex = -1;

        for (size_t j = 0; j < pointsWithSelectedFlag.size(); ++j) {
            if (!pointsWithSelectedFlag[j].selected) {
                float distance = std::sqrt(
                    std::pow(pointsWithSelectedFlag[j].point.x - nowPoint.x, 2) +
                    std::pow(pointsWithSelectedFlag[j].point.y - nowPoint.y, 2) +
                    std::pow(pointsWithSelectedFlag[j].point.z - nowPoint.z, 2));

                if (distance < minDistance && distance <= searchRange) {
                    minDistance = distance;
                    nearestIndex = j;
                }
            }
        }

        if (nearestIndex != -1) {
            pointsWithSelectedFlag[nearestIndex].selected = true; 
            nowPoint = pointsWithSelectedFlag[nearestIndex].point; 
            sortedCloud->push_back(nowPoint);
        } else {
            break;
        }
    }

    *cloud = *sortedCloud;
}


void UVPathPlanning::addWayPoint(const pcl::PointNormal point, const float velocity)
{
    // waypoints.x = point.x;
    // waypoints.y = point.y;
    // waypoints.z = point.z;
    // waypoint.roll = 0.0f;
    // waypoint.yaw = std::atan2(point.normal_y, poit.normal_z);
    // waypoint.pitch = std::asin(-point.normal_x);
    // waypoint.speed = 1;
    // trajectory.push_back(point);
}

void UVPathPlanning::displayAll()
{
    for (size_t i = 0; i < trajectory.size(); ++i) {
        cout << "Point " << i + 1 << ":\n";
        trajectory[i].display();
        cout << "---------------------" << endl;
    }
}

Eigen::Vector4d UVPathPlanning::normalToQuaternion(const pcl::PointNormal& trajectoryPoint)
{
    Eigen::Vector3d normal(trajectoryPoint.normal_x, trajectoryPoint.normal_y, trajectoryPoint.normal_z);

    // 歸一化並反向
    normal.normalize();
    normal = -normal;

    Eigen::Vector3d up(0, 0, 1);

    // 計算旋轉軸
    Eigen::Vector3d rotationAxis = up.cross(normal);

    // 處理平行或反平行的特殊情況
    if (rotationAxis.norm() < 1e-6) {
        rotationAxis = Eigen::Vector3d(1.0, 0.0, 0.0); // 任意選擇一個旋轉軸
    }
    rotationAxis.normalize();

    // 計算旋轉角度
    double rotationAngle = std::acos(up.dot(normal));

    // 構造旋轉四元數（世界座標的旋轉）
    Eigen::Quaterniond quaternion(Eigen::AngleAxisd(rotationAngle, rotationAxis));

    // 構造當前工具座標系下的 Z 軸旋轉（以工具 Z 軸旋轉 90 度）
    Eigen::Vector3d toolZ = quaternion * Eigen::Vector3d(0, 0, 1); // 當前工具座標的 Z 軸方向
    Eigen::Quaterniond zRotationInTool(Eigen::AngleAxisd(M_PI_2, toolZ)); // 工具 Z 軸的旋轉

    // 合併旋轉
    Eigen::Quaterniond finalQuaternion = zRotationInTool * quaternion;

    // 返回結果
    return Eigen::Vector4d(finalQuaternion.x(), finalQuaternion.y(), finalQuaternion.z(), finalQuaternion.w());
}



void UVPathPlanning::visualizePointCloudWithQuaternions(const pcl::PointCloud<pcl::PointNormal>::Ptr& cloudNormal)
{
    // 創建 PCL 可視化器
    pcl::visualization::PCLVisualizer::Ptr viewer(new pcl::visualization::PCLVisualizer("Point Cloud with Quaternions"));

    // 設置背景顏色為白色
    viewer->setBackgroundColor(1.0, 1.0, 1.0); // 白色背景

    // 添加點雲並設置為黑色
    pcl::visualization::PointCloudColorHandlerCustom<pcl::PointNormal> cloudColor(cloudNormal, 0, 0, 0); // 黑色點雲
    viewer->addPointCloud<pcl::PointNormal>(cloudNormal, cloudColor, "cloud");

    // 遍歷每個點，並添加姿態表示
    for (const auto& point : cloudNormal->points) {
        // 計算四元數
        Eigen::Vector4d quaternion = normalToQuaternion(point);

        // 將四元數轉換為旋轉矩陣
        Eigen::Quaterniond q(quaternion[3], quaternion[0], quaternion[1], quaternion[2]);
        Eigen::Matrix3d rotationMatrix = q.toRotationMatrix();

        // 定義工具座標的三個軸 (x, y, z)
        Eigen::Vector3d origin(point.x, point.y, point.z);
        Eigen::Vector3d x_axis = origin + rotationMatrix.col(0) * 0.2; // x 軸方向
        Eigen::Vector3d y_axis = origin + rotationMatrix.col(1) * 0.2; // y 軸方向
        Eigen::Vector3d z_axis = origin + rotationMatrix.col(2) * 0.2; // z 軸方向

        // 添加工具座標系的軸
        viewer->addArrow(pcl::PointXYZ(x_axis.x(), x_axis.y(), x_axis.z()), 
                         pcl::PointXYZ(origin.x(), origin.y(), origin.z()),
                         1.0, 0.0, 0.0, false, "x_axis_" + std::to_string(&point - &cloudNormal->points[0]));
        viewer->addArrow(pcl::PointXYZ(y_axis.x(), y_axis.y(), y_axis.z()), 
                         pcl::PointXYZ(origin.x(), origin.y(), origin.z()),
                         0.0, 1.0, 0.0, false, "y_axis_" + std::to_string(&point - &cloudNormal->points[0]));
        viewer->addArrow(pcl::PointXYZ(z_axis.x(), z_axis.y(), z_axis.z()), 
                         pcl::PointXYZ(origin.x(), origin.y(), origin.z()),
                         0.0, 0.0, 1.0, false, "z_axis_" + std::to_string(&point - &cloudNormal->points[0]));
    }

    // 設置視角和渲染參數
    viewer->addCoordinateSystem(0.5);
    viewer->initCameraParameters();

    // 運行可視化
    while (!viewer->wasStopped()) {
        viewer->spinOnce(100);
    }
}

void UVPathPlanning::savePathtoTxt(const pcl::PointCloud<pcl::PointNormal>::Ptr& cloudNormal, const std::string& filename)
{
    std::ofstream outFile(filename);
    if (!outFile.is_open()) {
        std::cerr << "Failed to open file: " << filename << std::endl;
        return;
    }

    for (const auto& point : cloudNormal->points) {
        Eigen::Vector4d quaternion = normalToQuaternion(point);
        outFile << point.x << " " << point.y << " " << point.z << " "
                << quaternion[0] << " " << quaternion[1] << " " << quaternion[2] << " " << quaternion[3] << " " << '0'<< "\n";
    }

    outFile.close();
    std::cout << "Sorted waypoints with normals saved to " << filename << " with "
              << cloudNormal->points.size() << " points." << std::endl;
}

void UVPathPlanning::saveTrajectorytoTxt(const pcl::PointCloud<pcl::PointNormal>::Ptr& cloudNormal, const std::vector<float> speed)
{
    std::string filename = "trajectory.txt";
    std::ofstream outFile(filename);
    if (!outFile.is_open()) {
        std::cerr << "Failed to open file: " << filename << std::endl;
        return;
    }

    int index = 0;
    for (const auto& point : cloudNormal->points) {
        Eigen::Vector4d quaternion = normalToQuaternion(point);
        outFile << point.x << " " << point.y << " " << point.z << " "
                << quaternion[0] << " " << quaternion[1] << " " << quaternion[2] << " " << quaternion[3] << " " << speed[index]<< "\n";
        
        index++;
    }

    outFile.close();
    std::cout << "Sorted waypoints with normals saved to " << filename << " with "
              << cloudNormal->points.size() << " points." << std::endl;
}

std::vector<int> UVPathPlanning::setMinDosage(pcl::PointCloud<pcl::PointNormal>::Ptr& GnormalCloud, pcl::PointCloud<pcl::PointNormal>::Ptr& HTnormalCloud) 
{
    size_t g_size = GnormalCloud->size();
    size_t ht_size = HTnormalCloud->size();

    std::vector<int> min_dosages(g_size + ht_size, 250);

    for (size_t i = g_size; i < g_size + ht_size; ++i) {
        min_dosages[i] = 500;
    }

    return min_dosages;
}

std::vector<std::vector<float>> UVPathPlanning::setTrajectory(pcl::PointCloud<pcl::PointNormal>::Ptr& section)
{
    std::vector<std::vector<float>> trajectory;

    for (const auto& point : section->points) {
        Eigen::Vector4d quaternion = normalToQuaternion(point);
        
        std::vector<float> waypoint = {
            point.x, point.y, point.z,
            static_cast<float>(quaternion[0]),
            static_cast<float>(quaternion[1]),
            static_cast<float>(quaternion[2]),
            static_cast<float>(quaternion[3])
        };

        trajectory.push_back(waypoint);
    }

    std::cout << "Number of trajectory points: " << trajectory.size() << std::endl;
    return trajectory;
}


std::vector<bool> UVPathPlanning::setSurfacePointFlag(pcl::PointCloud<pcl::PointNormal>::Ptr& normalCloud, std::vector<std::vector<float>>& uv_trajectory, bool vertical)
{
    std::vector<bool> bCandidates(normalCloud->size(), false);
    float range = 0.15;

    if (uv_trajectory.empty() || uv_trajectory[0].size() < 1) {
        return bCandidates; 
    }

    if (vertical) {
        float y = uv_trajectory[0][1];
        size_t index = 0;
        for (const auto& point : normalCloud->points) {
            if (std::abs(point.y - y) <= range) {
                bCandidates[index] = true;
            }
            ++index;
        }
    } else {
        float x = uv_trajectory[0][0];
        size_t index = 0;
        for (const auto& point : normalCloud->points) {
            if (std::abs(point.x - x) <= range) {
                bCandidates[index] = true;
            }
            ++index;
        }
    }

    return bCandidates;
}

std::vector<int> UVPathPlanning::setDMinValues(std::vector<int>& minimumDosages, std::vector<bool>& surface_point_flag)
{
    if (minimumDosages.size() != surface_point_flag.size()) {
        std::cout << "ERROR @ UVPathPlanning::setDMinValues " << std::endl;
        return {};
    }

    std::vector<int> D_mins;
    D_mins.reserve(surface_point_flag.size()); 

    for (size_t i = 0; i < surface_point_flag.size(); i++) {
        if (surface_point_flag[i]) {
            D_mins.push_back(minimumDosages[i]);
        }
    }
    
    std::cout << "Number of D_mins: " << D_mins.size() << std::endl;
    return D_mins;
}


std::vector<Eigen::Vector3d> UVPathPlanning::setSurfacePoints( pcl::PointCloud<pcl::PointNormal>::Ptr& normalCloud, std::vector<bool>& surface_point_flag)
{
    if (normalCloud->size() != surface_point_flag.size()) {
        return {}; 
    }

    std::vector<Eigen::Vector3d> surfaces;
    surfaces.reserve(surface_point_flag.size());

    for (size_t i = 0; i < normalCloud->size(); i++) {
        if (surface_point_flag[i]) {
            const auto& point = normalCloud->points[i];
            surfaces.push_back(Eigen::Vector3d(point.x, point.y, point.z));
        }
    }

    std::cout << "Number of furfaces: " << surfaces.size() << std::endl;
    return surfaces;
}

std::vector<float> UVPathPlanning::getVelocity(pcl::PointCloud<pcl::PointNormal>::Ptr& cnSection, std::vector<float>& cnSection_t) 
{
    std::vector<float> velocity;
    velocity.reserve(cnSection_t.size()); 

    for (size_t i = 0; i < cnSection->size() - 1; i++) {
        pcl::PointNormal nowpoint = (*cnSection)[i];
        pcl::PointNormal nextpoint = (*cnSection)[i + 1];

        float distance = std::sqrt(std::pow(nextpoint.x - nowpoint.x, 2) + std::pow(nextpoint.y - nowpoint.y, 2) + std::pow(nextpoint.z - nowpoint.z, 2));

        velocity.push_back(distance / cnSection_t[i]); 
    }

    velocity.push_back(1);

    std::cout << "Calculated Velocities:" << std::endl;
    for (size_t i = 0; i < velocity.size(); i++) {
        std::cout << "Segment " << i << ": Velocity = " << velocity[i] << " m/s" << std::endl;
    }

    return velocity;
}

/*
* ******************* optimization *********************
*/

double UVPathPlanning::dosage_rate(const Eigen::Matrix3d& Ruv, const Eigen::Vector3d& tuv, const Eigen::Vector3d& object_point) 
{
    Eigen::Vector3d Pobj = Ruv.transpose() * (object_point - tuv);

    double r_mid = std::sqrt(Pobj[1] * Pobj[1] + Pobj[2] * Pobj[2]);
    double r_up = std::sqrt((Pobj[1] - d) * (Pobj[1] - d) + Pobj[2] * Pobj[2]);
    double r_low = std::sqrt((Pobj[1] + d) * (Pobj[1] + d) + Pobj[2] * Pobj[2]);

    double Emid = P / (L * 4 * M_PI * r_mid) * 
        (std::atan((L / 2 - Pobj[0]) / r_mid) + std::atan((L / 2 + Pobj[0]) / r_mid));
    
    double Eup = P / (L * 4 * M_PI * r_up) * 
        (std::atan((L / 2 - Pobj[0]) / r_up) + std::atan((L / 2 + Pobj[0]) / r_up));

    double Elow = P / (L * 4 * M_PI * r_low) * 
        (std::atan((L / 2 - Pobj[0]) / r_low) + std::atan((L / 2 + Pobj[0]) / r_low));

    return alpha * (Emid + Eup + Elow);
}

std::vector<float> UVPathPlanning::solve_optimization(const std::vector<std::vector<float>>& uv_trajectory, const std::vector<int>& D_min_values, const std::vector<Eigen::Vector3d>& surface_points)
{
    float lambda_smooth = 0.5;
    float time = 0;
    std::vector<float> optimized_t;
    optimized_t.reserve(uv_trajectory.size() - 1);

    try {
        GRBEnv env = GRBEnv(true);
        env.set("LogFile", "gurobi.log");
        env.start();
        
        int N = uv_trajectory.size() - 1; // 軌跡點數 (優化變數數量)

        GRBModel model = GRBModel(env);

        // 變數：每段軌跡的時間 delta_t (>= 0.1)
        std::vector<GRBVar> delta_t(N);
        for (int i = 0; i < N; i++) {
            delta_t[i] = model.addVar(0.1, GRB_INFINITY, 0.0, GRB_CONTINUOUS);
        }

        // 目標函數：∑ delta_t[i] + λ * ∑ (delta_t[i+1] - delta_t[i])²
        GRBQuadExpr objective = 0;

        // 主要目標：最小化總時間
        for (int i = 0; i < N; i++) {
            objective += delta_t[i];
        }

        // 修正平滑項：lambda_smooth * Σ (delta_t[i+1] - delta_t[i])²
        for (int i = 0; i < N - 1; i++) {
            GRBLinExpr diff = delta_t[i+1] - delta_t[i]; // 正確使用 GRBLinExpr
            objective += lambda_smooth * diff * diff;    // 直接加到二次目標函數
        }

        model.setObjective(objective, GRB_MINIMIZE);

        // 劑量約束：確保所有表面點接收到的劑量 >= D_min_values
        for (size_t i = 0; i < surface_points.size(); i++) {
            GRBLinExpr total_dosage = 0;

            for (int j = 0; j < N; j++) {
                Eigen::Vector3d tuv(uv_trajectory[j][0], uv_trajectory[j][1], uv_trajectory[j][2]);
                Eigen::Quaterniond q(uv_trajectory[j][5], uv_trajectory[j][3], uv_trajectory[j][4], uv_trajectory[j][6]); // (w, x, y, z)
                Eigen::Matrix3d Ruv = q.toRotationMatrix();

                double E = dosage_rate(Ruv, tuv, surface_points[i]);
                total_dosage += E * delta_t[j];
            }

            model.addConstr(total_dosage >= D_min_values[i]);
        }

        // 求解
        model.optimize();

        // 儲存最佳 delta_t
        for (int i = 0; i < N; i++) {
            optimized_t.push_back(static_cast<float>(delta_t[i].get(GRB_DoubleAttr_X)));
            time += static_cast<float>(delta_t[i].get(GRB_DoubleAttr_X));
        }

    } catch (GRBException e) {
        std::cout << "Error code = " << e.getErrorCode() << std::endl;
        std::cout << e.getMessage() << std::endl;
    }

    std::cout << "total time = " << time << std::endl;

    return optimized_t;
}
