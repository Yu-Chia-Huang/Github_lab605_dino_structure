#include"System.h"

void tfCallback(const tf2_msgs::TFMessage::ConstPtr& tf_msg) 
{
    std::lock_guard<std::mutex> lock(tf_mutex);
    latest_tf_msg = tf_msg;
}

void callback(const sensor_msgs::ImageConstPtr& depth_image_g, const sensor_msgs::ImageConstPtr& depth_image_ht) 
{
    cv_bridge::CvImageConstPtr cv_ptr_g;
    cv_bridge::CvImageConstPtr cv_ptr_ht;

    try {
        cv_ptr_g = cv_bridge::toCvShare(depth_image_g);
        cv_ptr_ht = cv_bridge::toCvShare(depth_image_ht, sensor_msgs::image_encodings::TYPE_16UC1);
    } catch (cv_bridge::Exception& e) {
        ROS_ERROR("cv_bridge exception: %s", e.what());
        return;
    }

    DepthPreprocessing dp;
    cloudG = dp.Depth2Cloud(cv_ptr_g->image, false);
    cloudHT = dp.Depth2Cloud(cv_ptr_ht->image, true);

    tf2_msgs::TFMessage::ConstPtr tf_msg;
    {
        std::lock_guard<std::mutex> lock(tf_mutex);
        if (latest_tf_msg) {
            tf_msg = latest_tf_msg; 
        }
    }

    if (tf_msg) {
        for (const auto& transform : tf_msg->transforms) {
            if (transform.header.frame_id == "tm_base_link" && transform.child_frame_id == "tm_tool0_controller") {
                const auto& translation = transform.transform.translation;
                const auto& rotation = transform.transform.rotation;

                Eigen::Quaterniond q(rotation.w, rotation.x, rotation.y, rotation.z);
                Eigen::Isometry3d T(q);
                T(0,3) = translation.x;
                T(1,3) = translation.y;
                T(2,3) = translation.z;

                pose = T;

                //ROS_INFO("Received transform:");
                //ROS_INFO("Translation: x=%.6f, y=%.6f, z=%.6f",translation.x, translation.y, translation.z);
                //ROS_INFO("Rotation (Quaternion): x=%.6f, y=%.6f, z=%.6f, w=%.6f",rotation.x, rotation.y, rotation.z, rotation.w);
            }
        }
    } else {
        ROS_WARN("No TF message available for current depth images.");
    }
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "depth_and_tf_subscriber");
    ros::NodeHandle nh;

    message_filters::Subscriber<sensor_msgs::Image> depth_image_g_sub(nh, "/hotspot_g_depth", 1);
    //message_filters::Subscriber<sensor_msgs::Image> depth_image_g_sub(nh, "/camera/aligned_depth_to_color/image_raw", 1);
    message_filters::Subscriber<sensor_msgs::Image> depth_image_ht_sub(nh, "/hotspot_ht_depth", 1);
    ros::Subscriber tf_sub = nh.subscribe("/tf", 10, tfCallback);

    typedef message_filters::sync_policies::ApproximateTime<sensor_msgs::Image, sensor_msgs::Image> SyncPolicy;
    message_filters::Synchronizer<SyncPolicy> sync(SyncPolicy(10), depth_image_g_sub, depth_image_ht_sub);

    sync.registerCallback(boost::bind(&callback, _1, _2));

    OctoMap ObjectMap(0.01); // for trajectory planning
    OctoMap Gmap(0.01);     // for UV dosage estimation
    OctoMap HTmap(0.01);    // for UV dosage estimation

    // 3D hotspot reconstruction
    ros::Rate rate(20); 
    while (ros::ok()) {
        ros::spinOnce();
        
        // update octomap
        ObjectMap.updateMap(pose, cloudG, false);
        ObjectMap.updateMap(pose, cloudHT, true);
        Gmap.updateMap(pose, cloudG, false);
        HTmap.updateMap(pose, cloudHT, true);

        rate.sleep();
    }

    // point cloud preprocessing
    ObjectMap.saveMap();
    ObjectMap.octo2pcl(objectCloud, true);
    ObjectMap.pclEstimateNormal(objectCloud, objectNormalCloud);

    Gmap.octo2pcl(Gcloud, true);
    Gmap.pclEstimateNormal(Gcloud, GnormalCloud);

    HTmap.octo2pcl(HTcloud, false);
    HTmap.pclEstimateNormal(HTcloud, HTnormalCloud); 

    *normalCloud = *GnormalCloud;
    *normalCloud += *HTnormalCloud;

    UVPathPlanning planner(true); 
    minimumDosages = planner.setMinDosage(GnormalCloud, HTnormalCloud);

    ObjectMap.savePointCloudToTxt(objectCloud, "chair.txt");
    Gmap.savePointCloudToTxt(Gcloud, "Gcloud.txt");
    HTmap.savePointCloudToTxt(HTcloud, "HTcloud.txt");

    // generate manipulator trajectory from cloud & normals
    // true = visualize mode
    planner.getPointCloudBoundary(normalCloud);
    //int object = UVPathPlanning::Chair;
    //int object = UVPathPlanning::Table;
    //int object = UVPathPlanning::Bed;
    //int object = UVPathPlanning::Machine;
    //int object = UVPathPlanning::Sink;
    int object = UVPathPlanning::SideRail;

    if (object == UVPathPlanning::Chair) {
        planner.chairPlanning(normalCloud, minimumDosages);
    } else if (object == UVPathPlanning::Table) {
        planner.tablePlanning(normalCloud, minimumDosages);
    } else if (object == UVPathPlanning::SideRail) {
        planner.sideRailPlanning(normalCloud, minimumDosages);
    } else if (object == UVPathPlanning::Machine) {
        planner.machinePlanning(normalCloud, minimumDosages);
    } else if (object == UVPathPlanning::Sink) {
        planner.sinkPlanning(normalCloud, minimumDosages);
    } else if (object == UVPathPlanning::Bed) {
        planner.bedPlanning(normalCloud, minimumDosages);
    }

    return 0;
}