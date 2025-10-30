#include"DepthPreprocessing.h"

pcl::PointCloud<pcl::PointXYZRGBA> DepthPreprocessing::Depth2Cloud(const cv::Mat &imDepth, bool HT)
{
    pcl::PointCloud<pcl::PointXYZRGBA> cloud;
    cloud.is_dense = false;

    // float z_sum = 0.0; 
    // int valid_points = 0; 

    for (int v = 0; v < H; ++v) {
        for (int u = 0; u < W; ++u) {
            float depth = imDepth.at<uint16_t>(v, u) / depthFactor;
            if (depth > 0.5 && depth < 1.5) {
                pcl::PointXYZRGBA point;
                point.x = -(u - cx) * depth / fx;
                point.y = -(((v - cy) * depth / fy)-0.1);
                point.z = depth-0.05;

                if (HT) {
                    point.r = 255;
                    point.g = 0;
                    point.b = 0;
                    point.a = 255;
                } else {
                    point.r = 0;
                    point.g = 0;
                    point.b = 255;
                    point.a = 255;
                }

                cloud.points.push_back(point);

                // z_sum += depth;
                // ++valid_points;
            }
        }
    }

    cloud.width = cloud.points.size();
    cloud.height = 1;

    // float z_avg = (valid_points > 0) ? z_sum / valid_points : 0.0;
    // std::cout << "Average Z: " << z_avg << std::endl;

    return cloud;
}