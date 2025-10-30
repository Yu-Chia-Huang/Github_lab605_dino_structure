#include "common.h"

class DepthPreprocessing
{
    public:
        pcl::PointCloud<pcl::PointXYZRGBA> Depth2Cloud(const cv::Mat &imDepth, bool HT);
    
    private:
        int W = 640;
        int H = 480;
        float depthFactor = 1000.0;
        float fx = 611.72529;
        float fy = 612.57867;
        float cx = 323.12238;
        float cy = 248.12445;
        
};