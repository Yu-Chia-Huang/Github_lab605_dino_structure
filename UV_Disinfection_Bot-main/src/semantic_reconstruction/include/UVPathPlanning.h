#include "common.h"

struct waypoint {
    float x, y, z;         
    float roll, pitch, yaw;  
    float speed;           


    waypoint() : x(0), y(0), z(0), roll(0), pitch(0), yaw(0), speed(0) {}

    waypoint(float px, float py, float pz, float pr, float pp, float pyaw, float pspeed)
        : x(px), y(py), z(pz), roll(pr), pitch(pp), yaw(pyaw), speed(pspeed) {}

    void display() const {
        cout << "Position: (" << x << ", " << y << ", " << z << ")\n"
             << "Euler Angles: (Roll: " << roll << ", Pitch: " << pitch << ", Yaw: " << yaw << ")\n"
             << "Speed: " << speed << endl;
    }
};

class UVPathPlanning 
{
    public: 
        UVPathPlanning(bool visualize = false) : bVisual(visualize) {}

        enum object
        {
            Chair = 0,
            Table = 1,
            SideRail = 2,
            Machine = 3, 
            Sink = 4,
            Bed = 5,
        };

        enum SearchDirection 
        {
            Direction_maxX = 0,
            Direction_minX = 1,
            Direction_maxY = 2,
            Direction_minY = 3,
            Direction_maxZ = 4,
            Direction_minZ = 5
        };

        struct PointWithSelectedFlag {
            pcl::PointNormal point;
            bool selected; 
        };


        void addWayPoint(const pcl::PointNormal point, const float velocity);

        pcl::PointXYZ getNormalTargetChair(const pcl::PointCloud<pcl::PointNormal>::Ptr cloud);

        void regenerateNormal(pcl::PointCloud<pcl::PointNormal>::Ptr& cloud, pcl::PointXYZ targetpoint);

        pcl::PointNormal GetStartPoint(const pcl::PointCloud<pcl::PointNormal>::Ptr cloud, SearchDirection direction);

        void SortWayPoints(pcl::PointCloud<pcl::PointNormal>::Ptr cloud, pcl::PointNormal startPoint, float searchRange);

        void downsamplePointCloud(pcl::PointCloud<pcl::PointNormal>::Ptr& inputCloud, float leafSize);

        void chairPlanning(pcl::PointCloud<pcl::PointNormal>::Ptr& normalCloud, std::vector<int> &minimumDosages);

        void tablePlanning(pcl::PointCloud<pcl::PointNormal>::Ptr& normalCloud, std::vector<int>& minimumDosages);

        void sideRailPlanning(pcl::PointCloud<pcl::PointNormal>::Ptr& normalCloud, std::vector<int>& minimumDosages);

        void machinePlanning(pcl::PointCloud<pcl::PointNormal>::Ptr& normalCloud, std::vector<int>& minimumDosages);

        void sinkPlanning(pcl::PointCloud<pcl::PointNormal>::Ptr& normalCloud, std::vector<int>& minimumDosages);

        void bedPlanning(pcl::PointCloud<pcl::PointNormal>::Ptr& normalCloud, std::vector<int>& minimumDosages);

        void getPointCloudBoundary(const pcl::PointCloud<pcl::PointNormal>::Ptr& pc);

        void displayAll();

        Eigen::Vector4d normalToQuaternion(const pcl::PointNormal& trajectoryPoint);

        void saveTrajectorytoTxt(const pcl::PointCloud<pcl::PointNormal>::Ptr& cloudNormal, const std::vector<float> speed);// whole

        void savePathtoTxt(const pcl::PointCloud<pcl::PointNormal>::Ptr& cloudNormal, const std::string& filename); 

        void visualizePointCloudWithQuaternions(const pcl::PointCloud<pcl::PointNormal>::Ptr& cloudNormal);

        std::vector<int> setMinDosage(pcl::PointCloud<pcl::PointNormal>::Ptr& GnormalCloud, pcl::PointCloud<pcl::PointNormal>::Ptr& HTnormalCloud);

        std::vector<std::vector<float>> setTrajectory(pcl::PointCloud<pcl::PointNormal>::Ptr& section);

        std::vector<bool> setSurfacePointFlag(pcl::PointCloud<pcl::PointNormal>::Ptr& normalCloud, std::vector<std::vector<float>>& uv_trajectory, bool vertical);

        std::vector<int> setDMinValues(std::vector<int>& minimumDosages, std::vector<bool>& surface_point_flag);

        std::vector<Eigen::Vector3d> setSurfacePoints( pcl::PointCloud<pcl::PointNormal>::Ptr& normalCloud, std::vector<bool>& surface_point_flag);

        std::vector<float> getVelocity(pcl::PointCloud<pcl::PointNormal>::Ptr& cnSection, std::vector<float>& cnSection_t);

        double dosage_rate(const Eigen::Matrix3d& Ruv, const Eigen::Vector3d& tuv, const Eigen::Vector3d& object_point);

        std::vector<float> solve_optimization(const std::vector<std::vector<float>>& uv_trajectory, const std::vector<int>& D_min_values, const std::vector<Eigen::Vector3d>& surface_points);

    private:
        bool bVisual;

        std::vector<waypoint> trajectory;
        float minX = std::numeric_limits<float>::max();
        float minY = std::numeric_limits<float>::max();
        float minZ = std::numeric_limits<float>::max();
        float maxX = -std::numeric_limits<float>::max();
        float maxY = -std::numeric_limits<float>::max();
        float maxZ = -std::numeric_limits<float>::max();

        const float alpha = 2.5;
        const float P = 0.9;
        const float L = 0.11;
        const float d = 0.02;

        std::vector<float> speed1;
        std::vector<float> speed2;
        std::vector<float> total_speed;

        std::vector<float> cnSection1_t;
        std::vector<float> cnSection2_t;

        std::vector<std::vector<float>> uv_trajectory;
        std::vector<bool> surface_point_flag;
        std::vector<int> D_min_values; 
        std::vector<Eigen::Vector3d> surface_points;
};