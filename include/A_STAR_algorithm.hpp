#include <iostream>
#include <ros/ros.h>
#include <pcl/point_types.h>

using namespace std;

class Astar{
        ros::NodeHandle                     n;
        ros::Subscriber                     currentPositionSub, desiredPositionSub, mapSub;
        vector<vector<int>>                obstacle_map, trajectory_map, optimized_trajectory_map;
        int                                 summ_steps;
        pcl::PointXYZ                       current_position, desired_position, current_square, \
                                            checking_square, min_weight_square, previous_square, map_size;
        ros::Publisher                      mapPub;
    public:
        Astar(const ros::NodeHandle &node);
        void rosNodeInit();
        void run_first_edition();
        void run_second_edition();
        void update();
};
