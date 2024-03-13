#include <ros/ros.h>
#include <A_STAR_algorithm.hpp>

int main(int argc, char **argv){
    ros::init(argc, argv, "a_star_algorithm");
    ros::NodeHandle n;
    ros::Rate rate(1);
    Astar algorithm(n);
    algorithm.run_second_edition();
    return 0;
}