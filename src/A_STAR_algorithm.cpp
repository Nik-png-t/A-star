#include "A_STAR_algorithm.hpp"

Astar::Astar(const ros::NodeHandle &node){
    n = node;
    map_size.x = 6;map_size.y = 7;
    summ_steps = 0;
    // init map and position
    vector<vector<int>> map(map_size.y, vector<int>(map_size.x));
    
    trajectory_map = map;
    optimized_trajectory_map = map;
    map = {
        {0, 0, 0, 0, 0, 0}, 
        {1, 0, 0, 1, 1, 0}, 
        {1, 1, 1, 1, 0, 0}, 
        {0, 0, 0, 1, 1, 0},
        {0, 1, 0, 1, 0, 0}, 
        {0, 1, 0, 1, 1, 0},
        {0, 1, 1, 0, 0, 0}
        };
    obstacle_map = map;
    current_position.x = 0;
    current_position.y = 0;
    desired_position.x = 0;
    desired_position.y = 6;

}

void Astar::rosNodeInit(){

}

void Astar::run_first_edition(){
    double min_weight, step, min_step, weight;
    current_square.x = current_position.x;
    current_square.y = current_position.y;
    previous_square.x = current_position.x;
    previous_square.y = current_position.y;
    while (current_square.x != desired_position.x || current_square.y != desired_position.y){
        min_weight = 0;
        for (int i = -1; i < 2; i++){
            for (int j = -1; j < 2; j++){
                checking_square.x = current_square.x + j;
                checking_square.y = current_square.y + i;
                if (checking_square.x >= map_size.x || checking_square.x < 0 || \
                    checking_square.y >= map_size.y || checking_square.y < 0 || \
                    obstacle_map[checking_square.y][checking_square.x])continue;
                if (i == j && i == 0)continue;
                if (checking_square.x == previous_square.x && checking_square.y == previous_square.y)continue;
                
                if (i == j)step = 1.414;
                else step = 1;
                weight = step + summ_steps + sqrt(pow((checking_square.x - desired_position.x), 2) + pow((checking_square.y - desired_position.y), 2));
                if (!min_weight || min_weight > weight){
                    min_weight = weight;
                    min_weight_square = checking_square;
                    min_step = step;
                }
            }
        }
        cout << current_square.x << " " << current_square.y << endl;
        previous_square = current_square;
        current_square = min_weight_square;
        summ_steps += min_step;
        trajectory_map[current_square.y][current_square.x] = 1;
    }


    for (int i = 0; i < map_size.y; i++){
        for (int j = 0; j < map_size.x; j++){
            cout << trajectory_map[i][j] << " ";
        }
        cout << endl;
    }
}

void Astar::run_second_edition(){
    map<int, int> cube_links; // номер куба : номер предыдущего куба
    vector<int> free_road, last_free_road;
    vector<vector<double>> road_to_cubes(map_size.y, vector<double>(map_size.x)); // 2d карта показывающая ценну движение к кубу
    pcl::PointXYZ last_cube;
    int radius = 1;
    for (int i = 0; i < map_size.y; i++){
        for (int j = 0; j < map_size.x; j++){
            road_to_cubes[i][j] = -1;
        }
    }
    free_road.push_back(current_position.x + current_position.y*map_size.x);
    road_to_cubes[current_position.y][current_position.x] = 0;
    
    while(1){
            last_free_road = free_road;
            free_road.clear();
            for (int i = 0; i < last_free_road.size(); i++){
                for (int j = -1; j < 2; j++){
                    for (int k = -1; k < 2; k++){
                        current_square.x = last_free_road[i]%int(map_size.x) + j; 
                        current_square.y = (last_free_road[i]-last_free_road[i]%int(map_size.x))/map_size.x + k;
                        if (current_square.x == 2 && current_square.y == 4){
                            cout << "OP" << endl;
                        }
                        if (current_square.x >= map_size.x || current_square.x < 0 || \
                            current_square.y >= map_size.y || current_square.y < 0 || \
                            obstacle_map[current_square.y][current_square.x])continue;
                        if (road_to_cubes[current_square.y][current_square.x] != -1)continue;

                        double min_steps = -1;
                        double step = 1;
                        for (int i2 = -1; i2 < 2; i2++){
                            for (int j2 = -1; j2 < 2; j2++){
                                // поиск нужного куба для ссылки на него
                                checking_square.x = current_square.x + j2;
                                checking_square.y = current_square.y + i2;
                                if (checking_square.x >= map_size.x || checking_square.x < 0 || \
                                    checking_square.y >= map_size.y || checking_square.y < 0 || \
                                    obstacle_map[checking_square.y][checking_square.x])continue;
                                if (i2 == j2 && i2 == 0)continue;
                                if (road_to_cubes[checking_square.y][checking_square.x] == -1){continue;}

                                if (i2 == j2){step = 1.4;}
                                else {step = 1;}

                                if (min_steps == -1 || min_steps > (road_to_cubes[checking_square.y][checking_square.x]+step)){
                                    min_steps = road_to_cubes[checking_square.y][checking_square.x] + step;
                                    last_cube.x = checking_square.x;
                                    last_cube.y = checking_square.y;
                                }
                            }
                        }
                        if (min_steps == -1){
                            road_to_cubes[current_square.y][current_square.x] = -1;
                        }
                        else{
                            road_to_cubes[current_square.y][current_square.x] = min_steps;
                            cube_links[current_square.y * map_size.x + current_square.x] = last_cube.x + last_cube.y * map_size.x;
                            free_road.push_back(current_square.x+current_square.y*map_size.x);
                        }

                        if (current_square.x == desired_position.x && current_square.y == desired_position.y){
                            checking_square.y = current_square.y;
                            checking_square.x = current_square.x;
                            trajectory_map[checking_square.y][checking_square.x] = 1;
                            int kk = 1;
                            while (checking_square.y != current_position.y or checking_square.x != current_position.x){
                                int position = cube_links[checking_square.x + checking_square.y * map_size.x];
                                checking_square.x = position%int(map_size.x); 
                                checking_square.y = (position-checking_square.x)/map_size.x;
                                trajectory_map[checking_square.y][checking_square.x] = kk;
                                kk++;
                            }

                            for (int i2 = 0; i2 < map_size.y; i2++){
                                for (int j2 = 0; j2 < map_size.x; j2++){
                                    cout << trajectory_map[i2][j2] << " ";
                                }
                                cout << endl;
                            }
                            return;
                        }
                }

            }
        }


        if (!free_road.size()){
            cout << "Road don't find!Please check map" << endl;
            return;
        }
    }
}

void Astar::update(){
    
}