#include "Dmss.h"

Dmss::Dmss() {
    ros::NodeHandle nh("~");
    ros::NodeHandle global_nh;
    // ros::Time::waitForValid();

    ROS_INFO("Read parameters.");
    nh.getParam("robot_id", robot_id_);
    nh.getParam("max_tracker", max_tracker_);
    nh.getParam("k1", k1_);
    nh.getParam("random_sample_r", random_sample_r_);
    nh.getParam("goal_cluster_num", goal_cluster_num_);
    nh.getParam("obs_r", obs_r_);
    nh.getParam("goal_reach_th", goal_reach_th_);
    nh.getParam("resample_time_th", resample_time_th_);
    nh.getParam("gas_max", gas_max_);
    nh.getParam("gas_high_th", gas_high_th_);
    nh.getParam("gas_low_th", gas_low_th_);
    nh.getParam("sensor_window_length", sensor_window_len_);
    ROS_INFO("k1 %.2f", k1_);
    ROS_INFO("gas_max %.2f, gas_high_th %.2f, gas_low_th %.2f", gas_max_, gas_high_th_, gas_low_th_);
    ROS_INFO("sensor_window_length %.2f", sensor_window_len_);

    nh.getParam("iter_rate", iter_rate_);
    nh.getParam("visual", visual_);
    nh.getParam("data_path", data_path_);

    std::string manager_topic; 
    nh.getParam("manager_topic", manager_topic);
    
    ROS_INFO("Set publishers.");
    manager_pub_ = nh.advertise<dmss::ManagerMsg>(manager_topic, 10);

    ROS_INFO("Subscribe to topics.");
    ros::Rate rate(5);

    manager_sub_ = nh.subscribe(manager_topic, 10, &Dmss::manager_callback, this);

    std::string pose_topic, real_pose_topic, map_topic; 
    nh.getParam("pose_topic", pose_topic);
    nh.getParam("real_pose_topic", real_pose_topic);
    pose_sub_ = nh.subscribe(pose_topic, 5, &Dmss::pose_callback, this);
    real_pose_sub_ = nh.subscribe(real_pose_topic, 5, &Dmss::real_pose_callback, this);
    while (std::isnan(x_) || std::isnan(real_x_)) {
        ROS_INFO("Waiting %s and %s.", pose_topic.c_str(), real_pose_topic.c_str());
        ros::spinOnce();
        rate.sleep();
    }

    nh.getParam("map_topic", map_topic);
    map_sub_ = nh.subscribe(map_topic, 1, &Dmss::map_callback, this);
    while (!map_.is_grid_set()) {
        ROS_INFO("Waiting %s.", map_topic.c_str());
        ros::spinOnce();
        rate.sleep();
    }

    std::string gas_sensor_topic, anemometer_topic;
    nh.getParam("gas_sensor_topic", gas_sensor_topic);
    nh.getParam("anemometer_topic", anemometer_topic);
    gas_sub_ = nh.subscribe(gas_sensor_topic, 1, &Dmss::gas_sensor_callback, this);
    anemometer_sub_ = nh.subscribe(anemometer_topic, 1, &Dmss::anemometer_callback, this);
    while (std::isnan(gas_) || std::isnan(wind_speed_)) {
        ROS_INFO("Waiting %s and %s.", gas_sensor_topic.c_str(), anemometer_topic.c_str());
        ros::spinOnce();
        rate.sleep();
    }

    std::string move_base_name;
    nh.getParam("move_base_name", move_base_name);
    ac_ = new MoveBaseClient(move_base_name, true);
    ROS_INFO("Waiting %s.", move_base_name.c_str());
    ac_->waitForServer(); 

    ROS_INFO("Initialize variables.");
    iter_ = 1;
    goal_.x = x_;
    goal_.y = y_;

    nh.getParam("frontier_search_th", frontier_search_th_);
    frontier_finder_ = FrontierFinder(frontier_search_th_, obs_r_);
    int rrt_max_iter;
    double rrt_step_size;
    nh.getParam("rrt_max_iter", rrt_max_iter);
    nh.getParam("rrt_max_r", rrt_max_r_);
    nh.getParam("rrt_min_r", rrt_min_r_);
    nh.getParam("rrt_step_size", rrt_step_size);
    rrt_sampler_ = RRTSampler(rrt_max_iter, rrt_max_r_, obs_r_, rrt_step_size);
    last_resample_time_ = ros::Time::now().toSec();

    visual_points_pub_ = nh.advertise<visualization_msgs::Marker>("/" + robot_id_ + "/visual_points", 1);
    visual_lines_pub_ = nh.advertise<visualization_msgs::Marker>("/" + robot_id_ + "/visual_lines", 1);
    visual_text_pub_ = nh.advertise<jsk_rviz_plugins::OverlayText>("/" + robot_id_ + "/visual_text", 1);

    ROS_INFO("Dmss initialized.");
}

void Dmss::loop() {
    // std::this_thread::sleep_for(std::chrono::milliseconds(10000));
    ROS_INFO("Start loop. Rate: %.2f", iter_rate_);
    ros::Rate rate(iter_rate_);

    ros::Rate wait_rate(2);
    while (!(state_ == "Run") && ros::ok()) {
        ros::spinOnce();
        publish("Ready2Run");
        ROS_INFO("Waiting to run ...");
        wait_rate.sleep();
    }

    while (ros::ok()) {
        iter_start_rostime_ = ros::Time::now().toSec();
        ROS_INFO("Iteration %2d, ROS time %.2f", iter_, iter_start_rostime_);
        ros::spinOnce();
        if (state_ == "Done") {
            ROS_INFO("Receive Done signal, save data.");
            ac_->cancelAllGoals();
            save_data();
            while (ros::ok()) {
                publish("Ready2Terminate");
                ROS_INFO("Waiting to terminate ...");
                wait_rate.sleep();
            }
        } else if (state_ == "Run") {
            observe();
            estimate();
            evaluate();
            navigate();
            publish("Iter");
            record_data();
            if (visual_)
                visualize();
            iter_ = iter_ + 1;
            rate.sleep();
        } else {
            ROS_INFO("Unknown state!");
        }
    }
}

void Dmss::publish(std::string state) {
    dmss::ManagerMsg pub_msg;
    pub_msg.robotid = robot_id_;
    pub_msg.time = ros::Time::now().toSec();
    pub_msg.robotx = x_;
    pub_msg.roboty = y_;
    pub_msg.robotrealx = real_x_;
    pub_msg.robotrealy = real_y_;
    pub_msg.robotroll = roll_;
    pub_msg.robotpitch = pitch_;
    pub_msg.gas = gas_;
    pub_msg.gashit = gas_hit_;
    pub_msg.iteration = iter_;
    pub_msg.state = state;
    pub_msg.message = "";
    manager_pub_.publish(pub_msg);
    ROS_INFO("SEND ManagerMsg robot_id: %s, state: %s", pub_msg.robotid.c_str(), pub_msg.state.c_str());
}

void Dmss::pose_callback(const nav_msgs::Odometry::ConstPtr &msg)
{
    nav_msgs::Odometry pose_raw = *msg;
    x_ = pose_raw.pose.pose.position.x;
    y_ = pose_raw.pose.pose.position.y;
    z_ = pose_raw.pose.pose.position.z;
    tf::Quaternion q(
        pose_raw.pose.pose.orientation.x,
        pose_raw.pose.pose.orientation.y,
        pose_raw.pose.pose.orientation.z,
        pose_raw.pose.pose.orientation.w
    );

    tf::Matrix3x3 m(q);
    m.getRPY(roll_, pitch_, yaw_);
}

void Dmss::real_pose_callback(const nav_msgs::Odometry::ConstPtr& msg) {
    nav_msgs::Odometry pose_raw = *msg;
    real_x_ = pose_raw.pose.pose.position.x;
    real_y_ = pose_raw.pose.pose.position.y;
    real_z_ = pose_raw.pose.pose.position.z;
    tf::Quaternion q(
        pose_raw.pose.pose.orientation.x,
        pose_raw.pose.pose.orientation.y,
        pose_raw.pose.pose.orientation.z,
        pose_raw.pose.pose.orientation.w
    );

    tf::Matrix3x3 m(q);
    m.getRPY(real_roll_, real_pitch_, real_yaw_);
}

void Dmss::map_callback(const nav_msgs::OccupancyGrid::ConstPtr& msg) {
    map_.update(msg);
    ROS_INFO("Map: width %d, height %d", map_.getSizeInCellsX(), map_.getSizeInCellsX());
}

void Dmss::gas_sensor_callback(const olfaction_msgs::gas_sensor& msg) {
    gas_ = gas_max_ - msg.raw;

    double msg_time = msg.header.stamp.toSec();
    double rate = 0.0;
    gas_msg_queue_.push_back({msg_time, gas_});
    while (msg_time - gas_msg_queue_.front().first > sensor_window_len_) {
        gas_msg_queue_.erase(gas_msg_queue_.begin());
    }

    if (gas_ < gas_low_th_) {
        gas_hit_ = false;
        ROS_INFO("Gas: concentration %.2f < %.2f, hit %d", gas_, gas_low_th_, (int)gas_hit_);
    } else if (gas_ > gas_high_th_) {
        gas_hit_ = true;
        ROS_INFO("Gas: concentration %.2f > %.2f, hit %d", gas_, gas_high_th_, (int)gas_hit_);
    } else {
        bool in_rec = true;
        for (int i = 1; i < (int)gas_msg_queue_.size(); ++i) {
            if (gas_msg_queue_[i].second - gas_msg_queue_[i-1].second >= 0.0 || 
                gas_msg_queue_[i-1].second - gas_high_th_ >= 0.0) {
                in_rec = false;
            }
        }
        gas_hit_ = in_rec ? false : true;
        ROS_INFO("Gas: concentration %.2f, in_rec %d , hit %d", gas_, (int)in_rec, (int)gas_hit_);
    }
}

void Dmss::anemometer_callback(const olfaction_msgs::anemometer& msg) {
    wind_speed_ = msg.wind_speed;
    wind_direction_ = msg.wind_direction;
    ROS_INFO("Wind: speed %.2f, direction %.2f", wind_speed_, wind_direction_);
}

void Dmss::manager_callback(const dmss::ManagerMsg::ConstPtr& msg) {
    ROS_INFO("RECEIVE robot: %s state: %s message: %s", msg->robotid.c_str(), msg->state.c_str(), msg->message.c_str());
    if (msg->robotid == "manager") {
        if (msg->state == "Run" and !(state_ == "Run")) {
            state_ = msg->state;
            random_run_id_ = msg->message;
            data_path_ = data_path_ + "/" + random_run_id_ + "/" + robot_id_;
            ROS_INFO("Set random run id: %s", random_run_id_.c_str());
        } else {
            state_ = msg->state;

        }
    } else {
        if (msg->gas > gbest_gas_) {
            gbest_iter_ = msg->iteration;
            gbest_x_ = msg->robotx;
            gbest_y_ = msg->roboty;
            gbest_gas_ = msg->gas;
            ROS_INFO("Update gbest: gas %.2f, x %.2f y %.2f iter %d", gbest_gas_, gbest_x_, gbest_y_, gbest_iter_);
        }

        dmss::ManagerMsg msg_data;
        msg_data.robotid = msg->robotid;
        msg_data.time = msg->time;
        msg_data.robotx = msg->robotx;
        msg_data.roboty = msg->roboty;
        msg_data.robotrealx = msg->robotrealx;
        msg_data.robotrealy = msg->robotrealy;
        msg_data.robotroll = msg->robotroll;
        msg_data.robotpitch = msg->robotpitch;
        msg_data.gas = msg->gas;
        msg_data.gashit = msg->gashit;
        msg_data.iteration = msg->iteration;
        msg_data.state = msg->state;
        msg_data.message = msg->message;
        robots_data_[msg->robotid] = msg_data;
    }
}

double Dmss::probability(double x, double y) {
    double Q = 4.0;
    double D = 1.0;
    double tau = 250;
    double V = wind_speed_;
    double phi = yaw_ - wind_direction_;
    double lam = std::sqrt(D * tau / (1 + V * V * tau / (4 * D)));
    double dis = std::sqrt((x - x_) * (x - x_) + (y - y_) * (y - y_));
    double dx = x_ - x;
    double dy = y_ - y;

    double pa = Q / (4 * M_PI * D * (std::abs(dis + 0.0001)));
    double pb = std::exp(-dis / lam);
    double pc = std::exp(-dx * V * std::cos(phi) / (2 * D));
    double pd = std::exp(-dy * V * std::sin(phi) / (2 * D));
    double p = pa * pb * pc * pd;
    
    return p;
}

void Dmss::find_max_j(double& max_probability, double& max_frontier_size, double& max_distance) {
    for (const auto& goal : goals_) {
        if (goal.probability > max_probability) {
            max_probability = goal.probability;
        }
        if (goal.frontier_size > max_frontier_size) {
            max_frontier_size = goal.frontier_size;
        }
        if (goal.distance > max_distance) {
            max_distance = goal.distance;
        }
    }
}

bool Dmss::reached_point(double x, double y) {
    for (auto& pose : pose_history_) {
        if (distance(pose.first - x, pose.second - y) < goal_reach_th_) {
            return true;
        }
    }
    return false;
}

void Dmss::create_random_gaol(double start_x, double start_y, double r, double& goal_x, double& goal_y) {
    double rand_theta = ((double)rand()) / RAND_MAX * 2 * M_PI;
    double rand_r = ((double)rand()) / RAND_MAX * r;
    goal_x = start_x + rand_r * cos(rand_theta);
    goal_y = start_y + rand_r * sin(rand_theta);
}

void Dmss::observe() {
    cal_start_time_ = get_current_time();

    ROS_INFO("Pose: x %.2f, y %.2f, yaw %.2f", x_, y_, yaw_);
    ROS_INFO("Real pose: x %.2f, y %.2f, roll %.2f, pitch %.2f, yaw %.2f", 
        real_x_, real_y_, real_roll_, real_pitch_, real_yaw_);

    pose_history_.push_back({x_, y_});

    do_sample_ = false;
    double dis = distance(x_ - goal_.x, y_ - goal_.y);
    double t = ros::Time::now().toSec();
    double t_duration = t - last_resample_time_;
    if (dis < goal_reach_th_ || t_duration > resample_time_th_) {
        do_sample_ = true;
        last_resample_time_ = t;
    }
    if (do_sample_again_) {
        do_sample_ = true;
        do_sample_again_ = false;
    }

    role_ = 1;
    if (!robots_data_.empty() && gas_hit_) {
        std::vector<double> gas_list;
        gas_list.push_back(gas_);
        for (const auto& item : robots_data_) {
            if (!(robot_id_ == item.first)) {
                // ROS_INFO("robot %s gas %f", item.first.c_str(), item.second.gas);
                gas_list.push_back(item.second.gas);
            }
        }
        std::sort(gas_list.begin(), gas_list.end(), std::greater<double>());
        auto it = std::find(gas_list.begin(), gas_list.end(), gas_);
        // ROS_INFO("it %ld, max_tracker %d", std::distance(gas_list.begin(), it), max_tracker_);
        if (it != gas_list.end() && std::distance(gas_list.begin(), it) < max_tracker_) {
            role_ = 0;
        }
    }

    ROS_INFO("role: %d, sample: %d, duration %.2f th %.2f, distance %.2f th %.2f", 
        role_, (int)do_sample_, t_duration, resample_time_th_, dis, goal_reach_th_);
}

void Dmss::estimate() {
    if (do_sample_) {
        // Resampling using the RRT method
        int MAX_SAMPLE_TIME = 10;
        for (int i = 0; i < MAX_SAMPLE_TIME; ++i) {
            std::vector<RRTNode*> rrt_nodes_temp;
            if (i == 0) {
                rrt_nodes_temp = rrt_sampler_.sample(&map_, x_, y_);
            } else {
                double new_x, new_y;
                create_random_gaol(x_, y_, obs_r_, new_x, new_y);
                rrt_nodes_temp = rrt_sampler_.sample(&map_, new_x, new_y);
            }
            ROS_INFO("Sample try: %d/%d, nodes size: %d", i, MAX_SAMPLE_TIME, (int)rrt_nodes_temp.size());

            if ((int)rrt_nodes_temp.size() < 2) {
                for (RRTNode * node : rrt_nodes_temp) {
                    delete node;
                }
                rrt_nodes_temp.clear();
            } else {
                ROS_INFO("Clear epi_set_ and rrt_nodes_");
                epi_set_.clear();
                for (RRTNode* node : rrt_nodes_) {
                    delete node;
                }
                rrt_nodes_.clear();
                rrt_nodes_ = rrt_nodes_temp;
                break;
            }
        }
    }
    if ((int)rrt_nodes_.size() < 2) {
        do_sample_again_ = true;
    }
    ROS_INFO("do_sample_again_: %d", (int)do_sample_again_);
    if (do_sample_ && (!do_sample_again_)) {
        // Points are divided into goal_cluster_num_ categories according to their angle with the robot
        std::vector<int> categories((int)rrt_nodes_.size(), -1);
        for (int i = 0; i < (int)rrt_nodes_.size(); ++i) {
            // Ignore the first element as it is the robot position
            if (i == 0) {
                continue;
            }
            double angle = atan2(rrt_nodes_[i]->y - y_, rrt_nodes_[i]->x - x_);
            if (angle < 0) {
                angle += 2 * M_PI;
            }
            categories[i] = (int)((angle / (2 * M_PI)) * goal_cluster_num_);
        }
        std::vector<double> farthest_length(goal_cluster_num_, -1.0);
        std::vector<int> fartest_index(goal_cluster_num_, -1);
        // Find the point in each category that is farthest from the robot
        for (int i = 0; i < (int)rrt_nodes_.size(); ++i) {
            if (categories[i] < 0) {
                continue;
            }
            double dist = distance(rrt_nodes_[i]->x - x_, rrt_nodes_[i]->y - y_);
            if (dist > farthest_length[categories[i]]) {
                farthest_length[categories[i]] = dist;
                fartest_index[categories[i]] = i;
            }
        }
        int f_count = 0;
        std::vector<int> is_farthest((int)rrt_nodes_.size(), 0);
        for (const auto& idx : fartest_index) {
            if (idx >= 0) {
                is_farthest[idx] = 1;
                f_count += 1;
            }
        }
        ROS_INFO("Categories number: %d, max num: %d", f_count, goal_cluster_num_);

        // The farthest point in each category that has frontier points around it will be added to epr_set
        // all other points will be added to epi_set_
        epi_set_.clear();
        for (int i = 0; i < (int)rrt_nodes_.size(); ++i) {
            if (categories[i] < 0) {
                continue;
            }
            
            if (!is_farthest[i]) {
                epi_set_.push_back(GoalNode(iter_, rrt_nodes_[i]->x, rrt_nodes_[i]->y, GOAL_EPI_TYPE));
                continue;
            }

            bool do_add_epr = true;
            for (auto& point : epr_set_) {
                double dis = distance(rrt_nodes_[i]->x - point.x, rrt_nodes_[i]->y - point.y);
                if (dis < goal_reach_th_ / 2.0) {
                    do_add_epr = false;
                    break;
                }
            }
            if (!do_add_epr) {
                epi_set_.push_back(GoalNode(iter_, rrt_nodes_[i]->x, rrt_nodes_[i]->y, GOAL_EPI_TYPE));
                continue;
            }

            double f_size = (double)frontier_finder_.find(&map_, rrt_nodes_[i]->x, rrt_nodes_[i]->y, false).size();
            if (f_size == 0.0) {
                epi_set_.push_back(GoalNode(iter_, rrt_nodes_[i]->x, rrt_nodes_[i]->y, GOAL_EPI_TYPE));
                continue;
            }
            
            GoalNode temp_goal_node = GoalNode(iter_, rrt_nodes_[i]->x, rrt_nodes_[i]->y, GOAL_EPR_TYPE);
            temp_goal_node.frontier_size = f_size;
            epr_set_.push_back(temp_goal_node);
        }
        ROS_INFO("size: epi_set %d, epr_set %d", (int)epi_set_.size(), (int)epr_set_.size());
    }

    ROS_INFO("Combine epr_set_ and epi_set_.");
    ROS_INFO("Calculate probability and frontier size.");
    goals_.clear();

    std::vector<int> epi_set_delete;
    for (int i = 0; i < epi_set_.size(); ++i) {
        if (std::sqrt((epi_set_[i].x - x_) * (epi_set_[i].x - x_) + (epi_set_[i].y - y_) * (epi_set_[i].y - y_)) < rrt_min_r_) {
            epi_set_delete.push_back(i);
        }
    }
    for (int i = epi_set_delete.size() - 1; i >= 0; --i) {
        epi_set_.erase(epi_set_.begin() + epi_set_delete[i]);
    }
    for (auto& temp_goal : epi_set_) {
        temp_goal.probability = gas_hit_ ? probability(temp_goal.x, temp_goal.y) : 0.0;
        temp_goal.frontier_size = 0.0;
        temp_goal.distance = gbest_gas_ > 0.0 ? distance(temp_goal.x - gbest_x_, temp_goal.y - gbest_y_) : 0.0;
        goals_.push_back(temp_goal);
    }

    std::vector<int> epr_set_delete;
    for (int i = 0; i < epr_set_.size(); ++i) {
        double dis = distance(x_ - epr_set_[i].x, y_ - epr_set_[i].y);
        double f_size = epr_set_[i].frontier_size;
        if (dis < rrt_max_r_ + frontier_search_th_) {
            f_size = (double)frontier_finder_.find(&map_, epr_set_[i].x, epr_set_[i].y, false).size();
        }
        epr_set_[i].frontier_size = f_size;
        // Remove points whose information gain (number of surrounding frontier points) is 0.
        if (reached_point(epr_set_[i].x, epr_set_[i].y) || f_size == 0.0) {
            epr_set_delete.push_back(i);
        }
    }
    for (int i = epr_set_delete.size() - 1; i >= 0; --i) {
        epr_set_.erase(epr_set_.begin() + epr_set_delete[i]);
    }
    for (auto& temp_goal : epr_set_) {
        temp_goal.probability = gas_hit_ ? probability(temp_goal.x, temp_goal.y) : 0.0;
        temp_goal.frontier_size = temp_goal.frontier_size;
        temp_goal.distance = gbest_gas_ > 0.0 ? distance(temp_goal.x - gbest_x_, temp_goal.y - gbest_y_) : 0.0;
        goals_.push_back(temp_goal);
    }

    ROS_INFO("size: goals_ %d, epi_set_ %d, epr_set_ %d", 
        (int)goals_.size(), (int)epi_set_.size(), 
        (int)epr_set_.size());
}

void Dmss::evaluate() {
    if ((!goals_.empty()) && (!set_random_goal_)) {
        // Normalize j_p, j_i, and j
        ROS_INFO("Calculate j.");
        double max_probability = -1.0;
        double max_frontier_size = -1.0;
        double max_distance = -1.0;
        find_max_j(max_probability, max_frontier_size, max_distance);
        ROS_INFO("max: probability %.2f, frontier_size %.2f, distance %.2f", max_probability, max_frontier_size, max_distance);

        std::vector<std::string> nearest_robot(goals_.size(), robot_id_);
        int idx = 0;
        for (auto& temp_goal : goals_) {
            temp_goal.j_p = max_probability > 0 ? temp_goal.probability / max_probability : 0.0;
            temp_goal.j_i = max_frontier_size > 0 ? (temp_goal.frontier_size / max_frontier_size) : 0.0;
            temp_goal.j_d = max_distance > 0 ? 1.0 - temp_goal.distance / max_distance : 0.0;
            if (role_ == 1) {
                temp_goal.j = temp_goal.j_i + k1_ * (gbest_iter_ / (double)iter_) * temp_goal.j_d;
            } else {
                temp_goal.j = temp_goal.j_p;
            }
            

            if (!robots_data_.empty()) {
                std::string n_robot = robot_id_;
                double n_dis = std::numeric_limits<double>::infinity();
                for (const auto& robot_data : robots_data_) {
                    double dis = distance(temp_goal.x - robot_data.second.robotx, temp_goal.y - robot_data.second.roboty);
                    if (dis < n_dis) {
                        n_robot = robot_data.first;
                        n_dis = dis;
                    }
                }
                nearest_robot[idx] = n_robot;
            }
            idx++;
        }

        int self_idx = -1;
        double self_j = -std::numeric_limits<double>::infinity();
        int all_idx = -1;
        double all_j = -std::numeric_limits<double>::infinity();
        for (int i = 0; i < goals_.size(); ++i) {
            if (nearest_robot[i] == robot_id_ && goals_[i].j > self_j) {
                self_idx = i;
                self_j = goals_[i].j;
            }
            if (goals_[i].j > all_j) {
                all_idx = i;
                all_j = goals_[i].j;
            }
        }

        goal_ = self_idx >= 0 ? goals_[self_idx] : goals_[all_idx];
    } else {
        goals_.clear();
        ROS_INFO("Generate a random goal. r: %.2f", random_sample_r_);
        double new_x, new_y;
        create_random_gaol(goal_.x, goal_.y, random_sample_r_, new_x, new_y);
        goal_ = GoalNode(iter_, new_x, new_y, GOAL_RANDOM_TYPE);
    }

    ROS_INFO("Select navigation goal: x %.2f y %.2f", goal_.x, goal_.y);
    ROS_INFO("goal: j %.2f, j_p %.2f, j_i %.2f, j_d %.2f, type %d", goal_.j ,goal_.j_p, goal_.j_i, goal_.j_d, goal_.type);
}

void Dmss::navigate() {
    move_base_msgs::MoveBaseGoal goal;
    goal.target_pose.header.frame_id = map_.getFrameID();
    goal.target_pose.header.stamp = ros::Time::now();
    goal.target_pose.pose.position.x = goal_.x;
    goal.target_pose.pose.position.y = goal_.y;
    goal.target_pose.pose.position.z = 0.0;
    goal.target_pose.pose.orientation.x = 0.0;
    goal.target_pose.pose.orientation.y = 0.0;
    goal.target_pose.pose.orientation.z = 0.0;
    goal.target_pose.pose.orientation.w = 1.0;
    ac_->sendGoal(goal);
    ROS_INFO("Send goal: x %.2f y %.2f", goal_.x, goal_.y);

    cal_duration_ms_ = (get_current_time() - cal_start_time_)*1000;
    ROS_INFO("Loop cost time: %.2f ms", cal_duration_ms_);
}

void Dmss::visualize() {
    ROS_INFO("Visualize.");
    std::string map_frame = map_.getFrameID();

    // targets
    visualization_msgs::Marker marker;
    marker.ns = "/" + robot_id_ + "/visual_points";
    marker.id = 0;
    marker.header.frame_id = map_frame;
    marker.header.stamp = ros::Time::now();
    marker.action = visualization_msgs::Marker::ADD;
    marker.type = visualization_msgs::Marker::POINTS;
    marker.lifetime = ros::Duration(1.0/iter_rate_);
    if (goals_.size() > 1) {
        double max_j = goals_[0].j;
        double min_j = goals_[0].j;
        for (const auto& temp_goal : goals_) {
            if (temp_goal.j > max_j) {
                max_j = temp_goal.j;
            }
            if (temp_goal.j < min_j) {
                min_j = temp_goal.j;
            }
        }
        for (const auto& temp_goal : goals_) {
            geometry_msgs::Point point;
            point.x = temp_goal.x;
            point.y = temp_goal.y;
            point.z = 0.0;
            marker.points.push_back(point);
            std_msgs::ColorRGBA goal_color;
            double color_level = max_j > 0 ? temp_goal.j / max_j : 0.0;
            if (temp_goal.type == GOAL_EPI_TYPE) {
                goal_color.r = 1.0 - color_level;
                goal_color.g = 1.0 - color_level;
                goal_color.b = 1.0;
            }
            if (temp_goal.type == GOAL_EPR_TYPE) {
                goal_color.r = 1.0 - color_level;
                goal_color.g = 1.0;
                goal_color.b = 1.0 - color_level;
            }
            goal_color.a = 1.0;
            marker.colors.push_back(goal_color);
        }
    }

    // goal
    geometry_msgs::Point goal_point;
    goal_point.x = goal_.x;
    goal_point.y = goal_.y;
    goal_point.z = 0.0;
    marker.points.push_back(goal_point);
    std_msgs::ColorRGBA goal_color;
    goal_color.r = 1.0;
    goal_color.g = 0.0;
    goal_color.b = 0.0;
    goal_color.a = 1.0;
    marker.colors.push_back(goal_color);

    // gbest
    geometry_msgs::Point gbest_point;
    gbest_point.x = gbest_x_;
    gbest_point.y = gbest_y_;
    gbest_point.z = 0.0;
    marker.points.push_back(gbest_point);
    std_msgs::ColorRGBA gbest_color;
    gbest_color.r = 0.0;
    gbest_color.g = 0.0;
    gbest_color.b = 1.0;
    gbest_color.a = 1.0;
    marker.colors.push_back(gbest_color);

    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.05;
    marker.scale.y = 0.05;
    marker.scale.z = 0.05;
    visual_points_pub_.publish(marker);

    // RRT tree
    marker = visualization_msgs::Marker();
    marker.ns = "/" + robot_id_ + "/visual_lines";
    marker.id = 0;
    marker.header.frame_id = map_frame;
    marker.header.stamp = ros::Time::now();
    marker.action = visualization_msgs::Marker::ADD;
    marker.type = visualization_msgs::Marker::LINE_LIST;
    marker.lifetime = ros::Duration(1.0/iter_rate_);

    for (const auto& node : rrt_nodes_) {
        if (node->parent_idx == -1) {
            continue;
        }
        const auto& parent_node = rrt_nodes_[node->parent_idx];
        geometry_msgs::Point parent_point;
        parent_point.x = parent_node->x;
        parent_point.y = parent_node->y;
        parent_point.z = 0.0;
        marker.points.push_back(parent_point);
        geometry_msgs::Point child_point;
        child_point.x = node->x;
        child_point.y = node->y;
        child_point.z = 0.0;
        marker.points.push_back(child_point);
    }
    std_msgs::ColorRGBA line_color;
    line_color.r = 0.0;
    line_color.g = 1.0;
    line_color.b = 1.0;
    line_color.a = 1.0;
    marker.color = line_color;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 0.01;
    marker.scale.y = 0.01;
    marker.scale.z = 0.01;
    visual_lines_pub_.publish(marker);

    // text
    jsk_rviz_plugins::OverlayText text_msg;

    text_msg.width = 300;
    text_msg.height = 300;
    text_msg.text_size = 15;
    text_msg.line_width = 1;
    boost::format fmt = boost::format("iteration:%d\nrole:%d\ngas_hit %d\n\ngoal:\niter_create:%d\nj:%.2f\nj_p: %.2f\nj_i: %.2f\nj_d: %.2f\ntype:%d");
    fmt % iter_ % role_ % (int)gas_hit_ % goal_.iteration % goal_.j % goal_.j_p % goal_.j_i % goal_.j_d % goal_.type;
    text_msg.text = fmt.str();
    std_msgs::ColorRGBA fg_color;
    fg_color.r = 1.0;
    fg_color.g = 0.0;
    fg_color.b = 0.0;
    fg_color.a = 1.0;
    text_msg.fg_color = fg_color;
    std_msgs::ColorRGBA bg_color;
    bg_color.r = 0.0;
    bg_color.g = 0.0;
    bg_color.b = 0.0;
    bg_color.a = 0.2;
    text_msg.bg_color = bg_color;
    visual_text_pub_.publish(text_msg);

    // frontier
    // std::vector<std::pair<double, double>> frontiers = frontier_finder_.find(&map_, goal_.x, goal_.y, false);
    // visualization_msgs::Marker marker_f;
    // marker_f.ns = "/" + robot_id_ + "/visual_frontiers";
    // marker_f.id = 0;
    // marker_f.header.frame_id = map_frame;
    // marker_f.header.stamp = ros::Time::now();
    // marker_f.action = visualization_msgs::Marker::ADD;
    // marker_f.type = visualization_msgs::Marker::POINTS;
    // marker_f.lifetime = ros::Duration(1.0/iter_rate_);
    // if (frontiers.size() > 1) {
    //     for (const auto& pair : frontiers) {
    //         geometry_msgs::Point point;
    //         point.x = pair.first;
    //         point.y = pair.second;
    //         point.z = 0.0;
    //         marker_f.points.push_back(point);
    //         std_msgs::ColorRGBA goal_color;
    //         goal_color.r = 0.5;
    //         goal_color.g = 1.0;
    //         goal_color.b = 1.0;
    //         goal_color.a = 1.0;
    //         marker_f.colors.push_back(goal_color);
    //     }
    // }
    // marker_f.pose.orientation.w = 1.0;
    // marker_f.scale.x = 0.05;
    // marker_f.scale.y = 0.05;
    // marker_f.scale.z = 0.05;
    // visual_points_pub_.publish(marker_f);
}

void Dmss::record_data() {
    ROS_INFO("Record data.");
    // double r_st = get_current_time();
    // info
    std::vector<double> info_iter = {
        (double)iter_, iter_start_rostime_, cal_duration_ms_, (double)role_, goal_.x, goal_.y, (double)goal_.type,
        x_, y_, yaw_, real_x_, real_y_, real_yaw_,
        gas_, gas_hit_, wind_speed_, wind_direction_,
        (double)do_sample_, (double)epi_set_.size(), (double)epr_set_.size(),
        gbest_gas_, gbest_x_, gbest_y_, (double)gbest_iter_
    };
    info_log_.push_back(info_iter);

    // goals_
    for (auto& target : goals_) {
        std::vector<double> targets_iter = {
            (double)iter_, target.iteration, target.x, target.y, (double)target.type, target.yaw, target.j, 
            target.j_p, target.j_i, target.j_d, target.probability, target.frontier_size, target.distance
        };
        targets_log_.push_back(targets_iter);
    }

    // rrt_nodes_
    for (RRTNode* node : rrt_nodes_) {
        std::vector<double> rrt_iter = {
            (double)iter_, (double)node->idx, node->x, node->y, (double)node->parent_idx, node->cost
        };
        rrt_log_.push_back(rrt_iter);
    }

    // map_ (info)
    std::vector<double> map_info_iter = {
        double(iter_), map_.getResolution(), (double)map_.getSizeInCellsX(), (double)map_.getSizeInCellsY(),  
        map_.getOriginX(), map_.getOriginY()
    };
    map_info_log_.push_back(map_info_iter);

    // map_ (grid data)
    map_log_.push_back(map_.getData());

    // ROS_INFO("Record data: cost time %.2f ms", (get_current_time()-r_st)*1000.0);
}

void Dmss::save_data() {
    ROS_INFO("Save data.");
    std::string make_dirs_cmd = "mkdir -p " + data_path_;
    ROS_INFO("%s", make_dirs_cmd.c_str());
    system(make_dirs_cmd.c_str());

    std::string info_header = "iter,ros_time,cal_duration_ms,role,goal_x,goal_y,goal_type,";
    info_header += "robot_x,robot_y,robot_yaw,robot_real_x,robot_real_y,robot_real_yaw,";
    info_header += "gas,gas_hit,wind_speed,wind_direction,do_sample,epi_set_size,epr_set_size,";
    info_header += "gbest_gas,gbest_x,gebst_y,gbest_iter";
    std::string targets_header = "iteration,iteration_create,x,y,type,yaw,j,j_p,j_i,j_d,probability,frontier_size,distance";
    std::string rrt_header = "iter,idx,x,y,parent_idx,cost";
    std::string map_info_header = "iter,resolution,size_x,size_y,origin_x,origin_y";

    save_vector_to_csv(info_log_, data_path_+"/info.csv", info_header); // info
    save_vector_to_csv(targets_log_, data_path_+"/targets.csv", targets_header); // goals_
    save_vector_to_csv(rrt_log_, data_path_+"/rrt_nodes.csv", rrt_header); // rrt_nodes_
    save_vector_to_csv(map_info_log_, data_path_+"/map_info.csv", map_info_header); // map_ (info)
    save_gridmap(map_log_, data_path_+"/map.txt"); // map_ (grid data)
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "dmss_node");
    Dmss Dmss;
    Dmss.loop();

    return 0;
}

void save_vector_to_csv(const std::vector<std::vector<double>> &data, const std::string &filename, const std::string &header) {
    ROS_INFO("Save file: %s", filename.c_str());
    std::ofstream file(filename);
    if (!file.is_open()) {
        ROS_ERROR("Unable to open file.");
        return;
    }

    if (!header.empty()) {
        file << header << "\n";
    }

    file << std::fixed << std::setprecision(4);
    for (const auto& row : data) {
        for (size_t i = 0; i < row.size(); ++i) {
            file << row[i];
            if (i < row.size() - 1) {
                file << ",";
            }
        }
        file << "\n";
    }

    file.close();
    if (!file) {
        ROS_ERROR("Could not write to file.");
    }
}

void save_gridmap(std::vector<std::vector<int8_t>> data, const std::string &filename) {
    ROS_INFO("Save file: %s", filename.c_str());
    std::ofstream file(filename);
    if (!file.is_open()) {
        ROS_ERROR("Unable to open file.");
        return;
    }

    for (const auto& row : data) {
        for (size_t i = 0; i < row.size(); ++i) {
            file << (int)row[i];
            if (i < row.size() - 1) {
                file << ",";
            }
        }
        file << "\n";
    }

    file.close();
    if (!file) {
        ROS_ERROR("Could not write to file.");
    }
}
