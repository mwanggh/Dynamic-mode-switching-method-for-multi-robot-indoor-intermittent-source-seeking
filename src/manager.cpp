#include "manager.h"

Manager::Manager(){
    ros::NodeHandle nh("~");
    ros::NodeHandle global_nh;
    // ros::Time::waitForValid();

    ROS_INFO("Read parameters.");
    nh.getParam("robot_number", robot_number_);
    nh.getParam("max_iter", max_iter_);
    nh.getParam("source_x_pos", source_x_);
    nh.getParam("source_y_pos", source_y_);
    nh.getParam("goal_reach_th", source_th_);
    nh.getParam("stuck_duration_th", stuck_th_);
    nh.getParam("data_path", data_path_);

    global_nh.getParam("run_id", ros_run_id_);
    boost::uuids::random_generator generator;
    boost::uuids::uuid uuid = generator();
    random_run_id_ = boost::uuids::to_string(uuid);

    data_path_ = data_path_ + '/' + random_run_id_;

    ROS_INFO("robot_number %d", robot_number_);
    ROS_INFO("max_iter %d, source_th %.2f, stuck_duration_th %.2f", max_iter_, source_th_, stuck_th_);
    ROS_INFO("source_x %.2f, source_y %.2f", source_x_, source_y_);

    start_time_ = ros::Time::now().toSec();
    
    ros::Rate rate(5);
    std::string manager_topic; 
    nh.getParam("manager_topic", manager_topic);
    manager_sub_ = nh.subscribe(manager_topic, 10, &Manager::manager_callback, this);
    // while (!receive_once_) {
    //     ROS_INFO("Waiting %s.", manager_topic.c_str());
    //     ros::spinOnce();
    //     rate.sleep();
    // }
    manager_pub_ = nh.advertise<dmss::ManagerMsg>(manager_topic, 10);

    log_stream_ << std::fixed << std::setprecision(4);
    log_stream_ << "time,robot_id,msg_time,x,y,realx,realy,roll,pitch,gas,gashit,iter,state,message\n";
}

void Manager::loop() {
    double iter_rate = 100.0;
    ROS_INFO("Start loop. Rate: %.2f", iter_rate);
    ros::Rate rate(iter_rate);
    while (ros::ok()) {
        ros::spinOnce();
        rate.sleep();
    }
}

void Manager::record_log(const dmss::ManagerMsg::ConstPtr &msg) {
    log_stream_ << std::to_string(ros::Time::now().toSec()) << ","
        << msg->robotid << ","
        << std::to_string(msg->time) << ","
        << std::to_string(msg->robotx) << ","
        << std::to_string(msg->roboty) << ","
        << std::to_string(msg->robotrealx) << ","
        << std::to_string(msg->robotrealy) << ","
        << std::to_string(msg->robotroll) << ","
        << std::to_string(msg->robotpitch) << ","
        << std::to_string(msg->gas) << ","
        << std::to_string(msg->gashit) << ","
        << std::to_string(msg->iteration) << ","
        << msg->state << ","
        << msg->message << "\n";
}

void Manager::manager_callback(const dmss::ManagerMsg::ConstPtr &msg) {
    record_log(msg);

    if (msg->robotid == "manager") {
        return;
    }

    receive_once_ = true;
    dis2source_ = distance(msg->robotrealx, msg->robotrealy, source_x_, source_y_);
    double current_time = ros::Time::now().toSec();
    if (msg->iteration > iter_now_) {
        iter_now_ = msg->iteration;
    }
    ROS_INFO("RECEIVE Iter robot: %s iter: %d time: %.2f", msg->robotid.c_str(), msg->iteration, current_time);
    
    // start failed
    if (!running_ && current_time - start_time_ > 15.0) {
        ROS_INFO("Start failed. ROS Shutdown.");
        ros::shutdown();
    }

    // robot stuck
    if (robot_pose_.find(msg->robotid) == robot_pose_.end()) {
        robot_pose_[msg->robotid] = {msg->robotrealx, msg->robotrealy, current_time};
    } else {
        double dis = distance(msg->robotrealx, robot_pose_[msg->robotid][0], msg->robotrealy, robot_pose_[msg->robotid][1]);
        if (dis > 0.15) {
            robot_pose_[msg->robotid] = {msg->robotrealx, msg->robotrealy, current_time};
        }
        if (current_time - robot_pose_[msg->robotid][2] > 60.0) {
            if (std::find(stuck_robots_.begin(), stuck_robots_.end(), msg->robotid) == stuck_robots_.end()) {
                stuck_robots_.push_back(msg->robotid);
            }
            ROS_INFO("robot stuck robot: %s start time: %.2f stuck number: %ld", msg->robotid.c_str(), robot_pose_[msg->robotid][2], stuck_robots_.size());
            if (stuck_robots_.size() == robot_number_) {
                send_down_signal("ROBOT_STUCK", msg);
            }
        }
    }

    if (msg->state == "Iter") {
        // robot fall
        if (abs(msg->robotroll) > M_PI / 4 || abs(msg->robotpitch) > M_PI / 4) {
            send_down_signal("ROBOT_FALL", msg);
            ROS_INFO("robot fall roll: %.2f pitch: %.2f th: pi/4", msg->robotroll, msg->robotroll);
        }
        // reach max iteration
        if (iter_now_ >= max_iter_) {
            send_down_signal("REACH_MAX_ITER", msg);
        }
        // find source
        bool find = dis2source_ < source_th_;
        if (find) {
            send_down_signal("FIND_SOURCE", msg);
        }
    }

    if (msg->state == "Ready2Run") {
        if (std::find(ready2run_robots_.begin(), ready2run_robots_.end(), msg->robotid) == ready2run_robots_.end()) {
            ready2run_robots_.push_back(msg->robotid);
        }
        ROS_INFO("RECEIVE Ready2Run robot: %s ready_number: %ld/%d", msg->robotid.c_str(), ready2run_robots_.size(), robot_number_);
    }

    if (msg->state == "Ready2Terminate") {
        if (std::find(ready2terminate_robots_.begin(), ready2terminate_robots_.end(), msg->robotid) == ready2terminate_robots_.end()) {
            ready2terminate_robots_.push_back(msg->robotid);
        }
        ROS_INFO("RECEIVE Ready2Terminate robot_id: %s ready_number: %ld/%d", msg->robotid.c_str(), ready2terminate_robots_.size(), robot_number_);
    }

    if (msg->state == "Ready2Run" && ready2run_robots_.size() == robot_number_) {
        running_ = true;
        ROS_INFO("All Ready2Run robot_num: %ld", ready2run_robots_.size());
        dmss::ManagerMsg pub_msg;
        pub_msg.robotid = "manager";
        pub_msg.time = current_time;
        pub_msg.robotx = 0.0;
        pub_msg.roboty = 0.0;
        pub_msg.robotrealx = 0.0;
        pub_msg.robotrealy = 0.0;
        pub_msg.robotroll = 0.0;
        pub_msg.robotpitch = 0.0;
        pub_msg.gas = 0.0;
        pub_msg.gashit = 0.0;
        pub_msg.iteration = iter_now_;
        pub_msg.state = "Run";
        pub_msg.message = random_run_id_;
        manager_pub_.publish(pub_msg);
        ROS_INFO("SEND Run");
    }

    if (terminate_) {
        return;
    } 

    if (ready2terminate_robots_.size() == robot_number_) {
        ROS_INFO("All Ready2Terminate robot_num: %ld", ready2terminate_robots_.size());
        terminate_ = true;
        double t = current_time;

        std::string data_file = data_path_ + "/manager.csv";
        ROS_INFO("Save file: %s", data_file.c_str());
        std::ofstream log_file(data_file);
        log_file << log_stream_.str();
        log_file.close();

        std::string cp_ros_log_cmd = "cp -r ~/.ros/log/" + ros_run_id_ + " " + data_path_ + "/roglog 2>/dev/null";
        ROS_INFO("%s", cp_ros_log_cmd.c_str());
        system(cp_ros_log_cmd.c_str());

        std::string param_file = data_path_ + "/params.yaml";
        std::string save_params_cmd = "touch " + param_file + " && rosparam dump " + param_file;
        ROS_INFO("%s", save_params_cmd.c_str());
        system(save_params_cmd.c_str());

        size_t pos = data_path_.find_last_of('/');
        std::string dir_name = data_path_.substr(pos + 1);
        std::string zip_cmd = "cd " + data_path_ + "/.. && zip -rm " + dir_name + ".zip " + dir_name + " > /dev/null 2>&1";
        ROS_INFO("%s", zip_cmd.c_str());
        system(zip_cmd.c_str());

        ROS_INFO("ROS Shutdown");
        ros::shutdown();
    }
}

void Manager::send_down_signal(const std::string& event, const dmss::ManagerMsg::ConstPtr& msg) {
    ROS_INFO("Send down signal.");
    std::string make_dirs_cmd = "mkdir -p " + data_path_;
    ROS_INFO("%s", make_dirs_cmd.c_str());
    system(make_dirs_cmd.c_str());

    std::ostringstream result_str;
    result_str << std::fixed << std::setprecision(2)
                << "result:" << event << "\n"
                << "robot:" << msg->robotid << "\n"
                << "x:" << msg->robotrealx << "\n"
                << "y:" << msg->robotrealy << "\n"
                << "roll:" << msg->robotroll << "\n"
                << "pitch:" << msg->robotpitch << "\n"
                << "source_x:" << source_x_ << "\n"
                << "source_y:" << source_y_ << "\n"
                << "distance_to_source:" << dis2source_ << "\n"
                << "iteration:" << iter_now_ << "\n"
                << "max_iter:" << max_iter_ << "\n"
                << "stuck_start_time:" << robot_pose_[msg->robotid][2] << "\n"
                << "time:" << ros::Time::now().toSec() << "\n"
                << "run_id:" << random_run_id_ << "\n"
                << "ros_run_id:" << ros_run_id_;
    std::string result = result_str.str();
    ROS_INFO("%s", result.c_str());
    std::string result_file = data_path_ + "/result.txt";
    ROS_INFO("Save file: %s", result_file.c_str());
    std::ofstream file(result_file);
    if (file.is_open()) {
        file << result;
        file.close();
    } else {
        ROS_ERROR("Unable to open file");
    }

    dmss::ManagerMsg pub_msg;
    pub_msg.robotid = "manager";
    pub_msg.time = ros::Time::now().toSec();
    pub_msg.robotx = 0.0;
    pub_msg.roboty = 0.0;
    pub_msg.robotrealx = 0.0;
    pub_msg.robotrealy = 0.0;
    pub_msg.robotroll = 0.0;
    pub_msg.robotpitch = 0.0;
    pub_msg.gas = 0.0;
    pub_msg.gashit = 0.0;
    pub_msg.iteration = iter_now_;
    pub_msg.state = "Done";
    pub_msg.message = random_run_id_;
    manager_pub_.publish(pub_msg);
    ROS_INFO("SEND Done");
}

int main(int argc, char** argv) {
    ros::init(argc, argv, "dmss_manager_node");
    Manager manager;
    manager.loop();

    return 0;
}
