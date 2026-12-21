#pragma once

#include <ros/ros.h>
#include <dmss/ManagerMsg.h>
#include <boost/uuid/uuid.hpp>
#include <boost/uuid/uuid_generators.hpp>
#include <boost/uuid/uuid_io.hpp>
#include <fstream>
#include <sstream>

double distance(double x1, double y1, double x2, double y2) {
    return std::sqrt((x1 - x2) * (x1 - x2) + (y1 - y2) * (y1 - y2));
}

class Manager {
public:
    Manager();
    void loop();
    
private:
    int robot_number_;
    int max_iter_;
    double source_x_;
    double source_y_;
    double source_th_;
    double stuck_th_;
    std::string data_path_;
    std::string ros_run_id_;
    std::string random_run_id_;

    double start_time_;
    bool receive_once_ = false;
    bool running_ = false;
    bool terminate_ = false;
    int iter_now_ = 0;
    double dis2source_;
    std::map<std::string, std::vector<double>> robot_pose_;
    std::vector<std::string> stuck_robots_;
    std::vector<std::string> ready2run_robots_;
    std::vector<std::string> ready2terminate_robots_;
    std::string result_;

    ros::Subscriber manager_sub_;
    ros::Publisher manager_pub_;

    std::ostringstream log_stream_;

    void record_log(const dmss::ManagerMsg::ConstPtr& msg);
    void manager_callback(const dmss::ManagerMsg::ConstPtr& msg);
    void send_down_signal(const std::string& event, const dmss::ManagerMsg::ConstPtr& msg);
};
