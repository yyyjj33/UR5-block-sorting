#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <example_interfaces/msg/bool.hpp>
#include <ur5_interfaces/msg/joints.hpp>
#include <ur5_interfaces/msg/pose.hpp>
#include <ur5_interfaces/msg/blocks.hpp>
#include <ur5_interfaces/msg/block.hpp>

#include <std_msgs/msg/string.hpp>
#include <sensor_msgs/msg/joint_state.hpp>


using MoveGroupInterface = moveit::planning_interface::MoveGroupInterface;
using Bool = example_interfaces::msg::Bool;
using Joints = ur5_interfaces::msg::Joints;
using Pose = ur5_interfaces::msg::Pose;
using Blocks = ur5_interfaces::msg::Blocks;
using Block = ur5_interfaces::msg::Block;
using namespace std::placeholders;

using String = std_msgs::msg::String;
using JointState = sensor_msgs::msg::JointState;

#include <sstream>
#include <vector>

struct targetplace{
    double y;
    double z;
};

class Commander
{
public:
    Commander(std::shared_ptr<rclcpp::Node> node)
    {
        node_=node;
        target_color_ = node_->declare_parameter<std::string>("target_color", "R");

        arm_ = std::make_shared<MoveGroupInterface>(node_,"arm");
        arm_ -> setMaxVelocityScalingFactor(1.0);
        arm_ -> setMaxAccelerationScalingFactor(1.0);
        gripper_=std::make_shared<MoveGroupInterface>(node_,"gripper");
        gripper_ -> setMaxVelocityScalingFactor(1.0);
        gripper_ -> setMaxAccelerationScalingFactor(1.0);

        open_gripper_sub_ = node_ -> create_subscription<Bool>(
            "open_gripper",10,std::bind(&Commander::OpenGripperCallback,this,_1)
        );
        gotojointtarget_arm_sub_ = node_ -> create_subscription<Joints>(
            "gotojoint_arm",10,std::bind(&Commander::GotoJointTargetCallback,this,_1)
        );
        gotoposetarget_arm_sub_ = node_ -> create_subscription<Pose>(
            "gotopose_arm",10,std::bind(&Commander::GotoPoseTargetCallback,this,_1)
        );

        color_sub_ = node_->create_subscription<Blocks>(
            "/color_coordinates",10,std::bind(&Commander::ColorSubCallback,this,_1)
        );
        joint_state_sub_ = node ->create_subscription<JointState>(
            "/joint_states",10,std::bind(&Commander::JointStateSubCallback,this,_1)
        );
    }

    void goToNamedTarget(const std::string &name)
    {
        gripper_->setStartStateToCurrentState();
        arm_ ->setStartStateToCurrentState();
        arm_ ->setNamedTarget(name);
        planAndExecute(arm_);
    }

    void goToJointTarget(const std::vector<double> &joints)
    {
        arm_ -> setStartStateToCurrentState();
        arm_ -> setJointValueTarget(joints);
        planAndExecute(arm_);
    }
    void goTOJoint_gripperTarget(const std::vector<double>& joints){
        gripper_ ->setStartStateToCurrentState();
        gripper_ ->setJointValueTarget(joints);
        planAndExecute(gripper_);
    }

    void goToPoseTarget(double x, double y, double z, 
                        double roll, double pitch ,double yaw, bool cartesian_path=false)
    {
        tf2::Quaternion q;
        q.setRPY(roll,pitch,yaw);
        q=q.normalize();

        geometry_msgs::msg::PoseStamped target_pose;
        target_pose.header.frame_id = "base_link";
        target_pose.pose.position.x = x;
        target_pose.pose.position.y = y;
        target_pose.pose.position.z = z;
        target_pose.pose.orientation.x = q.getX();
        target_pose.pose.orientation.y = q.getY();
        target_pose.pose.orientation.z = q.getZ();
        target_pose.pose.orientation.w = q.getW();

        arm_ -> setStartStateToCurrentState();

        if(!cartesian_path){
            arm_ -> setPoseTarget(target_pose);
            planAndExecute(arm_);
        }else{
            std::vector<geometry_msgs::msg::Pose> wayjoints;
            wayjoints.push_back(target_pose.pose);
            moveit_msgs::msg::RobotTrajectory trajectory;
             
            double fraction = arm_ ->computeCartesianPath(wayjoints,0.01,0.0,trajectory);
            if(fraction){
                arm_->execute(trajectory);
            }
        }
        
    }

    void openGripper()
    {
        gripper_ -> setStartStateToCurrentState();
        gripper_ -> setNamedTarget("gripper_open");
        planAndExecute(gripper_);
    }

    void closeGripper()
    {
        gripper_ -> setStartStateToCurrentState();
        gripper_ -> setNamedTarget("gripper_closed");
        planAndExecute(gripper_);
    }

    void halfcloseGripper(){
        gripper_ -> setStartStateToCurrentState();
        gripper_ -> setNamedTarget("gripper_half_closed");
        planAndExecute(gripper_);
    }

    void WaitforGripperOpen(){
        auto target_map = gripper_ ->getNamedTargetValues("gripper_open");
        auto target_value = target_map["gripper_left_finger_joint"];
        double tolerance = 0.1;
        float timeout_sec = 5.0;
        //judge if fully opend
        auto start =std::chrono::steady_clock::now();
        //set rate
        rclcpp::Rate rate(10);
        while(rclcpp::ok()){
            if(std::fabs(gripper_finger_value-target_value) <= tolerance){
                RCLCPP_INFO(node_->get_logger(),"Gripper fully opend");
                return;
            }
            auto elapsed = std::chrono::duration<float>(std::chrono::steady_clock::now()-start).count();
            if(elapsed > timeout_sec){
                RCLCPP_WARN(node_->get_logger(), "WaitforGripperOpen timeout");
                break;
            }
            rate.sleep();
        }
    }

    void WaitforGripperClosed(){
        auto target_map = gripper_->getNamedTargetValues("gripper_closed");
        auto target_value = target_map["gripper_left_finger_joint"];
        double tolerance = 0.1;
        float timeout_sec = 5.0;
        auto start = std::chrono::steady_clock::now();
        rclcpp::Rate rate(10);
        while(rclcpp::ok()){
            if(std::fabs(gripper_finger_value-target_value)<=tolerance){
                RCLCPP_INFO(node_->get_logger(),"gripper fully closed");
                return;
            }
            auto elapsed = std::chrono::duration<float>(std::chrono::steady_clock::now()-start).count();
            if(elapsed >timeout_sec){
                RCLCPP_WARN(node_->get_logger(),"WaitforGripperClose timeout");
            }
            rate.sleep();
        }
    }

    void EnsureGraspBox(){
        double threshold = 0.02;
        float timeout_sec = 5.0;
        float stable_duration = 1.0;
        auto start = std::chrono::steady_clock::now();//for timeout_sec
        auto stable_start = start;//for stable_duration
        double last_value = std::numeric_limits<double>::quiet_NaN();

        rclcpp::Rate rate(10);
        while(rclcpp::ok()){
            double current_value = gripper_finger_value;
            if(std::isnan(last_value) || std::fabs(current_value - last_value)<threshold){
                if(std::isnan(last_value)){
                    stable_start = std::chrono::steady_clock::now();
                }else{
                    auto elapsed_stable = std::chrono::duration<float>(std::chrono::steady_clock::now()-stable_start).count();
                    if(elapsed_stable>=stable_duration){
                        RCLCPP_INFO(node_->get_logger(),"Grasp successful");
                        return;
                    }
                }
            }else{
                stable_start = std::chrono::steady_clock::now();
            }
            last_value = current_value;
            auto elapsed_total = std::chrono::duration<float>(std::chrono::steady_clock::now()-start).count();
            if(elapsed_total > timeout_sec){
                RCLCPP_WARN(node_->get_logger(), "Grasp may have failed");
                return;
            }
            rate.sleep();
        }
    }

    void CartesianPath_Z(double z){
        //test
        geometry_msgs::msg::Pose arm_pose = arm_ ->getCurrentPose().pose;
        arm_pose.position.z += z;

        std::vector<geometry_msgs::msg::Pose> waypoints;
        waypoints.push_back(arm_pose);

        moveit_msgs::msg::RobotTrajectory trajectory;
        double fraction = arm_ ->computeCartesianPath(waypoints,0.01,0.0,trajectory);
        if(fraction==1){
            arm_->execute(trajectory);
        }
    }

private:
    void planAndExecute(const std::shared_ptr<MoveGroupInterface> &interface)
    {
        MoveGroupInterface::Plan plan;
        bool success= (interface->plan(plan)==moveit::core::MoveItErrorCode::SUCCESS);
        if(success){
            interface->execute(plan);
        }
    }

    //get gripper finger joint state
    void JointStateSubCallback(const JointState &msg){
        for(size_t i=0;i<msg.name.size();i++){
            if(msg.name[i]=="gripper_left_finger_joint"){
                gripper_finger_value=msg.position[i];
            }
        }
    }

    void ColorSubCallback(const Blocks &msg){
        if(task_running_){
            RCLCPP_DEBUG(node_->get_logger(), "Task running, skip new color msg");
            return;
        }
        if(msg.blocks.empty()){
            RCLCPP_DEBUG(node_->get_logger(),"Blocks is empty,skip");
            return;
        }
        //
        //std::string data = msg.blocks[0];
        //choose biggest one from the toCblocks_list
        size_t block_nums = msg.blocks.size();
        Block target = msg.blocks[0];
        for(auto blk:msg.blocks){
            if(blk.w>target.w){
                target = blk;
            }
        }

        std::string color = target.color;
        double x = target.x;
        double y =target.y;
        double z = target.z;
        double width = target.w;

        //std::string data = msg.data;
        // std::vector<std::string> parts;
        // std::stringstream ss(data);
        // std::string item;
        // while(std::getline(ss,item,',')){
        //     parts.push_back(item);
        // }
        // if(parts.size()!=5){
        //     RCLCPP_WARN(node_->get_logger(), "Invalid format: %s", data.c_str());
        //     return;
        // }
        // std::string color = parts[0];
        // double x = std::stod(parts[1]);
        // double y = std::stod(parts[2]);
        // double z = std::stod(parts[3]);
        // double width = std::stod(parts[4]);
        // if(color != target_color_){
        //         RCLCPP_DEBUG(node_->get_logger(), "Ignored color: %s", color.c_str());
        //         return;
        // }
        RCLCPP_INFO(node_->get_logger(), "Target color detected! locate at (%.3f, %.3f, %.3f),width:%.3f", x,y,z,width);
        task_running_ = true;
        std::thread([this, x, y, z,color,width,block_nums]()
                    {
                        Pick_and_Place(x, y, z,color,width);
                        if(block_nums == 1){
                            goToNamedTarget("home");
                        }
                        RCLCPP_INFO(node_->get_logger(), "Already picked up target, ignoring new coordinates.");
                        task_running_ = false;
                        //color_sub_.reset();
                    })
            .detach();
    }

    void Pick_and_Place(double x,double y,double z,std::string color,double width){
        z+=0.28;
        goToPoseTarget(x,y,z,3.14,0.0,0.0);

        //action2
        openGripper();
        WaitforGripperOpen();

        
        //action3
        CartesianPath_Z(-0.20);

        //action4
        //halfcloseGripper();
        double joint = 0.062-width/2;
        goTOJoint_gripperTarget({joint,-joint});
        EnsureGraspBox();

        //action5
        CartesianPath_Z(0.20);

        //action6
        goToPoseTarget(0.65,0.6+color_place_mp[color].y,0.28,3.14,0.0,0.0);

        //action7
        CartesianPath_Z(-0.1+color_place_mp[color].z);
        color_place_mp[color].z+=width;
        //action8
        openGripper();
        WaitforGripperOpen();

        //action9
        CartesianPath_Z(0.2);

        //action10 move to pick function
        
    }

    void OpenGripperCallback(const Bool &msg)
    {
        if(msg.data){
            openGripper();
        }else{
            closeGripper();
        }
    }

    void GotoJointTargetCallback(const Joints &msg)
    {
        goToJointTarget(msg.joints);
    } 

    void GotoPoseTargetCallback(const Pose &msg)
    {
        goToPoseTarget(msg.x,msg.y,msg.z,
                      msg.roll,msg.pitch,msg.yaw,msg.cartesian_path);
    }

    std::shared_ptr<rclcpp::Node> node_;
    std::shared_ptr<MoveGroupInterface> arm_;
    std::shared_ptr<MoveGroupInterface> gripper_;

    rclcpp::Subscription<Bool>::SharedPtr open_gripper_sub_;
    rclcpp::Subscription<Joints>::SharedPtr gotojointtarget_arm_sub_;
    rclcpp::Subscription<Pose>::SharedPtr gotoposetarget_arm_sub_;
    rclcpp::Subscription<Blocks>::SharedPtr color_sub_;
    rclcpp::Subscription<JointState>::SharedPtr joint_state_sub_;

    std::string target_color_;
    double gripper_finger_value;

    //state control
    bool task_running_{false};

    std::unordered_map<std::string,targetplace> color_place_mp={
        {"R",{-0.3,0}},
        {"G",{0.0,0}},
        {"B",{0.3,0}}
    };
};

int main(int argc, char **argv){
    rclcpp::init(argc,argv);
    //use sim time
    rclcpp::NodeOptions node_options;
    node_options.append_parameter_override("use_sim_time", true);

    auto node=std::make_shared<rclcpp::Node>("commander",node_options);
    auto commander=Commander(node);
    //add excutor
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner([&executor]()
                        { executor.spin(); });


    while (rclcpp::ok())
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    spinner.join();
    // rclcpp::executors::SingleThreadedExecutor executor;
    // executor.add_node(node);
    // auto spinner = std::thread([&executor]() {executor.spin();});

    rclcpp::shutdown();
    return 0;
}