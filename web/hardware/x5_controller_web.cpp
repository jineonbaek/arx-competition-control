#include "arm_trajectory.hpp"
#include "arx_x5_src/interfaces/InterfacesThread.hpp"
#include <rclcpp/rclcpp.hpp>
#include <arx5_arm_msg/msg/robot_status.hpp>
#include <arx5_arm_msg/msg/robot_cmd.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <nlohmann/json.hpp>
#include <fstream>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/socket.h>
#include <sys/file.h>
#include <unistd.h>
#include <fcntl.h>
#include <algorithm>
#include <chrono>
#include <limits>
#include <thread>
#include <link.h>
using Clock=std::chrono::steady_clock;
constexpr auto ROOT="/home/arx/arx-competition-control";
class ArmCanFeedback {
  int fd_;
  std::array<Clock::time_point,7> received_{};
public:
  explicit ArmCanFeedback(const std::string& can) {
    fd_=socket(PF_CAN,SOCK_RAW|SOCK_NONBLOCK|SOCK_CLOEXEC,CAN_RAW);
    sockaddr_can addr{};addr.can_family=AF_CAN;addr.can_ifindex=if_nametoindex(can.c_str());
    if(fd_<0 || !addr.can_ifindex || bind(fd_,reinterpret_cast<sockaddr*>(&addr),sizeof(addr))<0) throw std::runtime_error("Cannot monitor "+can);
  }
  ~ArmCanFeedback(){close(fd_);}
  bool fresh() {
    can_frame frame{};iovec io{&frame,sizeof(frame)};msghdr msg{};msg.msg_iov=&io;msg.msg_iovlen=1;
    for(int count=0;count<4096;++count) {
      msg.msg_flags=0;
      if(recvmsg(fd_,&msg,MSG_DONTWAIT)!=sizeof(frame)) break;
      if(frame.can_id&(CAN_EFF_FLAG|CAN_RTR_FLAG|CAN_ERR_FLAG)) continue;
      // Linux marks host-generated loopback with MSG_DONTROUTE; it is not motor feedback.
      int index=arm_feedback_index(frame.can_id,frame.can_dlc,frame.data[0],msg.msg_flags&MSG_DONTROUTE);
      if(index>=0) received_[index]=Clock::now();
    }
    auto now=Clock::now();
    return std::all_of(received_.begin(),received_.end(),[&](auto t){return t!=Clock::time_point{} && now-t<std::chrono::milliseconds(300);});
  }
};
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  auto node=rclcpp::Node::make_shared("x5_web_controller");
  std::string side=node->declare_parameter("side",std::string(""));
  if(side!="left" && side!="right") throw std::runtime_error("side must be left or right");
  std::string sdk_path;
  dl_iterate_phdr([](dl_phdr_info* info,size_t,void* result) {
    std::string path=info->dlpi_name;
    if(path.find("/libarx_x5_src.so")!=std::string::npos)*static_cast<std::string*>(result)=path;
    return 0;
  },&sdk_path);
  const bool no_home_sdk=sdk_path==std::string(ROOT)+"/web/hardware/sdk-no-home/libarx_x5_src.so";
  if(side=="right" && !no_home_sdk) {
    RCLCPP_ERROR(node->get_logger(),"Right startup refused before CAN/SDK construction: verified no-home SDK required");
    rclcpp::shutdown();return 2;
  }
  const std::string can=side=="left"?"can1":"can3";
  std::ifstream file(std::string(ROOT)+"/web/config/control.json");
  auto config=nlohmann::json::parse(file).at("arms").at(side);
  ArmLimits limits{config.at("joint_limits_deg").get<decltype(ArmLimits::degrees)>(),config.at("gripper_limits_raw").get<decltype(ArmLimits::gripper)>(),config.at("max_delta_deg").get<double>()};
  // No trajectory endpoint exists until a separately reviewed execution policy is installed.
  std::unique_ptr<ArmTrajectory> trajectory;
  if(config.contains("trajectory_policy")) {
    const auto& p=config.at("trajectory_policy");
    trajectory=std::make_unique<ArmTrajectory>(limits,TrajectoryPolicy{
      p.at("speed_deg_s"),p.at("acceleration_deg_s2"),p.at("start_tolerance_deg"),
      p.at("tracking_tolerance_deg"),p.at("max_tick_gap_s"),p.at("lease_s"),
      p.at("max_duration_s"),p.at("start_speed_deg_s")});
  }
  int lock=open((std::string(ROOT)+"/web/hardware/runtime/"+can+".lock").c_str(),O_CREAT|O_RDWR|O_CLOEXEC,0600);
  if(lock<0 || flock(lock,LOCK_EX|LOCK_NB)!=0) throw std::runtime_error(can+" controller already running");
  ArmCanFeedback monitor(can);
  std::string urdf=std::string(ROOT)+"/repos/ARX_X5/ROS2/X5_ws/src/arx_x5_ros2/arx_x5_controller/x5_2025.urdf";
  auto arm=std::make_unique<arx::x5::InterfacesThread>(urdf,can,2);
  arm->arx_x(500,2000,10);
  arm->setArmStatus(2);
  arm->setHomePositions(std::vector<double>(6,0));
  auto pub=node->create_publisher<arx5_arm_msg::msg::RobotStatus>(config.at("state_topic").get<std::string>(),1);
  auto ready_pub=node->create_publisher<std_msgs::msg::Bool>("/web/"+side+"/ready",1);
  auto ack_pub=node->create_publisher<std_msgs::msg::String>(config.at("command_result_topic").get<std::string>(),10);
  double speed=config.at("joint_speed_deg_s").get<double>();
  if(!std::isfinite(speed) || speed<=0 || speed>5.7) throw std::runtime_error("Invalid joint speed");
  std::array<double,6> automatic_speed{};
  automatic_speed.fill(speed);
  if(config.contains("automatic_joint_speed_deg_s"))
    automatic_speed=config.at("automatic_joint_speed_deg_s").get<std::array<double,6>>();
  for(double value:automatic_speed)
    if(!std::isfinite(value)||value<=0)throw std::runtime_error("Invalid automatic joint speed");
  auto active_speed=automatic_speed;
  active_speed.fill(speed);
  bool initialized=false,healthy=false,was_fresh=false,seen_feedback=false,fault_latched=false;
  bool joint_active=false;
  int current_mode=2;
  std::vector<double> reference(6,0),goal(6,0);
  bool reference_from_trajectory=false;
  double gripper_target=std::numeric_limits<double>::quiet_NaN();
  double held_gripper_feedback=gripper_target;
  double held_gripper_target=gripper_target;
  auto last_step=Clock::now();
  auto seconds=[](){return std::chrono::duration<double>(Clock::now().time_since_epoch()).count();};
  const std::string driver_instance=std::to_string(getpid())+"-"+std::to_string(Clock::now().time_since_epoch().count());
  uint64_t command_epoch=0;
  auto trajectory_pub=node->create_publisher<std_msgs::msg::String>("/web/"+side+"/trajectory_status",1);
  auto publish_trajectory=[&](){
    std_msgs::msg::String msg;
    nlohmann::json state{{"driver_instance",driver_instance},{"command_epoch",command_epoch},
      {"enabled",bool(trajectory)},{"request_id",trajectory?trajectory->id():""},
      {"status",trajectory?trajectory->status():"disabled"},{"reason",trajectory?trajectory->reason():""},
      {"ready",healthy},{"manual_joint_active",joint_active}};
    state["startup_no_home_sdk"]=no_home_sdk;
    if(initialized && current_mode==5 && std::isfinite(gripper_target)) {
      state["joint_reference_rad"]=reference;
      state["gripper_target_raw"]=gripper_target;
      state["reference_from_trajectory"]=reference_from_trajectory;
    }
    msg.data=state.dump();
    trajectory_pub->publish(msg);
  };
  auto hold=[&](){
    auto p=arm->getJointPositons();
    if(p.size()!=7 || !std::all_of(p.begin(),p.end(),[](double v){return std::isfinite(v);})) return false;
    held_gripper_feedback=p[6];
    held_gripper_target=gripper_hold_target(limits,p[6],gripper_target);
    gripper_target=held_gripper_target;
    joint_active=false;reference.assign(p.begin(),p.begin()+6);goal=reference;reference_from_trajectory=false;
    arm->setJointPositions(reference);arm->setCatch(gripper_target);arm->setArmStatus(5);current_mode=5;return true;
  };
  auto stop_reference=[&](const std::string& reason){
    ++command_epoch;
    if(trajectory) trajectory->cancel(reason);
    joint_active=false;
    bool held=healthy && monitor.fresh() && hold();
    if(!held){arm->setArmStatus(2);current_mode=2;}
    else RCLCPP_INFO(node->get_logger(),
      "%s stop hold (%s): gripper feedback %.6f, target %.6f",side.c_str(),reason.c_str(),
      held_gripper_feedback,held_gripper_target);
    publish_trajectory();return held;
  };
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr trajectory_sub;
  if(trajectory) trajectory_sub=node->create_subscription<std_msgs::msg::String>("/web/"+side+"/trajectory",1,
    [&](std_msgs::msg::String::ConstSharedPtr msg){
      std::string id,reason;bool heartbeat=false,started=false;
      try {
        if(msg->data.size()>262144) throw std::invalid_argument("Trajectory payload too large");
        auto request=nlohmann::json::parse(msg->data);
        id=request.at("request_id").get<std::string>();
        if(id.size()>64)throw std::invalid_argument("Invalid request ID");
        if(request.at("driver_instance")!=driver_instance)throw std::invalid_argument("Stale driver instance");
        const auto kind=request.at("kind").get<std::string>();
        if(kind=="keepalive") {
          heartbeat=true;bool was_active=trajectory->active();
          if(!trajectory->keepalive(id,seconds())) {
            if(was_active&&!trajectory->active())stop_reference(trajectory->reason());
            throw std::invalid_argument("Trajectory lease inactive or expired");
          }
        } else if(kind=="start") {
          if(request.at("command_epoch")!=command_epoch)throw std::invalid_argument("Stale command epoch");
          if(!healthy||!monitor.fresh()||joint_active)throw std::invalid_argument("Arm not ready or manual motion active");
          if(current_mode!=5)throw std::invalid_argument("Loaded trajectory requires existing position hold");
          if(request.contains("reference_policy")&&side!="right")
            throw std::invalid_argument("DemoDay reference policy is right-arm only");
          auto actual=arm->getJointPositons();
          // Preserve the already-issued load-supporting reference, including
          // its servo deflection. Never reset to measured joints at handoff.
          auto retained=trajectory->start_held(request,actual,reference,seconds());started=true;
          ++command_epoch;
          gripper_target=gripper_hold_target(limits,actual[6],gripper_target);
          joint_active=false;reference=retained;goal=reference;reference_from_trajectory=true;
          // Already in mode 5: do not reinitialize the SDK position controller.
          arm->setJointPositions(reference);arm->setCatch(gripper_target);
        } else throw std::invalid_argument("Unsupported trajectory command");
      } catch(const std::exception& error){
        reason=error.what();if(started)stop_reference("dispatch_failed");
      }
      // Successful keepalives do not flood the shared command acknowledgement channel.
      if(!heartbeat||!reason.empty()) {
        std_msgs::msg::String ack;
        ack.data=nlohmann::json{{"request_id",id.substr(0,64)},{"ok",reason.empty()},
          {"message",reason.empty()?"Driver accepted trajectory":reason},{"kind","trajectory"}}.dump();
        ack_pub->publish(ack);
      }
      publish_trajectory();
    });
  auto sub=node->create_subscription<arx5_arm_msg::msg::RobotCmd>(config.at("command_topic").get<std::string>(),1,
    [&](arx5_arm_msg::msg::RobotCmd::ConstSharedPtr msg){
      auto separator=msg->header.frame_id.find('|');
      std::string kind=msg->header.frame_id.substr(0,separator);
      std::string id=separator==std::string::npos?"":msg->header.frame_id.substr(separator+1);
      std::vector<double> target(msg->joint_pos.begin(),msg->joint_pos.end());
      auto actual=arm->getJointPositons();
      std::string reason;
      if(!healthy || !monitor.fresh()) reason="Arm driver not ready or CAN feedback stale";
      else if(trajectory && trajectory->active()) reason="Trajectory active; use arm stop first";
      else if(kind=="gripper") {
        if(msg->mode!=5 || !limits.valid_gripper(msg->gripper)) reason="Gripper target outside software limits";
      } else if(kind=="arm.joints" || kind=="arm.joints.auto") {
        if(msg->mode!=5 || !limits.valid(target,limits.gripper[1],actual,5)) reason="Joint target outside software limits";
      } else if(kind=="arm.mode") {
        if(msg->mode<0 || msg->mode>3) reason="Unsupported manual mode";
      } else reason="Unsupported command kind";
      if(reason.empty()) {
        ++command_epoch;
        if(kind=="gripper") {
          // Gripper commands preserve the arm goal; 0 is a valid close target.
          gripper_target=msg->gripper;
          if(current_mode!=5) {joint_active=false;reference.assign(actual.begin(),actual.begin()+6);goal=reference;arm->setJointPositions(reference);}
          arm->setCatch(msg->gripper);arm->setArmStatus(5);current_mode=5;
        } else if(kind=="arm.joints" || kind=="arm.joints.auto") {
          reference_from_trajectory=false;
          active_speed=automatic_speed;
          if(kind=="arm.joints")active_speed.fill(speed);
          reference.assign(actual.begin(),actual.begin()+6);goal=target;joint_active=true;last_step=Clock::now();
          arm->setJointPositions(reference);arm->setArmStatus(5);current_mode=5;
        } else {joint_active=false;
          reference_from_trajectory=false;
          gripper_target=std::numeric_limits<double>::quiet_NaN();
          arm->setArmStatus(msg->mode);current_mode=msg->mode;}
      }
      std_msgs::msg::String ack;
      ack.data=nlohmann::json{{"request_id",id},{"ok",reason.empty()},{"message",reason.empty()?"Driver accepted target":reason}}.dump();ack_pub->publish(ack);
      if(reason.empty()) RCLCPP_INFO(node->get_logger(),"Accepted %s %s",side.c_str(),kind.c_str());
      else RCLCPP_WARN(node->get_logger(),"Rejected %s %s: %s",side.c_str(),kind.c_str(),reason.c_str());
    });
  auto stop=node->create_service<std_srvs::srv::Trigger>("/web/"+side+"/stop",
    [&](std_srvs::srv::Trigger::Request::SharedPtr,std_srvs::srv::Trigger::Response::SharedPtr response){
      response->success=stop_reference("manual_stop");
      response->message=response->success?"Holding measured arm and gripper positions":"Feedback unavailable; requested damping";
    });
  unsigned status_ticks=0;
  auto timer=node->create_wall_timer(std::chrono::milliseconds(10),[&](){
    bool fresh=monitor.fresh();
    auto errors=arm->getErrorCode();
    bool no_error=std::all_of(errors.begin(),errors.end(),[](int x){return x==0;});
    auto pos=arm->getJointPositons(),vel=arm->getJointVelocities(),cur=arm->getJointCurrent();
    auto finite=[](const auto& values){return values.size()==7 && std::all_of(values.begin(),values.end(),[](double x){return std::isfinite(x);});};
    bool valid=finite(pos) && finite(vel) && finite(cur);
    if(fresh && valid && no_error && !initialized && !fault_latched){initialized=hold();RCLCPP_INFO(node->get_logger(),"%s measured-position hold initialized",side.c_str());}
    healthy=fresh && valid && no_error && initialized && !fault_latched;
    if((!fresh && was_fresh) || ((!no_error || !valid) && seen_feedback)) {
      if(!fault_latched)++command_epoch;
      arm->setArmStatus(2);current_mode=2;initialized=false;fault_latched=true;joint_active=false;healthy=false;
    }
    if(fresh!=was_fresh) RCLCPP_INFO(node->get_logger(),"%s CAN feedback %s",side.c_str(),fresh?"fresh":"stale");
    was_fresh=fresh;seen_feedback|=fresh;
    std_msgs::msg::Bool ready;ready.data=healthy;ready_pub->publish(ready);
    if(trajectory && trajectory->active()) {
      auto next=trajectory->tick(seconds(),pos,healthy);
      if(trajectory->status()=="failed")stop_reference(trajectory->reason());
      else if(!next.empty()){reference=next;goal=next;arm->setJointPositions(reference);}
    }
    if(status_ticks++%10==0)publish_trajectory();
    if(!fresh || !valid) return;
    if(healthy && joint_active) {
      auto now=Clock::now();double dt=std::min(.02,std::chrono::duration<double>(now-last_step).count());last_step=now;
      reference=limits.advance(reference,goal,pos,active_speed,dt);arm->setJointPositions(reference);
      if(reference==goal) joint_active=false;
    }
    auto xyz=arx::solve::Isometry2Xyzrpy(arm->getEndPose());
    if(xyz.size()!=6 || !std::all_of(xyz.begin(),xyz.end(),[](double x){return std::isfinite(x);})) return;
    arx5_arm_msg::msg::RobotStatus msg;msg.header.stamp=node->now();
    std::copy(pos.begin(),pos.end(),msg.joint_pos.begin());std::copy(vel.begin(),vel.end(),msg.joint_vel.begin());
    std::copy(cur.begin(),cur.end(),msg.joint_cur.begin());std::copy(xyz.begin(),xyz.end(),msg.end_pos.begin());pub->publish(msg);
  });
  RCLCPP_INFO(node->get_logger(),"%s X5 2025 dedicated web driver started on %s",side.c_str(),can.c_str());
  rclcpp::spin(node);
  arm->setArmStatus(2);std::this_thread::sleep_for(std::chrono::milliseconds(30));arm.reset();
  close(lock);return 0;
}
