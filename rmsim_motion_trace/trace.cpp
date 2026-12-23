// Passive DDS timing capture. No control publishers or service clients.
#include <chrono>
#include <cstdio>
#include <memory>
#include <vector>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "chassis_controllers/msg/chassis_control.hpp"
#include "custom_msgs/msg/read_lk_motor.hpp"
#include "custom_msgs/msg/read_lk_motor_multi.hpp"
#include "custom_msgs/msg/write_lk_motor_broadcast_current_control.hpp"

class Recorder : public rclcpp::Node {
  FILE *fp_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs_;
  rclcpp::TimerBase::SharedPtr flush_;
  template<class T,class F> void listen(const char* topic,const char* tag,F values) {
    subs_.push_back(create_subscription<T>(topic,rclcpp::SensorDataQoS().keep_last(16),
      [this,tag,values](typename T::ConstSharedPtr m, const rclcpp::MessageInfo & info) {
        auto now=std::chrono::system_clock::now().time_since_epoch();
        long long recv=std::chrono::duration_cast<std::chrono::nanoseconds>(now).count();
        long long pub=info.get_rmw_message_info().source_timestamp;
        std::fprintf(fp_,"%s,%lld,%lld,",tag,recv,pub);
        values(fp_,*m);
      }));
  }
public:
  explicit Recorder(FILE *fp) : Node("motion_trace"), fp_(fp) {
    std::fprintf(fp_,"stream,receipt_ns,dds_source_ns,header_ns,value0,value1,value2,value3,value4,value5,value6,value7,value8,value9,value10,value11\n");
    using Twist=geometry_msgs::msg::Twist;
    using Stamped=geometry_msgs::msg::TwistStamped;
    using Odom=nav_msgs::msg::Odometry;
    using Wheels=custom_msgs::msg::ReadLkMotorMulti;
    using Current=custom_msgs::msg::WriteLkMotorBroadcastCurrentControl;
    using Chassis=chassis_controllers::msg::ChassisControl;
    using Yaw=custom_msgs::msg::ReadLkMotor;
    const auto twist=[](FILE *f,const Twist &m){
        std::fprintf(f,"0,%.6f,%.6f,%.6f\n",m.linear.x,m.linear.y,m.angular.z);};
    listen<Twist>("cmd_vel_controller","raw",twist);
    listen<Twist>("cmd_vel_nav2_result","smooth",twist);
    listen<Stamped>("cmd_vel","adapter",[](FILE *f,const Stamped &m){
        std::fprintf(f,"%lld,%.6f,%.6f,%.6f\n",(long long)rclcpp::Time(m.header.stamp).nanoseconds(),
        m.twist.linear.x,m.twist.linear.y,m.twist.angular.z);});
    listen<Chassis>("chassis_command","chassis",[](FILE *f,const Chassis &m){
        std::fprintf(f,"0,%.5f,%.5f,%.5f,%d,%d\n",m.x_speed,m.y_speed,m.spin_speed,m.emergency_stop,m.power_limit);});
    auto current=[](FILE *f,const Current &m){
        std::fprintf(f,"0,%d,%d,%d,%d\n",m.motor1_cmd,m.motor2_cmd,m.motor3_cmd,m.motor4_cmd);};
    auto motors=[](FILE *f,const Wheels &m){
        std::fprintf(f,"%lld,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d\n",(long long)rclcpp::Time(m.header.stamp).nanoseconds(),
        m.motor1_speed,m.motor2_speed,m.motor3_speed,m.motor4_speed,
        m.motor1_encoder,m.motor2_encoder,m.motor3_encoder,m.motor4_encoder,
        m.motor1_current,m.motor2_current,m.motor3_current,m.motor4_current);};
    listen<Current>("ecat/sn2228292/app1/write","drive_cmd",current);
    listen<Current>("ecat/sn2228292/app2/write","steer_cmd",current);
    listen<Wheels>("ecat/sn2228292/app1/read","wheels",motors);
    listen<Wheels>("ecat/sn2228292/app2/read","steer",motors);
    listen<Yaw>("ecat/sn4128829/app1/read","yaw",[](FILE *f,const Yaw &m){
        std::fprintf(f,"%lld,%d,%d\n",(long long)rclcpp::Time(m.header.stamp).nanoseconds(),m.encoder,m.speed);});
    auto od=[](FILE *f,const Odom &m){
        const auto &p=m.pose.pose; const auto &v=m.twist.twist;
        std::fprintf(f,"%lld,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
          (long long)rclcpp::Time(m.header.stamp).nanoseconds(),v.linear.x,v.linear.y,
          v.angular.z,p.position.x,p.position.y,p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w);};
    listen<Odom>("aft_mapped_to_init","lio",od);
    listen<Odom>("lidar_odometry","lidar",od);
    listen<Odom>("odometry","odom",od);
    flush_=create_wall_timer(std::chrono::milliseconds(400),[this]{std::fflush(fp_);});
  }
};
int main(int argc,char**argv) {
  if(argc<2)return 2;
  FILE *f=std::fopen(argv[1],"wx");
  if(!f)return 3;
  std::setvbuf(f,nullptr,_IOFBF,1<<18);
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<Recorder>(f));
  if (rclcpp::ok()) rclcpp::shutdown();
  std::fclose(f);
  return 0;
}
