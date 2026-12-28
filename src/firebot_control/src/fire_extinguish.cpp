// Contact sensor on the fire: reports when an extinguisher ball touches it.

#include <functional>
#include <memory>
#include <string>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/sensors/sensors.hh>
#include <ros/ros.h>
#include <std_msgs/String.h>

namespace gazebo
{
class FireExtinguishPlugin : public SensorPlugin
{
public:
  void Load(sensors::SensorPtr _sensor, sdf::ElementPtr /*_sdf*/) override
  {
    sensor = std::dynamic_pointer_cast<sensors::ContactSensor>(_sensor);
    if (!sensor)
    {
      gzerr << "FireExtinguishPlugin requires a ContactSensor.\n";
      return;
    }
    if (!ros::isInitialized())
    {
      gzerr << "FireExtinguishPlugin needs ROS. Start Gazebo with gazebo_ros.\n";
      return;
    }
    nh.reset(new ros::NodeHandle("firebot"));
    hitPub = nh->advertise<std_msgs::String>("fireball_hit", 10);
    updateConnection = sensor->ConnectUpdated(
        std::bind(&FireExtinguishPlugin::OnContact, this));
    sensor->SetActive(true);
  }

private:
  void OnContact()
  {
    const auto contacts = sensor->Contacts();
    for (int i = 0; i < contacts.contact_size(); ++i)
    {
      const auto &c = contacts.contact(i);
      if (c.collision1().find("fire_ball") != std::string::npos ||
          c.collision2().find("fire_ball") != std::string::npos)
      {
        std_msgs::String msg;
        msg.data = "hit";
        hitPub.publish(msg);
        return;
      }
    }
  }

  sensors::ContactSensorPtr sensor;
  event::ConnectionPtr updateConnection;
  std::unique_ptr<ros::NodeHandle> nh;
  ros::Publisher hitPub;
};

GZ_REGISTER_SENSOR_PLUGIN(FireExtinguishPlugin)
}  // namespace gazebo
