#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/common.hh>
#include <gazebo/sensors/sensors.hh>
#include <ros/ros.h>

namespace gazebo
{
  class FireExtinguishPlugin : public SensorPlugin
  {
  private:
    sensors::ContactSensorPtr sensor;
    physics::WorldPtr world;
    event::ConnectionPtr updateConnection;

  public:
    FireExtinguishPlugin() {}

    void Load(sensors::SensorPtr _sensor, sdf::ElementPtr /*_sdf*/)
    {
      this->sensor = std::dynamic_pointer_cast<sensors::ContactSensor>(_sensor);
      if (!this->sensor)
      {
        gzerr << "FireExtinguishPlugin requires a ContactSensor.\n";
        return;
      }

      this->world = physics::get_world(this->sensor->WorldName());
      this->sensor->SetActive(true);

      this->updateConnection = this->sensor->ConnectUpdated(std::bind(&FireExtinguishPlugin::OnContact, this));
    }

    void OnContact()
    {
      // Updates arrive even when nothing is touching the fire
      if (this->sensor->Contacts().contact_size() == 0)
        return;

      ROS_INFO("Fire Extinguished! Ending Simulation...");
      this->world->SetPaused(true);
    }
  };

  GZ_REGISTER_SENSOR_PLUGIN(FireExtinguishPlugin)
}
