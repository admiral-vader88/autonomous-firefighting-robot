#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/common/common.hh>
#include <ros/ros.h>
#include <std_msgs/String.h>

namespace gazebo
{
  class FirePlugin : public ModelPlugin
  {
  private:
    physics::ModelPtr model;
    event::ConnectionPtr updateConnection;
    ignition::math::Vector3d firePosition;
    ros::NodeHandle nh;
    ros::Subscriber fireballSub;

  public:
    FirePlugin() : ModelPlugin() {}

    void Load(physics::ModelPtr _parent, sdf::ElementPtr /*_sdf*/)
    {
      model = _parent;
      updateConnection = event::Events::ConnectWorldUpdateBegin(
          std::bind(&FirePlugin::OnUpdate, this));

      fireballSub = nh.subscribe("/firebot/fireball_hit", 10, &FirePlugin::OnFireballHit, this);

      SpawnFire();
    }

    void SpawnFire()
    {
      // Randomly place fire in the environment
      double x = (rand() % 10 - 5) * 1.0;
      double y = (rand() % 10 - 5) * 1.0;
      double z = 0.1; // Keep it at ground level
      firePosition.Set(x, y, z);

      model->SetWorldPose(ignition::math::Pose3d(firePosition, ignition::math::Quaterniond(0, 0, 0)));
      ROS_INFO("🔥 Fire spawned at: (%f, %f, %f)", x, y, z);
    }

    void OnFireballHit(const std_msgs::String::ConstPtr &msg)
    {
      if (msg->data == "hit")
      {
        ROS_INFO("💥 Fireball hit fire! Removing fire...");
        model->SetWorldPose(ignition::math::Pose3d(0, 0, -10, 0, 0, 0)); // Move fire underground
      }
    }

    void OnUpdate()
    {
      // Fire stays in place until hit
    }
  };

  GZ_REGISTER_MODEL_PLUGIN(FirePlugin)
}

