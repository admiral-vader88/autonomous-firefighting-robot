// Places the fire in the world and removes it once it has been hit.

#include <functional>
#include <memory>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>

namespace gazebo
{
class FirePlugin : public ModelPlugin
{
public:
  ~FirePlugin()
  {
    updateConnection.reset();
    if (nh)
      nh->shutdown();
  }

  void Load(physics::ModelPtr _parent, sdf::ElementPtr /*_sdf*/) override
  {
    if (!ros::isInitialized())
    {
      gzerr << "FirePlugin needs ROS. Start Gazebo with gazebo_ros.\n";
      return;
    }
    model = _parent;

    nh.reset(new ros::NodeHandle("firebot"));
    nh->setCallbackQueue(&queue);
    burningPub = nh->advertise<std_msgs::Bool>("fire_burning", 1, true);
    hitSub = nh->subscribe("fireball_hit", 10, &FirePlugin::OnFireballHit, this);
    SetBurning(true);

    const auto p = model->WorldPose().Pos();
    ROS_INFO("Fire burning at (%.1f, %.1f)", p.X(), p.Y());

    updateConnection = event::Events::ConnectWorldUpdateBegin(
        std::bind(&FirePlugin::OnUpdate, this));
  }

private:
  void SetBurning(bool b)
  {
    burning = b;
    std_msgs::Bool msg;
    msg.data = b;
    burningPub.publish(msg);
  }

  void OnFireballHit(const std_msgs::String::ConstPtr &msg)
  {
    if (!burning || msg->data != "hit")
      return;
    ROS_INFO("Extinguisher ball hit the fire. Fire is out.");
    SetBurning(false);
    model->SetWorldPose(ignition::math::Pose3d(0, 0, -10, 0, 0, 0));  // move it underground
  }

  void OnUpdate() { queue.callAvailable(); }

  physics::ModelPtr model;
  event::ConnectionPtr updateConnection;
  std::unique_ptr<ros::NodeHandle> nh;
  ros::CallbackQueue queue;
  ros::Subscriber hitSub;
  ros::Publisher burningPub;
  bool burning = false;
};

GZ_REGISTER_MODEL_PLUGIN(FirePlugin)
}  // namespace gazebo
