// Drives the catapult arm: holds a ball in the cup, swings the arm, lets the
// ball go when its path crosses the target, then reloads from the magazine.

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include <gazebo/common/common.hh>
#include <gazebo/gazebo.hh>
#include <gazebo/physics/physics.hh>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <std_msgs/String.h>

#include <firebot_control/Throw.h>

namespace gazebo
{
class CatapultPlugin : public ModelPlugin
{
public:
  ~CatapultPlugin()
  {
    updateConnection.reset();
    if (nh)
      nh->shutdown();
  }

  void Load(physics::ModelPtr _model, sdf::ElementPtr _sdf) override
  {
    if (!ros::isInitialized())
    {
      gzerr << "CatapultPlugin needs ROS. Start Gazebo with gazebo_ros.\n";
      return;
    }

    model = _model;
    joint = model->GetJoint(_sdf->Get<std::string>("arm_joint", "arm_joint").first);
    arm = model->GetLink(_sdf->Get<std::string>("arm_link", "arm_link").first);
    ball = model->GetLink(_sdf->Get<std::string>("ball_link", "fire_ball").first);
    if (!joint || !arm || !ball)
    {
      gzerr << "CatapultPlugin could not find the arm joint, arm link or ball link.\n";
      return;
    }

    maxSpeed = _sdf->Get<double>("max_speed", maxSpeed).first;
    maxTorque = _sdf->Get<double>("max_torque", maxTorque).first;
    releaseAngle = _sdf->Get<double>("release_angle", releaseAngle).first;
    reloadTime = _sdf->Get<double>("reload_time", reloadTime).first;
    ballsLeft = _sdf->Get<int>("balls", ballsLeft).first;

    // Where the ball sits relative to the cup when loaded
    ballInArm = ball->WorldPose() - arm->WorldPose();
    HoldBall();

    nh.reset(new ros::NodeHandle("firebot"));
    nh->setCallbackQueue(&queue);
    statePub = nh->advertise<std_msgs::String>("catapult_state", 1, true);
    throwSrv = nh->advertiseService("throw", &CatapultPlugin::OnThrow, this);
    SetState(State::READY);

    updateConnection = event::Events::ConnectWorldUpdateBegin(
        std::bind(&CatapultPlugin::OnUpdate, this));
  }

private:
  enum class State { READY, THROWING, RETURNING, EMPTY };

  void SetState(State s)
  {
    state = s;
    std_msgs::String msg;
    msg.data = s == State::READY      ? "ready"
               : s == State::THROWING ? "throwing"
               : s == State::EMPTY    ? "empty"
                                      : "reloading";
    statePub.publish(msg);
  }

  void HoldBall()
  {
    ball->SetWorldPose(ballInArm + arm->WorldPose());
    ball->SetLinearVel(ignition::math::Vector3d::Zero);
    ball->SetAngularVel(ignition::math::Vector3d::Zero);
    holder = model->GetWorld()->Physics()->CreateJoint("fixed", model);
    holder->SetName("ball_holder");
    holder->Load(arm, ball, ignition::math::Pose3d());
    holder->Init();
  }

  void ReleaseBall()
  {
    holder->Detach();
    holder->Fini();
    holder.reset();
  }

  // Forward distance, from the robot's centre, at which a ball moving with
  // this state comes down to the target height. Negative if it never does.
  double LandingDistance(double x, double z, double vx, double vz) const
  {
    const double g = 9.81;
    const double d = vz * vz + 2 * g * (z - targetHeight);
    return d < 0 ? -1 : x + vx * (vz + std::sqrt(d)) / g;
  }

  // Arm speed that lands the ball on the target if it is let go at releaseAngle
  double SolveSpeed(double distance) const
  {
    const auto base = model->WorldPose();
    const auto pivot = base.Rot().RotateVectorReverse(joint->Anchor(0) - base.Pos());
    const auto rel = ballInArm.Pos();
    const double r = std::hypot(rel.X(), rel.Z());
    // Ball angle above the backwards horizontal when the arm is loaded
    const double a = std::atan2(rel.X(), rel.Z()) + releaseAngle;
    const double x = pivot.X() - r * std::cos(a), z = pivot.Z() + r * std::sin(a);
    for (double w = 1.0; w <= maxSpeed; w += 0.01)
      if (LandingDistance(x, z, w * r * std::sin(a), w * r * std::cos(a)) >= distance)
        return w;
    return -1;
  }

  bool OnThrow(firebot_control::Throw::Request &req, firebot_control::Throw::Response &res)
  {
    if (state != State::READY)
    {
      res.success = false;
      res.message = state == State::EMPTY ? "no balls left" : "catapult is busy";
      return true;
    }
    targetHeight = req.height;
    targetDistance = req.distance;
    const double w = SolveSpeed(req.distance);
    if (w < 0)
    {
      res.success = false;
      res.message = "target is out of range";
      return true;
    }
    armSpeed = w;
    SetState(State::THROWING);
    res.success = true;
    res.message = "throwing";
    ROS_INFO("Catapult: throwing %.2f m, arm speed %.1f rad/s", req.distance, w);
    return true;
  }

  void OnUpdate()
  {
    queue.callAvailable();

    const double angle = joint->Position(0), speed = joint->GetVelocity(0);
    const double now = model->GetWorld()->SimTime().Double();
    double torque = 0;

    if (state == State::THROWING)
    {
      if (holder)
      {
        torque = 60.0 * (armSpeed - speed);
        const auto base = model->WorldPose();
        const auto p = base.Rot().RotateVectorReverse(ball->WorldPose().Pos() - base.Pos());
        const auto v = base.Rot().RotateVectorReverse(ball->WorldLinearVel());
        const bool onTarget =
            LandingDistance(p.X(), p.Z(), v.X(), v.Z()) >= targetDistance;
        // Let go once the predicted path reaches the target. Past 60 degrees
        // the throw only gets flatter, so release there whatever happens.
        if ((angle > releaseAngle - 0.15 && onTarget) || angle > 1.05)
        {
          ReleaseBall();
          --ballsLeft;
          releasedAt = now;
          ROS_INFO("Catapult: released at %.0f deg, %.2f m/s", angle * 180 / M_PI, v.Length());
        }
      }
      else
      {
        torque = -20.0 * speed;  // brake
        if (now - releasedAt > 0.5)
          SetState(State::RETURNING);
      }
    }
    else
    {
      torque = -30.0 * angle - 8.0 * speed;  // hold the arm down
      if (state == State::RETURNING && std::abs(angle) < 0.05 && now - releasedAt > reloadTime)
      {
        if (ballsLeft > 0)
        {
          // The magazine is not modelled, so the next ball is placed in the cup
          HoldBall();
          SetState(State::READY);
        }
        else
        {
          SetState(State::EMPTY);
        }
      }
    }
    joint->SetForce(0, std::max(-maxTorque, std::min(maxTorque, torque)));
  }

  physics::ModelPtr model;
  physics::JointPtr joint, holder;
  physics::LinkPtr arm, ball;
  ignition::math::Pose3d ballInArm;
  event::ConnectionPtr updateConnection;

  std::unique_ptr<ros::NodeHandle> nh;
  ros::CallbackQueue queue;
  ros::ServiceServer throwSrv;
  ros::Publisher statePub;

  State state = State::READY;
  int ballsLeft = 6;
  double maxSpeed = 16.0;      // rad/s
  double maxTorque = 120.0;    // Nm
  double releaseAngle = 0.90;  // rad from the loaded position
  double reloadTime = 3.0;     // s
  double armSpeed = 0, targetDistance = 0, targetHeight = 0, releasedAt = 0;
};

GZ_REGISTER_MODEL_PLUGIN(CatapultPlugin)
}  // namespace gazebo
