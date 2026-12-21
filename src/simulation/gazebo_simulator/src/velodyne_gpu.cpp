#include <gazebo/sensors/GpuRaySensor.hh>
#include <velodyne_gazebo_plugins/GazeboRosVelodyneLaser.h>

namespace gazebo {
// Gazebo 11 releases the laser camera before it unloads sensor plugins.
// GpuRayPlugin disconnects from the camera's frame event in its destructor.
// Keep the event source alive until the stock ROS driver has disconnected.
class TghVelodyneGpu final : public SensorPlugin {
 public:
  void Load(sensors::SensorPtr sensor, sdf::ElementPtr sdf) override {
    auto ray = std::dynamic_pointer_cast<sensors::GpuRaySensor>(sensor);
    if (!ray || !ray->LaserCamera())
      gzthrow("TghVelodyneGpu requires a GPU ray sensor with a laser camera");
    camera_ = ray->LaserCamera();
    driver_.Load(sensor, sdf);
  }

 private:
  // Members are destroyed in reverse declaration order.
  rendering::GpuLaserPtr camera_;
  GazeboRosVelodyneGpuLaser driver_;
};
GZ_REGISTER_SENSOR_PLUGIN(TghVelodyneGpu)
}  // namespace gazebo
