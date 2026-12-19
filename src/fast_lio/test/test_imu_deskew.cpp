#include <omp.h>
#include <rclcpp/rclcpp.hpp>
#include "../src/IMU_Processing.hpp"
#include <stdexcept>

using Filter = esekfom::esekf<state_ikfom, 12, input_ikfom>;

static void require(bool condition, const char *message)
{
  if (!condition) throw std::runtime_error(message);
}

static auto imu(double t, double yaw_rate)
{
  auto sample = std::make_shared<sensor_msgs::msg::Imu>();
  sample->header.stamp = rclcpp::Time(static_cast<int64_t>(std::llround(t * 1e9)));
  sample->linear_acceleration.z = G_m_s2;
  sample->angular_velocity.z = yaw_rate;
  return sample;
}

static void check_scan(bool snapshot)
{
  Filter filter;
  double limits[23];
  std::fill(limits, limits + 23, 0.001);
  filter.init_dyn_share(get_f, df_dx, df_dw, nullptr, 4, limits);
  ImuProcess process;
  process.set_gyr_cov(V3D::Constant(0.01));
  process.set_acc_cov(V3D::Constant(0.01));
  auto output = std::make_shared<PointCloudXYZI>();
  MeasureGroup init;
  init.lidar_beg_time = 1.0;
  init.lidar_end_time = 2.0;
  for (int i = 0; i <= 200; ++i) init.imu.push_back(imu(1.0 + i * 0.005, 0.0));
  process.Process(init, filter, output);

  // Establish the preceding scan state through the same public entry point.
  MeasureGroup previous;
  previous.lidar_beg_time = previous.lidar_end_time = 2.005;
  previous.imu.push_back(imu(2.005, 0.0));
  process.Process(previous, filter, output);
  const double before_yaw = std::atan2(filter.get_x().rot.matrix()(1, 0),
                                      filter.get_x().rot.matrix()(0, 0));

  MeasureGroup scan;
  scan.lidar_beg_time = 2.055;
  scan.lidar_end_time = snapshot ? 2.055 : 2.155;
  for (int i = 1; i <= (snapshot ? 10 : 30); ++i)
    scan.imu.push_back(imu(2.005 + i * 0.005, 1.0));
  for (int i = 0; i < 8; ++i)
  {
    PointType p{};
    p.x = 3.0; p.y = 1.0; p.z = -0.4; p.intensity = i;
    // A rolling scan with several simultaneous early returns and a late return.
    p.curvature = !snapshot && i == 7 ? 100.0 : 0.0;
    scan.lidar->push_back(p);
  }
  process.Process(scan, filter, output);
  require(output->size() == 8, "point count changed");
  const double after_yaw = std::atan2(filter.get_x().rot.matrix()(1, 0),
                                     filter.get_x().rot.matrix()(0, 0));
  require(after_yaw > before_yaw + 0.04, "snapshot skipped IMU propagation");
  for (const auto &p : output->points)
  {
    require(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z), "non-finite point");
    if (snapshot)
      require(p.x == 3.0f && p.y == 1.0f && p.z == -0.4f, "instantaneous point was deskewed");
    else if (p.curvature == 0.0f)
    {
      require(std::abs(p.x - output->front().x) < 1e-6 &&
              std::abs(p.y - output->front().y) < 1e-6,
              "first return was transformed more than once");
      require(std::abs(p.y - 1.0) > 0.1, "rolling scan was not deskewed");
    }
  }
}

int main()
{
  check_scan(true);
  check_scan(false);
  std::cout << "PASS: snapshot preservation, IMU propagation, rolling scan first-return deskew\n";
}
