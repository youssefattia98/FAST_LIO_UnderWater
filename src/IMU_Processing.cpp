#include "IMU_Processing.hpp"
#include "gravity_alignment.hpp"
#include "sonar_registration_math.hpp"

ImuProcess::ImuProcess()
    : b_first_frame_(true), imu_need_init_(true), gravity_m_s2_(G_m_s2), start_timestamp_(-1), last_lidar_end_time_(-1.0)
{
  init_iter_num = 1;
  Q = process_noise_cov();
  cov_acc       = V3D(0.1, 0.1, 0.1);
  cov_gyr       = V3D(0.1, 0.1, 0.1);
  cov_acc_scale = cov_acc;
  cov_gyr_scale = cov_gyr;
  cov_bias_gyr  = V3D(0.0001, 0.0001, 0.0001);
  cov_bias_acc  = V3D(0.0001, 0.0001, 0.0001);
  init_cov_bias_gyr = V3D(0.0001, 0.0001, 0.0001);
  init_cov_bias_acc = V3D(0.001, 0.001, 0.001);
  init_cov_grav = 0.00001;
  // Defaults preserve the previous hard-coded values in init_P (1e-8 for b_dvl,
  // 1e4 for b_pressure). These are loose enough that on the all-sensor run the
  // LiDAR update was free to absorb scan-vs-pressure z disagreement into a
  // ~21 cm equivalent pressure bias and to drift b_dvl by O(1e-3) m/s.
  init_cov_b_dvl = V3D(1e-8, 1e-8, 1e-8);
  init_cov_b_pressure = 1e4;
  mean_acc      = V3D(0, 0, -1.0);
  mean_gyr      = V3D(0, 0, 0);
  angvel_last     = Zero3d;
  Lidar_T_wrt_IMU = Zero3d;
  Lidar_R_wrt_IMU = Eye3d;
  last_imu_.reset(new sensor_msgs::msg::Imu());
}

ImuProcess::~ImuProcess() {}

void ImuProcess::Reset()
{
  // ROS_WARN("Reset ImuProcess");
  mean_acc      = V3D(0, 0, -1.0);
  mean_gyr      = V3D(0, 0, 0);
  angvel_last       = Zero3d;
  imu_need_init_    = true;
  b_first_frame_   = true;
  start_timestamp_  = -1;
  last_lidar_end_time_ = -1.0;
  prediction_interval_.reset();
  initialization_begin_time_ = -1.0;
  initialization_end_time_ = -1.0;
  last_initialization_sample_time_ = -1.0;
  init_iter_num     = 1;
  v_imu_.clear();
  IMUpose.clear();
  scan_measurement_covariances_.clear();
  last_imu_.reset(new sensor_msgs::msg::Imu());
  cur_pcl_un_.reset(new PointCloudXYZI());
}

void ImuProcess::set_extrinsic(const MD(4,4) &T)
{
  Lidar_T_wrt_IMU = T.block<3,1>(0,3);
  Lidar_R_wrt_IMU = T.block<3,3>(0,0);
}

void ImuProcess::SetSonarNoiseVariance(const V3D &variance)
{
  if (!variance.allFinite() || variance.minCoeff() < 0)
    throw std::invalid_argument("Sonar spherical noise variances must be finite and nonnegative");
  sonar_noise_variance_ = variance;
  scan_measurement_covariances_.clear();
}

const std::vector<M3D> &ImuProcess::ScanMeasurementCovariances() const
{
  return scan_measurement_covariances_;
}

void ImuProcess::InitializeScanMeasurementCovariances(const PointCloudXYZI &scan)
{
  if (sonar_noise_variance_.maxCoeff() == 0) return;
  scan_measurement_covariances_.reserve(scan.size());
  for (const auto &point : scan.points)
    scan_measurement_covariances_.push_back(uwfl2::SonarCartesianCovariance(
        V3D(point.x, point.y, point.z), sonar_noise_variance_));
}

void ImuProcess::set_extrinsic(const V3D &transl)
{
  Lidar_T_wrt_IMU = transl;
  Lidar_R_wrt_IMU.setIdentity();
}

void ImuProcess::set_extrinsic(const V3D &transl, const M3D &rot)
{
  Lidar_T_wrt_IMU = transl;
  Lidar_R_wrt_IMU = rot;
}

void ImuProcess::set_gyr_cov(const V3D &scaler)
{
  cov_gyr_scale = scaler;
}

void ImuProcess::set_acc_cov(const V3D &scaler)
{
  cov_acc_scale = scaler;
}

void ImuProcess::set_gyr_bias_cov(const V3D &b_g)
{
  cov_bias_gyr = b_g;
}

void ImuProcess::set_acc_bias_cov(const V3D &b_a)
{
  cov_bias_acc = b_a;
}

void ImuProcess::set_initial_gyroscope_bias(const V3D &bias)
{
  if (!bias.allFinite())
    throw std::invalid_argument("Initial gyroscope bias must contain finite values");
  initial_gyroscope_bias_ = bias;
  use_initial_gyroscope_bias_ = true;
}

void ImuProcess::set_initial_cov(const V3D &b_g, const V3D &b_a, double grav)
{
  init_cov_bias_gyr = b_g;
  init_cov_bias_acc = b_a;
  init_cov_grav = grav;
}

void ImuProcess::set_initial_aux_cov(const V3D &b_dvl, double b_pressure)
{
  init_cov_b_dvl = b_dvl;
  init_cov_b_pressure = b_pressure;
}

void ImuProcess::set_gravity(const double gravity_m_s2)
{
  gravity_m_s2_ = gravity_m_s2;
}

void ImuProcess::set_level_initial_frame(bool enable)
{
  level_initial_frame_ = enable;
}

bool ImuProcess::HasFixedGravityDirection() const
{
  return level_initial_frame_;
}

bool ImuProcess::IsInitialized() const
{
  return !imu_need_init_;
}

double ImuProcess::InitializationTime() const
{
  return initialization_end_time_;
}

V3D ImuProcess::InitialGyroscopeBias() const
{
  return use_initial_gyroscope_bias_ ? initial_gyroscope_bias_ : mean_gyr;
}

sensor_msgs::msg::Imu::ConstSharedPtr ImuProcess::InitializationSample() const
{
  return last_imu_;
}

std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> ImuProcess::ImuSamplesForMeasurements(
    const std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> &samples) const
{
  auto history = samples;
  // Propagation retains the preceding sample for the first IMU segment.
  // DVL lever-arm compensation must see it too, independent of packet size.
  if (last_imu_ && (history.empty() ||
      get_time_sec(last_imu_->header.stamp) < get_time_sec(history.front()->header.stamp)))
    history.push_front(last_imu_);
  return history;
}

double ImuProcess::AccelerationScale() const
{
  const double mean_norm = mean_acc.norm();
  return std::isfinite(mean_norm) && mean_norm > 1e-9
             ? gravity_m_s2_ / mean_norm
             : 1.0;
}

void ImuProcess::IMU_init(
    const MeasureGroup &meas,
    esekfom::esekf<state_ikfom, process_noise_ikfom::DOF, input_ikfom> &kf_state,
    int &N)
{
  /** 1. initializing the gravity, gyro bias, acc and gyro covariance
   ** 2. normalize the acceleration measurenments to unit gravity **/
  
  V3D cur_acc, cur_gyr;
  
  if (b_first_frame_)
  {
    Reset();
    N = 1;
    b_first_frame_ = false;
    const auto &imu_acc = meas.imu.front()->linear_acceleration;
    const auto &gyr_acc = meas.imu.front()->angular_velocity;
    mean_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    mean_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;
    first_lidar_time = meas.lidar_beg_time;
    initialization_begin_time_ = get_time_sec(meas.imu.front()->header.stamp);
  }

  for (const auto &imu : meas.imu)
  {
    const double timestamp = get_time_sec(imu->header.stamp);
    if (timestamp > meas.lidar_end_time + 1e-9) break;
    if (timestamp <= last_initialization_sample_time_ + 1e-9) continue;
    const auto &imu_acc = imu->linear_acceleration;
    const auto &gyr_acc = imu->angular_velocity;
    cur_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    cur_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;

    mean_acc      += (cur_acc - mean_acc) / N;
    mean_gyr      += (cur_gyr - mean_gyr) / N;

    cov_acc = cov_acc * (N - 1.0) / N + (cur_acc - mean_acc).cwiseProduct(cur_acc - mean_acc) * (N - 1.0) / (N * N);
    cov_gyr = cov_gyr * (N - 1.0) / N + (cur_gyr - mean_gyr).cwiseProduct(cur_gyr - mean_gyr) * (N - 1.0) / (N * N);

    N ++;
    last_imu_ = imu;
    last_initialization_sample_time_ = timestamp;
    // Stop on the same acquisition sample in every packetization. Keep the
    // original minimum sample count for unusually low-rate IMU streams.
    constexpr double initialization_duration = 0.2;
    if (N > MAX_INI_COUNT &&
        timestamp - initialization_begin_time_ >= initialization_duration - 1e-9)
    {
      initialization_end_time_ = timestamp;
      break;
    }
  }
  state_ikfom init_state = kf_state.get_x();
  init_state.grav = S2(- mean_acc / mean_acc.norm() * gravity_m_s2_);
  if (level_initial_frame_ && initialization_end_time_ >= 0.0)
  {
    // Initialize the map and its vertical observations in the same gauge
    // before applying pressure, DVL, or the first sonar scan.
    const Eigen::Quaterniond level = uwfl2::level_from_up(mean_acc);
    init_state.rot = SO3(level.toRotationMatrix() * init_state.rot.toRotationMatrix());
    init_state.grav = S2(0.0, 0.0, -gravity_m_s2_);
    RCLCPP_INFO(rclcpp::get_logger("fastlio_mapping"),
                "Initialized local Z-up from IMU gravity.");
  }
  init_state.bg = InitialGyroscopeBias();
  init_state.offset_T_L_I = Lidar_T_wrt_IMU;
  init_state.offset_R_L_I = Lidar_R_wrt_IMU;
  kf_state.change_x(init_state);

  esekfom::esekf<state_ikfom, process_noise_ikfom::DOF, input_ikfom>::cov init_P = kf_state.get_P();
  init_P.setIdentity();
  init_P(6,6) = init_P(7,7) = init_P(8,8) = 0.00001;
  init_P(9,9) = init_P(10,10) = init_P(11,11) = 0.00001;
  init_P(15,15) = init_cov_bias_gyr[0];
  init_P(16,16) = init_cov_bias_gyr[1];
  init_P(17,17) = init_cov_bias_gyr[2];
  init_P(18,18) = init_cov_bias_acc[0];
  init_P(19,19) = init_cov_bias_acc[1];
  init_P(20,20) = init_cov_bias_acc[2];
  init_P(21,21) = init_P(22,22) =
      HasFixedGravityDirection() ? std::max(1e-12, init_cov_grav) : init_cov_grav;
  init_P(23,23) = init_cov_b_dvl[0];
  init_P(24,24) = init_cov_b_dvl[1];
  init_P(25,25) = init_cov_b_dvl[2];
  init_P(26,26) = init_cov_b_pressure;
  kf_state.change_P(init_P);
}

bool ImuProcess::ReconstructContinuousDeskewPoses(
    const std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> &imu_msgs,
    double scan_begin_time,
    double scan_end_time,
    const state_ikfom &scan_end_state)
{
  struct ImuSegment
  {
    double begin = 0.0;
    double end = 0.0;
    V3D gyro = V3D::Zero();
    V3D acc = V3D::Zero();
  };

  if (imu_msgs.size() < 2 || scan_end_time <= scan_begin_time)
  {
    return false;
  }

  std::vector<ImuSegment> segments;
  double covered_time = scan_begin_time;
  V3D previous_gyro = V3D::Zero();
  V3D previous_acc = V3D::Zero();
  bool have_previous_input = false;
  constexpr double time_epsilon = 1e-9;

  auto append_segment = [&](double begin, double end,
                            const V3D &gyro, const V3D &acc)
  {
    if (end <= begin + time_epsilon)
    {
      return;
    }
    segments.push_back({begin, end, gyro, acc});
    covered_time = end;
  };

  for (auto it = imu_msgs.begin(); it < imu_msgs.end() - 1; ++it)
  {
    const auto &head = *it;
    const auto &tail = *(it + 1);
    const double head_time = rclcpp::Time(head->header.stamp).seconds();
    const double tail_time = rclcpp::Time(tail->header.stamp).seconds();
    if (tail_time <= head_time + time_epsilon)
    {
      continue;
    }

    V3D gyro;
    gyro << 0.5 * (head->angular_velocity.x + tail->angular_velocity.x),
            0.5 * (head->angular_velocity.y + tail->angular_velocity.y),
            0.5 * (head->angular_velocity.z + tail->angular_velocity.z);
    V3D acc;
    acc << 0.5 * (head->linear_acceleration.x + tail->linear_acceleration.x),
           0.5 * (head->linear_acceleration.y + tail->linear_acceleration.y),
           0.5 * (head->linear_acceleration.z + tail->linear_acceleration.z);
    acc *= gravity_m_s2_ / mean_acc.norm();

    previous_gyro = gyro;
    previous_acc = acc;
    have_previous_input = true;

    if (tail_time <= scan_begin_time + time_epsilon)
    {
      continue;
    }
    if (head_time >= scan_end_time - time_epsilon)
    {
      break;
    }

    const double segment_begin = std::max(scan_begin_time, head_time);
    const double segment_end = std::min(scan_end_time, tail_time);
    if (segment_begin > covered_time + time_epsilon)
    {
      append_segment(covered_time, segment_begin, gyro, acc);
    }
    append_segment(std::max(covered_time, segment_begin), segment_end, gyro, acc);
    if (covered_time >= scan_end_time - time_epsilon)
    {
      break;
    }
  }

  if (have_previous_input && covered_time < scan_end_time - time_epsilon)
  {
    append_segment(covered_time, scan_end_time, previous_gyro, previous_acc);
  }
  if (segments.empty() ||
      segments.front().begin > scan_begin_time + time_epsilon ||
      segments.back().end < scan_end_time - time_epsilon)
  {
    return false;
  }

  struct KinematicState
  {
    M3D rotation = M3D::Identity();
    V3D velocity = V3D::Zero();
    V3D position = V3D::Zero();
  };

  std::vector<KinematicState> states(segments.size() + 1);
  std::vector<V3D> segment_acc_world(segments.size(), V3D::Zero());
  std::vector<V3D> segment_gyro_body(segments.size(), V3D::Zero());
  states.back().rotation = scan_end_state.rot.toRotationMatrix();
  states.back().velocity = scan_end_state.vel;
  states.back().position = scan_end_state.pos;
  const V3D gravity(scan_end_state.grav[0],
                    scan_end_state.grav[1],
                    scan_end_state.grav[2]);
  const V3D gyro_bias(scan_end_state.bg[0],
                      scan_end_state.bg[1],
                      scan_end_state.bg[2]);
  const V3D acc_bias(scan_end_state.ba[0],
                     scan_end_state.ba[1],
                     scan_end_state.ba[2]);

  for (std::size_t reverse_index = segments.size(); reverse_index > 0; --reverse_index)
  {
    const std::size_t i = reverse_index - 1;
    const double dt = segments[i].end - segments[i].begin;
    const V3D omega = segments[i].gyro - gyro_bias;
    const V3D specific_force = segments[i].acc - acc_bias;
    states[i].rotation = states[i + 1].rotation * Exp(omega, -dt);
    const V3D acc_begin = states[i].rotation * specific_force + gravity;
    const V3D acc_end = states[i + 1].rotation * specific_force + gravity;
    const V3D acc_world = 0.5 * (acc_begin + acc_end);
    states[i].velocity = states[i + 1].velocity - acc_world * dt;
    states[i].position = states[i + 1].position -
                         states[i + 1].velocity * dt +
                         0.5 * acc_world * dt * dt;
    segment_acc_world[i] = acc_world;
    segment_gyro_body[i] = omega;
  }

  IMUpose.clear();
  IMUpose.reserve(states.size());
  IMUpose.push_back(set_pose6d(
      0.0, segment_acc_world.front(), segment_gyro_body.front(),
      states.front().velocity, states.front().position, states.front().rotation));
  for (std::size_t i = 0; i < segments.size(); ++i)
  {
    IMUpose.push_back(set_pose6d(
        segments[i].end - scan_begin_time,
        segment_acc_world[i], segment_gyro_body[i],
        states[i + 1].velocity, states[i + 1].position,
        states[i + 1].rotation));
  }
  return true;
}

bool ImuProcess::DeskewPoseAt(double offset_time, DeskewPose &pose) const
{
  if (IMUpose.empty() || !std::isfinite(offset_time))
  {
    return false;
  }

  constexpr double time_epsilon = 1e-9;
  const double bounded_time = std::clamp(
      offset_time, IMUpose.front().offset_time, IMUpose.back().offset_time);
  if (bounded_time <= IMUpose.front().offset_time + time_epsilon)
  {
    const auto &sample = IMUpose.front();
    pose.rotation << MAT_FROM_ARRAY(sample.rot);
    pose.velocity << VEC_FROM_ARRAY(sample.vel);
    pose.position << VEC_FROM_ARRAY(sample.pos);
    return true;
  }

  const auto tail = std::lower_bound(
      std::next(IMUpose.begin()), IMUpose.end(), bounded_time,
      [](const Pose6D &sample, double time) {
        return sample.offset_time < time;
      });
  if (tail == IMUpose.end())
  {
    const auto &sample = IMUpose.back();
    pose.rotation << MAT_FROM_ARRAY(sample.rot);
    pose.velocity << VEC_FROM_ARRAY(sample.vel);
    pose.position << VEC_FROM_ARRAY(sample.pos);
    return true;
  }

  const auto head = std::prev(tail);
  M3D head_rotation;
  V3D head_velocity;
  V3D head_position;
  V3D interval_acceleration;
  V3D interval_gyro;
  head_rotation << MAT_FROM_ARRAY(head->rot);
  head_velocity << VEC_FROM_ARRAY(head->vel);
  head_position << VEC_FROM_ARRAY(head->pos);
  interval_acceleration << VEC_FROM_ARRAY(tail->acc);
  interval_gyro << VEC_FROM_ARRAY(tail->gyr);
  const double dt = bounded_time - head->offset_time;
  pose.rotation = head_rotation * Exp(interval_gyro, dt);
  pose.velocity = head_velocity + interval_acceleration * dt;
  pose.position = head_position + head_velocity * dt +
                  0.5 * interval_acceleration * dt * dt;
  return true;
}

bool ImuProcess::CompensateAcousticPoint(
    PointType &point, const state_ikfom &scan_end_state,
    M3D &measurement_rotation) const
{
  // Preprocess stores the normalized transmission time in normal_x and marks
  // dual-epoch acoustic points in normal_y. Curvature remains reception time.
  if (point.normal_y < 0.5F)
  {
    return false;
  }
  const double transmit_offset = point.normal_x / 1000.0;
  const double receive_offset = point.curvature / 1000.0;
  if (!std::isfinite(transmit_offset) || !std::isfinite(receive_offset) ||
      receive_offset < transmit_offset)
  {
    return false;
  }

  DeskewPose transmit_pose;
  DeskewPose receive_pose;
  if (!DeskewPoseAt(transmit_offset, transmit_pose) ||
      !DeskewPoseAt(receive_offset, receive_pose))
  {
    return false;
  }

  const V3D measured_point(point.x, point.y, point.z);
  const double reported_range = measured_point.norm();
  if (!std::isfinite(reported_range) || reported_range <= 1e-9)
  {
    return false;
  }

  const M3D sensor_to_imu =
      scan_end_state.offset_R_L_I.toRotationMatrix();
  const V3D sensor_in_imu = scan_end_state.offset_T_L_I;
  const V3D sensor_at_transmit =
      transmit_pose.position + transmit_pose.rotation * sensor_in_imu;
  const V3D sensor_at_receive =
      receive_pose.position + receive_pose.rotation * sensor_in_imu;
  const V3D ray_world =
      transmit_pose.rotation * sensor_to_imu *
      (measured_point / reported_range);

  // The reported range is half of the total acoustic path. The target is on
  // the transmitted ray, while the return terminates at the receiver's later
  // position: lambda + ||s_tx + lambda*w - s_rx|| = 2*range.
  const double total_path = 2.0 * reported_range;
  const V3D baseline = sensor_at_transmit - sensor_at_receive;
  const double denominator =
      2.0 * (total_path + baseline.dot(ray_world));
  const double numerator =
      total_path * total_path - baseline.squaredNorm();
  if (!std::isfinite(denominator) || !std::isfinite(numerator) ||
      denominator <= 1e-9)
  {
    return false;
  }
  const double outgoing_range = numerator / denominator;
  if (!std::isfinite(outgoing_range) || outgoing_range <= 0.0)
  {
    return false;
  }

  const V3D target_world =
      sensor_at_transmit + outgoing_range * ray_world;
  const M3D end_rotation = scan_end_state.rot.toRotationMatrix();
  const V3D target_imu_end =
      end_rotation.transpose() * (target_world - scan_end_state.pos);
  const V3D target_sensor_end =
      sensor_to_imu.transpose() * (target_imu_end - sensor_in_imu);
  point.x = target_sensor_end.x();
  point.y = target_sensor_end.y();
  point.z = target_sensor_end.z();

  // First-order covariance transport for the measured ray. The two-way path
  // changes range slightly; its pose uncertainty is handled by the filter.
  measurement_rotation = sensor_to_imu.transpose() *
      end_rotation.transpose() * transmit_pose.rotation * sensor_to_imu;
  return true;
}

void ImuProcess::ClearAcousticTimingMarkers(PointCloudXYZI &scan)
{
  for (auto &point : scan.points)
  {
    point.normal_x = 0.0F;
    point.normal_y = 0.0F;
    point.normal_z = 0.0F;
  }
}

void ImuProcess::UndistortPcl(
    const MeasureGroup &meas,
    Ekf &kf_state,
    PointCloudXYZI &pcl_out,
    const std::vector<double> &update_times,
    const TimedUpdateCallback &timed_update)
{
  /*** add the imu of the last frame-tail to the of current frame-head ***/
  auto v_imu = meas.imu;
  v_imu.push_front(last_imu_);
  const double &imu_beg_time = rclcpp::Time(v_imu.front()->header.stamp).seconds();
  const double &imu_end_time = rclcpp::Time(v_imu.back()->header.stamp).seconds();
  const double &pcl_beg_time = meas.lidar_beg_time;
  const double &pcl_end_time = meas.lidar_end_time;
  
  /*** sort point clouds by offset time ***/
  pcl_out = *(meas.lidar);
  sort(pcl_out.points.begin(), pcl_out.points.end(), time_list);
  InitializeScanMeasurementCovariances(pcl_out);

  /*** Initialize IMU pose ***/
  state_ikfom imu_state = kf_state.get_x();
  IMUpose.clear();
  IMUpose.push_back(set_pose6d(0.0, acc_s_last, angvel_last, imu_state.vel, imu_state.pos, imu_state.rot.toRotationMatrix()));

  /*** forward propagation at each IMU point and auxiliary timestamp ***/
  V3D angvel_avr, acc_avr, acc_imu, vel_imu, pos_imu;
  M3D R_imu;
  input_ikfom in;
  bool have_input = false;
  bool auxiliary_state_updated = false;
  std::size_t update_index = 0;

  auto record_pose = [&](double timestamp)
  {
    imu_state = kf_state.get_x();
    angvel_last = angvel_avr - imu_state.bg;
    acc_s_last = imu_state.rot * (acc_avr - imu_state.ba);
    for (int i = 0; i < 3; ++i) acc_s_last[i] += imu_state.grav[i];
    const double offset_time = timestamp - pcl_beg_time;
    IMUpose.push_back(set_pose6d(offset_time, acc_s_last, angvel_last,
                                imu_state.vel, imu_state.pos,
                                imu_state.rot.toRotationMatrix()));
  };

  // Advance one constant-IMU-input segment, splitting it only where an
  // asynchronous measurement belongs. With no events this performs the same
  // single predict call as the original FAST-LIO2 propagation.
  auto propagate_segment = [&](double segment_start, double segment_end,
                               double head_time, double tail_time,
                               bool record_segment_end)
  {
    double current_time = segment_start;
    constexpr double time_epsilon = uwfl2::kAcquisitionTimeTolerance;
    Ekf::vectorized_state external_change;
    if (prediction_interval_)
      kf_state.get_x().boxminus(external_change, prediction_interval_->output_state);
    if (!prediction_interval_ || prediction_interval_->head_time != head_time ||
        prediction_interval_->tail_time != tail_time || external_change.norm() > 1e-12 ||
        !kf_state.get_P().isApprox(prediction_interval_->output_covariance, 0.0))
    {
      prediction_interval_ = PredictionInterval{head_time, tail_time, segment_start,
          kf_state.get_x(), kf_state.get_x(), kf_state.get_P(), kf_state.get_P()};
    }
    auto predict_to = [&](double target) {
      auto &interval = *prediction_interval_;
      kf_state.change_x(interval.anchor_state);
      kf_state.change_P(interval.anchor_covariance);
      double dt = target - interval.anchor_time;
      if (dt > 0.0) kf_state.predict(dt, Q, in);
      interval.output_state = kf_state.get_x();
      interval.output_covariance = kf_state.get_P();
    };
    auto retain_correction = [&](double timestamp) {
      auto &interval = *prediction_interval_;
      Ekf::vectorized_state change;
      kf_state.get_x().boxminus(change, interval.output_state);
      if (change.norm() > 1e-12 || !kf_state.get_P().isApprox(interval.output_covariance, 0.0))
      {
        interval.anchor_time = timestamp;
        interval.anchor_state = kf_state.get_x();
        interval.anchor_covariance = kf_state.get_P();
      }
      interval.output_state = kf_state.get_x();
      interval.output_covariance = kf_state.get_P();
    };
    // Packet endpoints are observations of a partial prediction, not new
    // independent IMU inputs. Recompute from this pair's unchanged prior until
    // a correction changes it; real IMU pairs and correction epochs commit it.
    while (update_index < update_times.size() &&
           update_times[update_index] <= segment_end + time_epsilon)
    {
      const double event_time =
          std::clamp(update_times[update_index], current_time, segment_end);
      predict_to(event_time);
      current_time = event_time;

      const double grouped_timestamp = update_times[update_index];
      do
      {
        if (timed_update)
        {
          auxiliary_state_updated =
              timed_update(update_index, kf_state) || auxiliary_state_updated;
          retain_correction(event_time);
        }
        ++update_index;
      }
      while (update_index < update_times.size() &&
             update_times[update_index] <= grouped_timestamp + time_epsilon &&
             update_times[update_index] <= segment_end + time_epsilon);

      if (current_time >= pcl_beg_time - time_epsilon &&
          current_time < segment_end - time_epsilon)
      {
        record_pose(current_time);
      }
    }

    predict_to(segment_end);
    if (record_segment_end) record_pose(segment_end);
  };

  for (auto it_imu = v_imu.begin(); it_imu < (v_imu.end() - 1); it_imu++)
  {
    auto &&head = *(it_imu);
    auto &&tail = *(it_imu + 1);

    double tail_stamp = rclcpp::Time(tail->header.stamp).seconds();
    double head_stamp = rclcpp::Time(head->header.stamp).seconds();

    if (tail_stamp <= last_lidar_end_time_ + uwfl2::kAcquisitionTimeTolerance || tail_stamp <= head_stamp) continue;
    if (head_stamp >= pcl_end_time - uwfl2::kAcquisitionTimeTolerance) break;

    angvel_avr<<0.5 * (head->angular_velocity.x + tail->angular_velocity.x),
                0.5 * (head->angular_velocity.y + tail->angular_velocity.y),
                0.5 * (head->angular_velocity.z + tail->angular_velocity.z);
    acc_avr   <<0.5 * (head->linear_acceleration.x + tail->linear_acceleration.x),
                0.5 * (head->linear_acceleration.y + tail->linear_acceleration.y),
                0.5 * (head->linear_acceleration.z + tail->linear_acceleration.z);


    acc_avr     = acc_avr * gravity_m_s2_ / mean_acc.norm(); // - state_inout.ba;

    in.acc = acc_avr;
    in.gyro = angvel_avr;
    have_input = true;
    Q.block<3, 3>(0, 0).diagonal() = cov_gyr;
    Q.block<3, 3>(3, 3).diagonal() = cov_acc;
    Q.block<3, 3>(6, 6).diagonal() = cov_bias_gyr;
    Q.block<3, 3>(9, 9).diagonal() = cov_bias_acc;

    const double segment_start =
        head_stamp < last_lidar_end_time_ ? last_lidar_end_time_ : head_stamp;
    propagate_segment(segment_start, std::min(tail_stamp, pcl_end_time), head_stamp, tail_stamp, true);
    if (tail_stamp >= pcl_end_time - uwfl2::kAcquisitionTimeTolerance) break;
  }

  /*** calculated the pos and attitude prediction at the frame-end ***/
  if (have_input)
  {
    if (pcl_end_time > imu_end_time + uwfl2::kAcquisitionTimeTolerance)
    {
      propagate_segment(imu_end_time, pcl_end_time, imu_end_time, pcl_end_time, false);
    }
  }

  imu_state = kf_state.get_x();
  if (auxiliary_state_updated && pcl_end_time > pcl_beg_time + 1e-9)
  {
    ReconstructContinuousDeskewPoses(
        v_imu, pcl_beg_time, pcl_end_time, imu_state);
  }
  for (const auto &sample : meas.imu)
    if (get_time_sec(sample->header.stamp) <= pcl_end_time + uwfl2::kAcquisitionTimeTolerance) last_imu_ = sample;
  last_lidar_end_time_ = pcl_end_time;

  /*** undistort each lidar point (backward propagation) ***/
  // All returns in an instantaneous cloud already belong to the final body
  // frame. Earlier navigation corrections are not scan acquisition motion.
  if (pcl_out.points.empty() || pcl_end_time <= pcl_beg_time + 1e-9) return;
  auto it_pcl = pcl_out.points.end() - 1;
  for (auto it_kp = IMUpose.end() - 1; it_kp != IMUpose.begin(); it_kp--)
  {
    auto head = it_kp - 1;
    auto tail = it_kp;
    R_imu<<MAT_FROM_ARRAY(head->rot);
    vel_imu<<VEC_FROM_ARRAY(head->vel);
    pos_imu<<VEC_FROM_ARRAY(head->pos);
    acc_imu<<VEC_FROM_ARRAY(tail->acc);
    angvel_avr<<VEC_FROM_ARRAY(tail->gyr);

    // Include the scan's earliest point in the first pose interval. The
    // upstream strict comparison leaves a point at exactly t=0 distorted.
    for(; it_pcl->curvature / double(1000) > head->offset_time ||
          (head == IMUpose.begin() &&
           it_pcl->curvature / double(1000) >= head->offset_time);
        it_pcl --)
    {
      const double dt = it_pcl->curvature / double(1000) - head->offset_time;
      M3D measurement_rotation;
      if (CompensateAcousticPoint(
              *it_pcl, imu_state, measurement_rotation))
      {
        if (!scan_measurement_covariances_.empty())
        {
          const std::size_t index = it_pcl - pcl_out.points.begin();
          scan_measurement_covariances_[index] =
              measurement_rotation * scan_measurement_covariances_[index] *
              measurement_rotation.transpose();
        }
        if (it_pcl == pcl_out.points.begin()) break;
        continue;
      }

      /* Legacy instantaneous-return compensation. */
      M3D R_i(R_imu * Exp(angvel_avr, dt));
      V3D P_i(it_pcl->x, it_pcl->y, it_pcl->z);
      V3D T_ei(pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt - imu_state.pos);
      V3D P_compensate = imu_state.offset_R_L_I.conjugate() * (imu_state.rot.conjugate() * (R_i * (imu_state.offset_R_L_I * P_i + imu_state.offset_T_L_I) + T_ei) - imu_state.offset_T_L_I);
      if (!scan_measurement_covariances_.empty())
      {
        const M3D rotation = imu_state.offset_R_L_I.toRotationMatrix().transpose() *
            imu_state.rot.toRotationMatrix().transpose() * R_i * imu_state.offset_R_L_I.toRotationMatrix();
        const std::size_t index = it_pcl - pcl_out.points.begin();
        scan_measurement_covariances_[index] =
            rotation * scan_measurement_covariances_[index] * rotation.transpose();
      }
      
      // save Undistorted points and their rotation
      it_pcl->x = P_compensate(0);
      it_pcl->y = P_compensate(1);
      it_pcl->z = P_compensate(2);

      if (it_pcl == pcl_out.points.begin()) break;
    }
  }
  ClearAcousticTimingMarkers(pcl_out);
}

void ImuProcess::UndistortPclFastLio(
    const MeasureGroup &meas,
    Ekf &kf_state,
    PointCloudXYZI &pcl_out)
{
  // Keep the no-auxiliary path identical to FAST-LIO2's scan-bounded IMU
  // propagation and backward point-cloud undistortion.
  auto v_imu = meas.imu;
  v_imu.push_front(last_imu_);
  const double imu_end_time = rclcpp::Time(v_imu.back()->header.stamp).seconds();
  const double pcl_beg_time = meas.lidar_beg_time;
  const double pcl_end_time = meas.lidar_end_time;

  pcl_out = *(meas.lidar);
  sort(pcl_out.points.begin(), pcl_out.points.end(), time_list);
  InitializeScanMeasurementCovariances(pcl_out);

  state_ikfom imu_state = kf_state.get_x();
  IMUpose.clear();
  IMUpose.push_back(set_pose6d(0.0, acc_s_last, angvel_last,
                              imu_state.vel, imu_state.pos,
                              imu_state.rot.toRotationMatrix()));

  V3D angvel_avr, acc_avr, acc_imu, vel_imu, pos_imu;
  M3D R_imu;
  double dt = 0.0;
  input_ikfom in;
  bool have_input = false;

  for (auto it_imu = v_imu.begin(); it_imu < v_imu.end() - 1; ++it_imu)
  {
    const auto &head = *it_imu;
    const auto &tail = *(it_imu + 1);
    const double tail_stamp = rclcpp::Time(tail->header.stamp).seconds();
    const double head_stamp = rclcpp::Time(head->header.stamp).seconds();

    if (tail_stamp < last_lidar_end_time_) continue;

    angvel_avr << 0.5 * (head->angular_velocity.x + tail->angular_velocity.x),
                  0.5 * (head->angular_velocity.y + tail->angular_velocity.y),
                  0.5 * (head->angular_velocity.z + tail->angular_velocity.z);
    acc_avr << 0.5 * (head->linear_acceleration.x + tail->linear_acceleration.x),
               0.5 * (head->linear_acceleration.y + tail->linear_acceleration.y),
               0.5 * (head->linear_acceleration.z + tail->linear_acceleration.z);
    acc_avr *= gravity_m_s2_ / mean_acc.norm();

    dt = head_stamp < last_lidar_end_time_
             ? tail_stamp - last_lidar_end_time_
             : tail_stamp - head_stamp;
    in.acc = acc_avr;
    in.gyro = angvel_avr;
    have_input = true;
    Q.block<3, 3>(0, 0).diagonal() = cov_gyr;
    Q.block<3, 3>(3, 3).diagonal() = cov_acc;
    Q.block<3, 3>(6, 6).diagonal() = cov_bias_gyr;
    Q.block<3, 3>(9, 9).diagonal() = cov_bias_acc;
    kf_state.predict(dt, Q, in);

    imu_state = kf_state.get_x();
    angvel_last = angvel_avr - imu_state.bg;
    acc_s_last = imu_state.rot * (acc_avr - imu_state.ba);
    for (int i = 0; i < 3; ++i) acc_s_last[i] += imu_state.grav[i];
    const double offset_time = tail_stamp - pcl_beg_time;
    IMUpose.push_back(set_pose6d(offset_time, acc_s_last, angvel_last,
                                imu_state.vel, imu_state.pos,
                                imu_state.rot.toRotationMatrix()));
  }

  if (have_input)
  {
    const double note = pcl_end_time > imu_end_time ? 1.0 : -1.0;
    dt = note * (pcl_end_time - imu_end_time);
    kf_state.predict(dt, Q, in);
  }

  imu_state = kf_state.get_x();
  last_imu_ = meas.imu.back();
  last_lidar_end_time_ = pcl_end_time;

  if (pcl_out.points.empty()) return;
  auto it_pcl = pcl_out.points.end() - 1;
  for (auto it_kp = IMUpose.end() - 1; it_kp != IMUpose.begin(); --it_kp)
  {
    const auto head = it_kp - 1;
    const auto tail = it_kp;
    R_imu << MAT_FROM_ARRAY(head->rot);
    vel_imu << VEC_FROM_ARRAY(head->vel);
    pos_imu << VEC_FROM_ARRAY(head->pos);
    acc_imu << VEC_FROM_ARRAY(tail->acc);
    angvel_avr << VEC_FROM_ARRAY(tail->gyr);

    // Include the scan's earliest point in the first pose interval. The
    // upstream strict comparison leaves a point at exactly t=0 distorted.
    for (; it_pcl->curvature / 1000.0 > head->offset_time ||
           (head == IMUpose.begin() &&
            it_pcl->curvature / 1000.0 >= head->offset_time);
         --it_pcl)
    {
      dt = it_pcl->curvature / 1000.0 - head->offset_time;
      M3D measurement_rotation;
      if (CompensateAcousticPoint(
              *it_pcl, imu_state, measurement_rotation))
      {
        if (!scan_measurement_covariances_.empty())
        {
          const std::size_t index = it_pcl - pcl_out.points.begin();
          scan_measurement_covariances_[index] =
              measurement_rotation * scan_measurement_covariances_[index] *
              measurement_rotation.transpose();
        }
        if (it_pcl == pcl_out.points.begin()) break;
        continue;
      }
      const M3D R_i(R_imu * Exp(angvel_avr, dt));
      const V3D P_i(it_pcl->x, it_pcl->y, it_pcl->z);
      const V3D T_ei(pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt -
                     imu_state.pos);
      const V3D P_compensate =
          imu_state.offset_R_L_I.conjugate() *
          (imu_state.rot.conjugate() *
               (R_i * (imu_state.offset_R_L_I * P_i +
                       imu_state.offset_T_L_I) +
                T_ei) -
           imu_state.offset_T_L_I);
      if (!scan_measurement_covariances_.empty())
      {
        const M3D rotation = imu_state.offset_R_L_I.toRotationMatrix().transpose() *
            imu_state.rot.toRotationMatrix().transpose() * R_i * imu_state.offset_R_L_I.toRotationMatrix();
        const std::size_t index = it_pcl - pcl_out.points.begin();
        scan_measurement_covariances_[index] =
            rotation * scan_measurement_covariances_[index] * rotation.transpose();
      }
      it_pcl->x = P_compensate.x();
      it_pcl->y = P_compensate.y();
      it_pcl->z = P_compensate.z();
      if (it_pcl == pcl_out.points.begin()) break;
    }
  }
  ClearAcousticTimingMarkers(pcl_out);
}

void ImuProcess::Process(
    const MeasureGroup &meas,
    Ekf &kf_state,
    PointCloudXYZI::Ptr cur_pcl_un_,
    const std::vector<double> &update_times,
    const TimedUpdateCallback &timed_update)
{
  scan_measurement_covariances_.clear();
  if(meas.imu.empty()) {return;};
  assert(meas.lidar != nullptr);

  if (imu_need_init_)
  {
    /// The very first lidar frame
    IMU_init(meas, kf_state, init_iter_num);

    imu_need_init_ = true;

    if (initialization_end_time_ >= 0.0)
    {
      cov_acc *= pow(gravity_m_s2_ / mean_acc.norm(), 2);
      imu_need_init_ = false;

      cov_acc = cov_acc_scale;
      cov_gyr = cov_gyr_scale;
      last_lidar_end_time_ = initialization_end_time_;
    }

    return;
  }

  if (update_times.empty() && !timed_update)
  {
    prediction_interval_.reset();
    UndistortPclFastLio(meas, kf_state, *cur_pcl_un_);
  }
  else
  {
    UndistortPcl(meas, kf_state, *cur_pcl_un_, update_times, timed_update);
  }
}
