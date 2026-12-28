#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>
#include <cstdlib>
#include <deque>
#include <fcntl.h>
#include <functional>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <termios.h>
#include <thread>
#include <tuple>
#include <unistd.h>
#include <utility>

#include <pigpiod_if2.h>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"

namespace imu_filter
{
constexpr uint8_t I2C_ADDRESS = 0x6A;
constexpr uint8_t WHO_AM_I_REG = 0x0F;
constexpr uint8_t WHO_AM_I_LSM6DSO32 = 0x6C;
constexpr uint8_t CTRL1_XL = 0x10;
constexpr uint8_t CTRL2_G = 0x11;
constexpr uint8_t CTRL3_C = 0x12;
constexpr uint8_t CTRL9_XL = 0x18;
constexpr uint8_t BURST_START_REG = 0x22;
constexpr size_t BURST_LEN = 12;

constexpr double PI_VALUE = 3.14159265358979323846;
constexpr double GYRO_LSB_TO_RAD_S = 0.00875 * PI_VALUE / 180.0;
constexpr double ACC_LSB_TO_MS2 = 0.244e-3 * 9.80665;

// Balance angle measured from the accelerometer in the balancing logs of 2026-12-28.
constexpr double ROLL_OFFSET = 0.038;
constexpr double PITCH_OFFSET = -0.039;
// Gyro reading at rest, rad/s. Relearned whenever the robot stands still with the motors off.
constexpr double GYRO_BIAS_X = 0.0093;
constexpr double GYRO_BIAS_Y = -0.0018;
constexpr double GYRO_STILL_STD = 0.012;   // more movement than this is not "still"
constexpr double GYRO_BIAS_MAX = 0.05;
// The IMU axes are turned a few degrees from the wheel directions. Without this the robot
// slowly starts circling (clockwise in x/y). With 7 degrees, clockwise swaying after a
// push still faded 3 to 4 times slower than counterclockwise swaying.
constexpr double IMU_YAW_DEG = 12.0;

constexpr double PI = PI_VALUE;
constexpr double TWO_PI = 2.0 * PI_VALUE;

constexpr double G = 9.80665;
// Accelerometer correction time constants. While driving, the accelerometer mostly feels the robot's
// own acceleration, so it is trusted slowly; while held still with motors off, it is trusted quickly.
constexpr double ACC_TAU_BALANCING_S = 4.0;
constexpr double ACC_TAU_IDLE_S = 0.4;
constexpr double ACC_FULL_TRUST_ERROR = 0.25;
constexpr double ACC_NO_TRUST_ERROR = 1.0;

class I2cDevice
{
public:
  I2cDevice(const std::string & device, uint8_t address)
  : address_(address)
  {
    fd_ = ::open(device.c_str(), O_RDWR);
    if (fd_ < 0) {
      throw std::runtime_error("cannot open " + device + ": " + std::strerror(errno));
    }

    if (::ioctl(fd_, I2C_SLAVE, address_) < 0) {
      const std::string error = std::strerror(errno);
      ::close(fd_);
      fd_ = -1;
      throw std::runtime_error("cannot select I2C address: " + error);
    }
  }

  ~I2cDevice()
  {
    if (fd_ >= 0) {
      ::close(fd_);
    }
  }

  I2cDevice(const I2cDevice &) = delete;
  I2cDevice & operator=(const I2cDevice &) = delete;

  uint8_t read_reg(uint8_t reg)
  {
    uint8_t value = 0;
    read_burst(reg, &value, 1);
    return value;
  }

  void write_reg(uint8_t reg, uint8_t value)
  {
    uint8_t buffer[2] = {reg, value};
    if (::write(fd_, buffer, sizeof(buffer)) != static_cast<ssize_t>(sizeof(buffer))) {
      throw std::runtime_error("I2C write failed: " + std::string(std::strerror(errno)));
    }
  }

  bool read_burst(uint8_t reg, uint8_t * buffer, size_t length)
  {
    i2c_msg messages[2] = {};
    messages[0].addr = address_;
    messages[0].flags = 0;
    messages[0].len = 1;
    messages[0].buf = &reg;

    messages[1].addr = address_;
    messages[1].flags = I2C_M_RD;
    messages[1].len = static_cast<decltype(messages[1].len)>(length);
    messages[1].buf = buffer;

    i2c_rdwr_ioctl_data packets = {};
    packets.msgs = messages;
    packets.nmsgs = 2;

    return ::ioctl(fd_, I2C_RDWR, &packets) >= 0;
  }

private:
  int fd_{-1};
  uint8_t address_;
};

int16_t le_i16(const uint8_t * buffer, size_t offset)
{
  return static_cast<int16_t>(static_cast<uint16_t>(buffer[offset]) |
    (static_cast<uint16_t>(buffer[offset + 1]) << 8));
}

void initialize_lsm6dso32(I2cDevice & i2c)
{
  const uint8_t who_am_i = i2c.read_reg(WHO_AM_I_REG);
  if (who_am_i != WHO_AM_I_LSM6DSO32) {
    throw std::runtime_error("failed to find LSM6DSO32, WHO_AM_I=" + std::to_string(who_am_i));
  }

  i2c.write_reg(CTRL3_C, 0x01);
  for (int i = 0; i < 100; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
    if ((i2c.read_reg(CTRL3_C) & 0x01) == 0) {
      break;
    }
  }

  i2c.write_reg(CTRL3_C, 0x44);
  i2c.write_reg(CTRL9_XL, i2c.read_reg(CTRL9_XL) | 0x02);

  i2c.write_reg(CTRL1_XL, 0x58);
  i2c.write_reg(CTRL2_G, 0x50);
}

class TiltEkf
{
public:
  std::array<double, 8> step(double ax, double ay, double az, double gx, double gy, double gz, double dt,
    double acc_tau)
  {
    if (!initialized_) {
      roll_ = std::atan2(ay, az);
      pitch_ = std::atan2(-ax, std::sqrt(ay * ay + az * az));

      initialized_ = true;
    }

    const double bx = bx_;
    const double by = by_;
    const double bz = bz_;

    const double p = gx - bx;
    const double q = gy - by;
    const double r = gz - bz;

    double roll = roll_;
    double pitch = pitch_;

    const double sphi = std::sin(roll);
    const double cphi = std::cos(roll);
    const double tth = std::tan(pitch);

    roll += dt * (p + sphi * tth * q + cphi * tth * r);
    pitch += dt * (cphi * q - sphi * r);

    const double acc_norm = std::sqrt(ax * ax + ay * ay + az * az);
    const double acc_error = std::abs(acc_norm - G);

    if (acc_error < ACC_NO_TRUST_ERROR) {
      const double roll_acc = std::atan2(ay, az);
      const double pitch_acc = std::atan2(-ax, std::sqrt(ay * ay + az * az));

      double y0 = roll_acc - roll;
      if (y0 > PI) {
        y0 -= TWO_PI;
      } else if (y0 < -PI) {
        y0 += TWO_PI;
      }

      const double y1 = pitch_acc - pitch;

      const double k_full = std::min(1.0, dt / acc_tau);
      double k_acc = k_full;
      if (acc_error > ACC_FULL_TRUST_ERROR) {
        const double scale = (ACC_NO_TRUST_ERROR - acc_error) /
          (ACC_NO_TRUST_ERROR - ACC_FULL_TRUST_ERROR);
        k_acc = k_full * scale;
      }

      roll += k_acc * y0;
      pitch += k_acc * y1;
    }

    roll_ = roll;
    pitch_ = pitch;

    return {roll, pitch, p, q, r, bx, by, bz};
  }

  // Call only while the motors are off. Averages one second and keeps it if nothing moved.
  void learn_bias(double gx, double gy, double gz, double dt)
  {
    const std::array<double, 3> g{{gx, gy, gz}};
    for (size_t i = 0; i < 3; ++i) {
      sum_[i] += g[i];
      sum_sq_[i] += g[i] * g[i];
    }
    ++count_;
    time_ += dt;
    if (time_ < 1.0) {
      return;
    }

    std::array<double, 3> mean{};
    bool still = count_ > 50;
    for (size_t i = 0; i < 3; ++i) {
      mean[i] = sum_[i] / count_;
      const double variance = sum_sq_[i] / count_ - mean[i] * mean[i];
      still = still && variance < GYRO_STILL_STD * GYRO_STILL_STD &&
        std::abs(mean[i]) < GYRO_BIAS_MAX;
    }
    if (still) {
      bx_ += 0.5 * (mean[0] - bx_);
      by_ += 0.5 * (mean[1] - by_);
      bz_ += 0.5 * (mean[2] - bz_);
    }
    reset_bias_window();
  }

  void reset_bias_window()
  {
    sum_ = {};
    sum_sq_ = {};
    count_ = 0;
    time_ = 0.0;
  }

private:
  double roll_{0.0};
  double pitch_{0.0};
  double bx_{GYRO_BIAS_X};
  double by_{GYRO_BIAS_Y};
  double bz_{0.0};
  std::array<double, 3> sum_{};
  std::array<double, 3> sum_sq_{};
  int count_{0};
  double time_{0.0};
  bool initialized_{false};
};
}  // namespace imu_filter

namespace encoder_odom
{
constexpr int ENCODER_PIN_1A = 24;
constexpr int ENCODER_PIN_2A = 25;
constexpr int ENCODER_PIN_3A = 23;
constexpr int ENCODER_PIN_1B = 14;
constexpr int ENCODER_PIN_2B = 15;
constexpr int ENCODER_PIN_3B = 18;

constexpr std::array<std::array<int, 4>, 4> QUADRATURE_DELTA{{
  {{0, 1, -1, 0}},
  {{-1, 0, 0, 1}},
  {{1, 0, 0, -1}},
  {{0, -1, 1, 0}}
}};

constexpr int PPR = 1440;
constexpr double WHEEL_DIAMETER = 0.085;

constexpr unsigned GLITCH_US = 150;
constexpr double PUBLISH_RATE = 1000.0;
constexpr double PI_VALUE = 3.14159265358979323846;
constexpr double TWO_PI = 2.0 * PI_VALUE;

constexpr double PERIOD_EMA_ALPHA_LOW = 0.8;
constexpr double PERIOD_EMA_ALPHA_HIGH = 0.98;

constexpr double OMEGA_RATE_LIMIT = 150.0;

constexpr double MIN_VALID_PERIOD_S = 1e-5;
constexpr double MAX_VALID_PERIOD_S = 1.0;

constexpr double HIGH_SPEED_THRESHOLD = 20.0;

constexpr double DT_ACCUM_MIN = 0.05;
constexpr double STOP_TIMEOUT = 0.1;

double median(std::deque<double> values)
{
  std::sort(values.begin(), values.end());
  const size_t size = values.size();
  if (size == 0) {
    return 0.0;
  }
  if ((size % 2) == 1) {
    return values[size / 2];
  }
  return 0.5 * (values[size / 2 - 1] + values[size / 2]);
}

uint32_t tick_diff(uint32_t start, uint32_t end)
{
  return end - start;
}
}  // namespace encoder_odom

namespace wheel_velocity
{
constexpr size_t WHEEL_COUNT = 3;
constexpr std::array<size_t, WHEEL_COUNT> WHEEL_STATE_ANGULAR_VEL_IDXS{{4, 9, 14}};

constexpr std::array<unsigned, WHEEL_COUNT> PIN_RPWM{{10, 4, 6}};
constexpr std::array<unsigned, WHEEL_COUNT> PIN_LPWM{{9, 17, 13}};
constexpr std::array<unsigned, WHEEL_COUNT> PIN_REN{{11, 8, 19}};
constexpr std::array<unsigned, WHEEL_COUNT> PIN_LEN{{5, 22, 26}};

constexpr unsigned PWM_FREQ = 20000;
constexpr unsigned PWM_RANGE = 255;

constexpr double PWM_START_MOVE = 22.0;
constexpr double PWM_MAX = 255.0;

constexpr double REF_DEADBAND_OMEGA = 0.00;
constexpr double DT_MIN = 1e-3;
constexpr double DT_MAX = 0.05;

double clamp(double x, double lo, double hi)
{
  return std::max(lo, std::min(hi, x));
}

class PIController
{
public:
  PIController(double kp, double ki, double i_limit = 120.0)
  : kp_(kp),
    ki_(ki),
    i_limit_(i_limit)
  {
  }

  std::pair<double, double> update(double setpoint, double measurement, double dt)
  {
    dt = clamp(dt, DT_MIN, DT_MAX);

    const double error = setpoint - measurement;
    if (!initialized_) {
      initialized_ = true;
    }

    integral_ += error * dt;
    integral_ = clamp(integral_, -i_limit_, i_limit_);

    const double p = kp_ * error;
    const double temp = p + ki_ * integral_;

    double u = temp;
    if (temp > PWM_MAX) {
      u = PWM_MAX;
      if (ki_ != 0.0) {
        integral_ = clamp((PWM_MAX - p) / ki_, -i_limit_, i_limit_);
      }
    } else if (temp < 0.0) {
      u = 0.0;
      if (ki_ != 0.0) {
        integral_ = clamp((0.0 - p) / ki_, -i_limit_, i_limit_);
      }
    }

    return {u, error};
  }

  void reset()
  {
    integral_ = 0.0;
    initialized_ = false;
  }

private:
  double kp_;
  double ki_;
  double i_limit_;
  double integral_{0.0};
  bool initialized_{false};
};
}  // namespace wheel_velocity

// ==== LQR CORE BEGIN (plain math, no ROS: the simulator compiles exactly this block) ====
namespace lqr_core
{
// State feedback for one axis. All values are in the direction in which a positive command
// drives the robot; theta > 0 means leaning toward + .
//   accel = K_TH*theta + K_THD*theta_dot + K_X*x + K_V*v + K_C*v_cmd + K_I*integral(x)
//   v_cmd += accel*dt
struct Gains
{
  double th, thd, x, v, c, i;
};

constexpr double X_ERR_MAX = 1.0;      // m, returns to the start place unless pushed further than this
constexpr double TRIM_MAX = 0.10;      // rad, largest balance-angle error the integral may correct
constexpr double V_MAX = 1.2;          // m/s
constexpr double ACCEL_MAX = 3.5;      // m/s^2, faster than this the wheels slip on the ball

struct Axis
{
  double v_cmd{0.0};
  double x_ref{0.0};
  double xi{0.0};
  double accel{0.0};

  void start(double x_now)
  {
    v_cmd = 0.0;
    xi = 0.0;
    accel = 0.0;
    x_ref = x_now;
  }

  double step(const Gains & k, double theta, double theta_dot, double x, double v, double dt)
  {
    x_ref = std::clamp(x_ref, x - X_ERR_MAX, x + X_ERR_MAX);
    const double ex = x - x_ref;
    if (k.i > 1e-9) {
      const double lim = TRIM_MAX * k.th / k.i;
      xi = std::clamp(xi + ex * dt, -lim, lim);
    }
    accel = k.th * theta + k.thd * theta_dot + k.x * ex + k.v * v + k.c * v_cmd + k.i * xi;
    accel = std::clamp(accel, -ACCEL_MAX, ACCEL_MAX);
    v_cmd = std::clamp(v_cmd + accel * dt, -V_MAX, V_MAX);
    return v_cmd;
  }
};

// Signed wheel speed controller: feedforward from the identified motor + PI on the signed error.
struct Wheel
{
  double kff{3.1};        // PWM per rad/s
  double friction{42.0};  // PWM, friction measured in the logs is 35-55
  double kp{25.0};        // PWM per rad/s of error
  double ki{12.0};        // PWM per rad of error
  double integral{0.0};   // PWM

  void reset() {integral = 0.0;}

  double step(double ref, double meas, double dt)
  {
    const double err = ref - meas;
    const double base = kff * ref + friction * std::tanh(ref / 1.0) + kp * err;
    const double next = std::clamp(integral + ki * err * dt, -80.0, 80.0);
    const double u = base + next;
    if (std::abs(u) < 255.0 || u * err < 0.0) {
      integral = next;
    }
    return std::clamp(base + integral, -255.0, 255.0);
  }
};
}  // namespace lqr_core
// ==== LQR CORE END ====

namespace lqr_control
{
constexpr double r_k = 0.0425;

// Feedback gains found in simulation matched to the balancing logs of 2026-12-28.
//                              theta theta_dot x     v     v_cmd  integral(x)
constexpr lqr_core::Gains GAINS{16.0, 6.5, 1.25, 4.0, -0.85, 0.08};
constexpr double GAIN_SCALE_STEP = 0.1;

constexpr double MAX_START_TILT = 0.15;  // rad
constexpr double FALL_TILT = 0.35;       // rad (20 deg): motors off
constexpr double IMU_TIMEOUT_S = 0.05;

// The encoders count negative when a wheel turns in its positive command direction.
constexpr double ENCODER_SIGN = -1.0;

constexpr double MAX_W_RAD = 35.0;

constexpr double R_BALL = 0.125;

constexpr double PI_VALUE = 3.14159265358979323846;
constexpr double SQRT3_2 = 0.86602540378;
constexpr double SQRT2_2 = 0.70710678;

struct TerminalState
{
  int fd{-1};
  FILE * file{nullptr};
  bool close_file{false};
  bool old_settings_valid{false};
  termios old_settings{};
};

TerminalState setup_terminal()
{
  TerminalState terminal;
  terminal.file = ::fopen("/dev/tty", "r");
  if (terminal.file == nullptr) {
    terminal.file = stdin;
  } else {
    terminal.close_file = true;
  }

  terminal.fd = ::fileno(terminal.file);
  if (terminal.fd < 0) {
    throw std::runtime_error("cannot access terminal file descriptor");
  }

  if (::tcgetattr(terminal.fd, &terminal.old_settings) != 0) {
    throw std::runtime_error("tcgetattr failed: " + std::string(std::strerror(errno)));
  }
  terminal.old_settings_valid = true;

  termios new_settings = terminal.old_settings;
  new_settings.c_lflag &= static_cast<tcflag_t>(~(ICANON | ECHO));
  new_settings.c_cc[VMIN] = 1;
  new_settings.c_cc[VTIME] = 0;

  if (::tcsetattr(terminal.fd, TCSADRAIN, &new_settings) != 0) {
    throw std::runtime_error("tcsetattr failed: " + std::string(std::strerror(errno)));
  }

  return terminal;
}

void restore_terminal(TerminalState & terminal)
{
  if (terminal.old_settings_valid) {
    ::tcsetattr(terminal.fd, TCSADRAIN, &terminal.old_settings);
  }
  if (terminal.close_file && terminal.file != nullptr) {
    ::fclose(terminal.file);
  }
}
}  // namespace lqr_control

class BallbotCombinedNode : public rclcpp::Node
{
public:
  BallbotCombinedNode()
  : Node("ballbot_combined_node"),
    imu_i2c_("/dev/i2c-1", imu_filter::I2C_ADDRESS),
    imu_last_time_(std::chrono::steady_clock::now()),
    wheel_last_time_(get_clock()->now()),
    lqr_last_time_(get_clock()->now())
  {
    publish_compat_topics_ = declare_parameter<bool>("publish_compat_topics", true);

    if (publish_compat_topics_) {
      imu_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("/imu/kalman_state", 1);
      wheel_state_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("wheel_state", 1);
      wheel1_speed_pub_ = create_publisher<std_msgs::msg::Float64>("wheel1_speed", 1);
      vel_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("vel_from_controller", 1);
      dir_pub_ = create_publisher<std_msgs::msg::Int32MultiArray>("motor_direction", 1);
    }

    imu_filter::initialize_lsm6dso32(imu_i2c_);

    pi_ = pigpio_start(nullptr, nullptr);
    if (pi_ < 0) {
      throw std::runtime_error("pigpiod not running");
    }

    setup_encoder_gpio();
    setup_motor_gpio();

    imu_msg_.data.assign(8, 0.0);
    encoder_msg_.data.assign(16, 0.0);
    lqr_msg_.data = {0.0, 0.0, 0.0};
    dir_msg_.data = {0, 0, 0};

    encoder_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    lqr_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    encoder_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / encoder_odom::PUBLISH_RATE),
      std::bind(&BallbotCombinedNode::encoder_publish_state, this),
      encoder_group_);

    lqr_timer_ = create_wall_timer(
      std::chrono::duration<double>(0.004),
      std::bind(&BallbotCombinedNode::lqr_control_loop, this),
      lqr_group_);

    wheel_stop_all();

    open_log();

    imu_thread_ = std::thread(&BallbotCombinedNode::imu_loop, this);
    keyboard_thread_ = std::thread(&BallbotCombinedNode::keyboard_loop, this);

    RCLCPP_INFO(get_logger(), "Combined ballbot node started");
    RCLCPP_INFO(
      get_logger(),
      "publish_compat_topics=%s",
      publish_compat_topics_ ? "true" : "false");
    RCLCPP_INFO(
      get_logger(),
      "MOTORS OFF. Hold the robot upright on the ball and press SPACE to start.");
    RCLCPP_INFO(get_logger(), "Keys: SPACE -> start/stop, q/a -> all gains +/-10%%, x -> exit");
    lqr_print_status();
  }

  ~BallbotCombinedNode() override
  {
    cleanup();
  }

  void cleanup()
  {
    if (cleaned_up_.exchange(true)) {
      return;
    }

    imu_stop_.store(true);
    keyboard_stop_.store(true);

    if (encoder_timer_) {
      encoder_timer_->cancel();
    }
    if (lqr_timer_) {
      lqr_timer_->cancel();
    }

    if (imu_thread_.joinable()) {
      imu_thread_.join();
    }
    if (keyboard_thread_.joinable()) {
      keyboard_thread_.join();
    }

    if (pi_ >= 0) {
      wheel_stop_all();

      for (int callback_id : encoder_callbacks_) {
        if (callback_id >= 0) {
          callback_cancel(callback_id);
        }
      }

      pigpio_stop(pi_);
      pi_ = -1;
    }
  }

private:
  struct EncoderCallbackContext
  {
    BallbotCombinedNode * node{nullptr};
    size_t motor_idx{0};
    bool channel_a{false};
  };

  static void encoder_callback_static(
    int, unsigned, unsigned level, uint32_t tick, void * userdata)
  {
    auto * context = static_cast<EncoderCallbackContext *>(userdata);
    if (context != nullptr && context->node != nullptr) {
      context->node->encoder_callback(context->motor_idx, context->channel_a, level, tick);
    }
  }

  void setup_encoder_gpio()
  {
    const auto now = std::chrono::steady_clock::now();
    encoder_last_edge_time_.fill(now);

    for (size_t i = 0; i < wheel_velocity::WHEEL_COUNT; ++i) {
      set_mode(pi_, encoder_pins_a_[i], PI_INPUT);
      set_mode(pi_, encoder_pins_b_[i], PI_INPUT);
      set_pull_up_down(pi_, encoder_pins_a_[i], PI_PUD_UP);
      set_pull_up_down(pi_, encoder_pins_b_[i], PI_PUD_UP);
      set_glitch_filter(pi_, encoder_pins_a_[i], encoder_odom::GLITCH_US);
      set_glitch_filter(pi_, encoder_pins_b_[i], encoder_odom::GLITCH_US);
      const int a = gpio_read(pi_, encoder_pins_a_[i]) ? 1 : 0;
      const int b = gpio_read(pi_, encoder_pins_b_[i]) ? 1 : 0;
      encoder_ab_state_[i] = (a << 1) | b;

      encoder_callback_contexts_[i * 2] = EncoderCallbackContext{this, i, true};
      encoder_callback_contexts_[i * 2 + 1] = EncoderCallbackContext{this, i, false};
      encoder_callbacks_[i * 2] = callback_ex(
        pi_, encoder_pins_a_[i], EITHER_EDGE,
        &BallbotCombinedNode::encoder_callback_static,
        &encoder_callback_contexts_[i * 2]);
      encoder_callbacks_[i * 2 + 1] = callback_ex(
        pi_, encoder_pins_b_[i], EITHER_EDGE,
        &BallbotCombinedNode::encoder_callback_static,
        &encoder_callback_contexts_[i * 2 + 1]);
    }
  }

  void setup_motor_gpio()
  {
    for (size_t i = 0; i < wheel_velocity::WHEEL_COUNT; ++i) {
      gpio_write(pi_, wheel_velocity::PIN_REN[i], 1);
      gpio_write(pi_, wheel_velocity::PIN_LEN[i], 1);
      set_PWM_frequency(pi_, wheel_velocity::PIN_RPWM[i], wheel_velocity::PWM_FREQ);
      set_PWM_frequency(pi_, wheel_velocity::PIN_LPWM[i], wheel_velocity::PWM_FREQ);
      set_PWM_range(pi_, wheel_velocity::PIN_RPWM[i], wheel_velocity::PWM_RANGE);
      set_PWM_range(pi_, wheel_velocity::PIN_LPWM[i], wheel_velocity::PWM_RANGE);
    }
  }

  void imu_loop()
  {
    while (!imu_stop_.load() && rclcpp::ok()) {
      imu_loop_once();
    }
  }

  void imu_loop_once()
  {
    const auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - imu_last_time_).count();
    imu_last_time_ = now;

    if (dt <= 0.0) {
      dt = 0.001;
    }

    uint8_t rx[imu_filter::BURST_LEN] = {};
    if (!imu_i2c_.read_burst(imu_filter::BURST_START_REG, rx, imu_filter::BURST_LEN)) {
      return;
    }

    const int16_t gx_raw = imu_filter::le_i16(rx, 0);
    const int16_t gy_raw = imu_filter::le_i16(rx, 2);
    const int16_t gz_raw = imu_filter::le_i16(rx, 4);
    const int16_t ax_raw = imu_filter::le_i16(rx, 6);
    const int16_t ay_raw = imu_filter::le_i16(rx, 8);
    const int16_t az_raw = imu_filter::le_i16(rx, 10);

    const double ax = ax_raw * imu_filter::ACC_LSB_TO_MS2;
    const double ay = ay_raw * imu_filter::ACC_LSB_TO_MS2;
    const double az = az_raw * imu_filter::ACC_LSB_TO_MS2;

    const double gx = gx_raw * imu_filter::GYRO_LSB_TO_RAD_S;
    const double gy = gy_raw * imu_filter::GYRO_LSB_TO_RAD_S;
    const double gz = gz_raw * imu_filter::GYRO_LSB_TO_RAD_S;

    if (motors_on_.load()) {
      imu_filter_.reset_bias_window();
    } else {
      imu_filter_.learn_bias(gx, gy, gz, dt);
    }

    const auto state = imu_filter_.step(
      ax, ay, az, gx, gy, gz, dt,
      motors_on_.load() ? imu_filter::ACC_TAU_BALANCING_S : imu_filter::ACC_TAU_IDLE_S);

    auto & data = imu_msg_.data;
    data[0] = state[0] + imu_filter::ROLL_OFFSET;
    data[1] = state[1] + imu_filter::PITCH_OFFSET;
    data[2] = state[2];
    data[3] = state[3];
    data[4] = state[4];
    data[5] = state[5];
    data[6] = state[6];
    data[7] = state[7];

    {
      std::lock_guard<std::mutex> guard(imu_state_lock_);
      imu_state_[0] = data[0];
      imu_state_[1] = data[1];
      imu_state_[2] = data[2];
      imu_state_[3] = data[3];
      imu_state_[4] = data[4];
      imu_state_[5] = data[5];
      imu_state_[6] = data[6];
      imu_state_[7] = data[7];
      imu_stamp_ = std::chrono::steady_clock::now();
      imu_count_++;
      imu_acc_ = {{
        std::atan2(-ax, std::sqrt(ay * ay + az * az)) + imu_filter::PITCH_OFFSET,
        std::atan2(ay, az) + imu_filter::ROLL_OFFSET,
        std::sqrt(ax * ax + ay * ay + az * az)}};
    }

    if (publish_compat_topics_ && imu_pub_) {
      imu_pub_->publish(imu_msg_);
    }
  }

  void encoder_set_directions(const std::array<int32_t, wheel_velocity::WHEEL_COUNT> & directions)
  {
    std::lock_guard<std::mutex> guard(encoder_lock_);
    for (size_t i = 0; i < wheel_velocity::WHEEL_COUNT; ++i) {
      encoder_direction_[i] = static_cast<int>(directions[i]);
    }
  }

  void encoder_callback(size_t motor_idx, bool channel_a, unsigned level, uint32_t tick)
  {
    std::lock_guard<std::mutex> guard(encoder_lock_);
    if (level > 1) {
      return;
    }

    const int old_state = encoder_ab_state_[motor_idx];
    const int new_state = channel_a ?
      ((static_cast<int>(level) << 1) | (old_state & 1)) :
      ((old_state & 2) | static_cast<int>(level));
    if (new_state == old_state) {
      return;
    }

    encoder_ab_state_[motor_idx] = new_state;
    const int step = encoder_odom::QUADRATURE_DELTA[old_state][new_state];
    if (step == 0) {
      encoder_illegal_transitions_[motor_idx]++;
      return;
    }

    encoder_position_ticks_[motor_idx] += step;
    encoder_last_edge_time_[motor_idx] = std::chrono::steady_clock::now();

    if (!encoder_last_edge_tick_valid_[motor_idx]) {
      encoder_last_edge_tick_us_[motor_idx] = tick;
      encoder_last_edge_tick_valid_[motor_idx] = true;
      return;
    }

    const uint32_t dt_us = encoder_odom::tick_diff(encoder_last_edge_tick_us_[motor_idx], tick);
    encoder_last_edge_tick_us_[motor_idx] = tick;

    if (dt_us == 0) {
      return;
    }

    const double period = dt_us * 1e-6;
    if (period < encoder_odom::MIN_VALID_PERIOD_S || period > encoder_odom::MAX_VALID_PERIOD_S) {
      return;
    }

    encoder_period_hist_[motor_idx].push_back(period);
    if (encoder_period_hist_[motor_idx].size() > 3) {
      encoder_period_hist_[motor_idx].pop_front();
    }

    const double period_med = encoder_odom::median(encoder_period_hist_[motor_idx]);
    const double omega_est = encoder_odom::TWO_PI / (encoder_ticks_per_rev_ * period_med);
    const double alpha = omega_est > encoder_odom::HIGH_SPEED_THRESHOLD ?
      encoder_odom::PERIOD_EMA_ALPHA_HIGH : encoder_odom::PERIOD_EMA_ALPHA_LOW;

    if (!encoder_period_ema_init_[motor_idx]) {
      encoder_period_ema_[motor_idx] = period_med;
      encoder_period_ema_init_[motor_idx] = true;
    } else {
      encoder_period_ema_[motor_idx] =
        alpha * period_med + (1.0 - alpha) * encoder_period_ema_[motor_idx];
    }

    const double omega =
      encoder_odom::TWO_PI / (encoder_ticks_per_rev_ * encoder_period_ema_[motor_idx]);
    encoder_omega_filtered_[motor_idx] = step * omega;
  }

  void encoder_publish_state()
  {
    const auto now = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(now - encoder_prev_time_).count();
    encoder_prev_time_ = now;

    std::array<int64_t, 3> ticks{};
    std::array<double, 3> omega{};
    std::array<std::chrono::steady_clock::time_point, 3> last_edge_time{};
    {
      std::lock_guard<std::mutex> guard(encoder_lock_);
      ticks = encoder_position_ticks_;
      omega = encoder_omega_filtered_;
      last_edge_time = encoder_last_edge_time_;
    }

    const auto omega_before_loop = omega;
    for (size_t i = 0; i < 3; ++i) {
      if (std::chrono::duration<double>(now - last_edge_time[i]).count() >
        encoder_odom::STOP_TIMEOUT)
      {
        omega[i] = 0.0;
        continue;
      }

      const int64_t delta_ticks = ticks[i] - encoder_prev_ticks_[i];
      encoder_dt_accum_[i] += dt;
      encoder_tick_accum_[i] += delta_ticks;

      if (encoder_dt_accum_[i] >= encoder_odom::DT_ACCUM_MIN) {
        const double omega_dt =
          (encoder_tick_accum_[i] / encoder_ticks_per_rev_) * encoder_odom::TWO_PI /
          encoder_dt_accum_[i];

        encoder_dt_accum_[i] = 0.0;
        encoder_tick_accum_[i] = 0;

        if (std::abs(omega[i]) > encoder_odom::HIGH_SPEED_THRESHOLD) {
          omega[i] = 0.5 * omega[i] + 0.5 * omega_dt;
        }
      }

      const double max_step = encoder_odom::OMEGA_RATE_LIMIT * dt;
      const double diff = omega[i] - omega_before_loop[i];

      if (std::abs(diff) > max_step) {
        omega[i] = omega_before_loop[i] + std::copysign(max_step, diff);
      }

      omega[i] = 0.8 * omega[i] + 0.2 * omega_before_loop[i];
    }

    encoder_prev_ticks_ = ticks;
    {
      std::lock_guard<std::mutex> guard(encoder_lock_);
      encoder_omega_filtered_ = omega;
    }

    auto & data = encoder_msg_.data;
    const double now_s = get_clock()->now().nanoseconds() * 1e-9;
    data[0] = static_cast<double>(now_s);

    for (size_t i = 0; i < 3; ++i) {
      const double rev = ticks[i] / encoder_ticks_per_rev_;
      const double angle = rev * encoder_odom::TWO_PI;
      const double distance = rev * encoder_wheel_circ_;
      const double linear_vel = omega[i] * encoder_wheel_circ_ / encoder_odom::TWO_PI;

      const size_t base = 1 + i * 5;
      data[base + 0] = static_cast<double>(ticks[i]);
      data[base + 1] = angle;
      data[base + 2] = distance;
      data[base + 3] = omega[i];
      data[base + 4] = linear_vel;
    }

    wheel_state_update(encoder_msg_);

    if (publish_compat_topics_ && wheel_state_pub_ && wheel1_speed_pub_) {
      std_msgs::msg::Float64 speed_msg;
      speed_msg.data = static_cast<double>(omega[0]);
      wheel1_speed_pub_->publish(speed_msg);
      wheel_state_pub_->publish(encoder_msg_);
    }
  }

  void wheel_ref_update(const std::array<double, wheel_velocity::WHEEL_COUNT> & refs)
  {
    std::lock_guard<std::mutex> guard(wheel_lock_);
    wheel_ref_vel_ = refs;
  }

  int wheel_apply_motor(size_t i, double duty, int direction)
  {
    const int duty_int = static_cast<int>(
      wheel_velocity::clamp(duty, 0.0, wheel_velocity::PWM_MAX));

    if (pi_ < 0) {
      return duty_int;
    }

    if (direction > 0) {
      set_PWM_dutycycle(pi_, wheel_velocity::PIN_LPWM[i], 0);
      set_PWM_dutycycle(pi_, wheel_velocity::PIN_RPWM[i], duty_int);
    } else if (direction < 0) {
      set_PWM_dutycycle(pi_, wheel_velocity::PIN_RPWM[i], 0);
      set_PWM_dutycycle(pi_, wheel_velocity::PIN_LPWM[i], duty_int);
    } else {
      set_PWM_dutycycle(pi_, wheel_velocity::PIN_RPWM[i], 0);
      set_PWM_dutycycle(pi_, wheel_velocity::PIN_LPWM[i], 0);
    }

    return duty_int;
  }

  void wheel_stop_all()
  {
    std::array<int32_t, wheel_velocity::WHEEL_COUNT> directions{{0, 0, 0}};

    {
      std::lock_guard<std::mutex> guard(wheel_lock_);
      for (size_t i = 0; i < wheel_velocity::WHEEL_COUNT; ++i) {
        wheel_apply_motor(i, 0.0, 0);
        wheel_ctrl_[i].reset();
      }

      for (size_t i = 0; i < wheel_velocity::WHEEL_COUNT; ++i) {
        dir_msg_.data[i] = directions[i];
      }
    }

    encoder_set_directions(directions);

    if (publish_compat_topics_ && dir_pub_) {
      dir_pub_->publish(dir_msg_);
    }
  }

  void wheel_state_update(const std_msgs::msg::Float64MultiArray & msg)
  {
    if (msg.data.size() < 16) {
      return;
    }

    std::array<int32_t, wheel_velocity::WHEEL_COUNT> dir_out{{0, 0, 0}};

    {
      std::lock_guard<std::mutex> guard(wheel_lock_);

      for (size_t i = 0; i < wheel_velocity::WHEEL_COUNT; ++i) {
        wheel_meas_vel_[i] =
          static_cast<double>(msg.data[wheel_velocity::WHEEL_STATE_ANGULAR_VEL_IDXS[i]]);
      }

      wheel_distance_ = {{msg.data[3], msg.data[8], msg.data[13]}};
      const double s1_raw = static_cast<double>(msg.data[3]);
      const double s2_raw = static_cast<double>(msg.data[8]);
      const double s3_raw = static_cast<double>(msg.data[13]);

      const double u1_raw = static_cast<double>(msg.data[5]);
      const double u2_raw = static_cast<double>(msg.data[10]);
      const double u3_raw = static_cast<double>(msg.data[15]);

      // All three wheels turning together only twists the robot on the ball; it is not motion.
      const double s_twist = (s1_raw + s2_raw + s3_raw) / 3.0;
      const double u_twist = (u1_raw + u2_raw + u3_raw) / 3.0;

      const double s1 = s3_raw - s_twist;
      const double s2 = s2_raw - s_twist;
      const double s3 = s1_raw - s_twist;

      const double u1 = u3_raw - u_twist;
      const double u2 = u2_raw - u_twist;
      const double u3 = u1_raw - u_twist;

      const double c = lqr_control::SQRT2_2;

      const double psi_pos = -s1 / (lqr_control::R_BALL * c);
      const double phi_pos = (s3 - s2) /
        (2.0 * lqr_control::SQRT3_2 * lqr_control::R_BALL * c);
      lqr_pos_x_meas_ = lqr_control::R_BALL * c * (phi_pos + psi_pos);
      lqr_pos_y_meas_ = lqr_control::R_BALL * c * (-phi_pos + psi_pos);

      const double psi_vel = -u1 / (lqr_control::R_BALL * c);
      const double phi_vel = (u3 - u2) /
        (2.0 * lqr_control::SQRT3_2 * lqr_control::R_BALL * c);
      lqr_vel_x_meas_ = lqr_control::R_BALL * c * (phi_vel + psi_vel);
      lqr_vel_y_meas_ = lqr_control::R_BALL * c * (-phi_vel + psi_vel);

      const auto now = get_clock()->now();
      double dt = (now - wheel_last_time_).nanoseconds() * 1e-9;
      wheel_last_time_ = now;
      dt = wheel_velocity::clamp(dt, wheel_velocity::DT_MIN, wheel_velocity::DT_MAX);

      for (size_t i = 0; i < wheel_velocity::WHEEL_COUNT; ++i) {
        if (!motors_on_.load()) {
          wheel_ctrl_[i].reset();
          wheel_pwm_[i] = 0;
          wheel_apply_motor(i, 0.0, 0);
          continue;
        }

        const double meas = lqr_control::ENCODER_SIGN * wheel_meas_vel_[i];
        const double u = wheel_ctrl_[i].step(wheel_ref_vel_[i], meas, dt);
        const int direction = u > 0.0 ? 1 : (u < 0.0 ? -1 : 0);

        dir_out[i] = direction;
        wheel_pwm_[i] = static_cast<int>(u);
        wheel_apply_motor(i, std::abs(u), direction);
      }

      for (size_t i = 0; i < wheel_velocity::WHEEL_COUNT; ++i) {
        dir_msg_.data[i] = dir_out[i];
      }
    }

    encoder_set_directions(dir_out);

    if (publish_compat_topics_ && dir_pub_) {
      dir_pub_->publish(dir_msg_);
    }
  }

  void lqr_print_status()
  {
    const auto k = scaled_gains();
    RCLCPP_INFO(
      get_logger(), "gains x%.1f: th=%.1f thd=%.1f x=%.2f v=%.1f v_cmd=%.1f i=%.3f",
      gain_scale_.load(), k.th, k.thd, k.x, k.v, k.c, k.i);
  }

  lqr_core::Gains scaled_gains() const
  {
    const double s = gain_scale_.load();
    const auto & g = lqr_control::GAINS;
    return {g.th * s, g.thd * s, g.x * s, g.v * s, g.c * s, g.i * s};
  }

  void keyboard_loop()
  {
    lqr_control::TerminalState terminal;
    bool configured = false;

    try {
      terminal = lqr_control::setup_terminal();
      configured = true;

      while (!keyboard_stop_.load()) {
        fd_set read_set;
        FD_ZERO(&read_set);
        FD_SET(terminal.fd, &read_set);

        timeval timeout{};
        timeout.tv_sec = 0;
        timeout.tv_usec = 100000;

        const int ready = ::select(terminal.fd + 1, &read_set, nullptr, nullptr, &timeout);
        if (ready <= 0) {
          continue;
        }

        char ch = '\0';
        if (::read(terminal.fd, &ch, 1) != 1) {
          continue;
        }

        bool changed = true;
        {
          if (ch == ' ') {
            start_stop_request_.store(true);
            changed = false;
          } else if (ch == 'q') {
            gain_scale_.store(std::min(2.0, gain_scale_.load() + lqr_control::GAIN_SCALE_STEP));
          } else if (ch == 'a') {
            gain_scale_.store(std::max(0.3, gain_scale_.load() - lqr_control::GAIN_SCALE_STEP));
          } else if (ch == 'x') {
            RCLCPP_INFO(get_logger(), "Exit requested from keyboard");
            keyboard_stop_.store(true);
            rclcpp::shutdown();
            break;
          } else {
            changed = false;
          }
        }

        if (changed) {
          lqr_print_status();
        }
      }
    } catch (const std::exception & error) {
      RCLCPP_ERROR(get_logger(), "Keyboard thread error: %s", error.what());
    }

    if (configured) {
      lqr_control::restore_terminal(terminal);
    }
  }

  // A new file for every start of the program, so a run is never overwritten.
  void open_log()
  {
    const char * home = std::getenv("HOME");
    const std::string folder = home != nullptr ? home : "/tmp";
    char stamp[32] = "run";
    const std::time_t now = std::time(nullptr);
    std::tm local{};
    if (::localtime_r(&now, &local) != nullptr) {
      std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", &local);
    }
    const std::string base = folder + "/LQR_run_" + stamp;
    csv_path_ = base + ".csv";
    for (int n = 2; ::access(csv_path_.c_str(), F_OK) == 0; ++n) {
      csv_path_ = base + "_" + std::to_string(n) + ".csv";
    }
    csv_.open(csv_path_);
    if (!csv_.is_open()) {
      RCLCPP_ERROR(get_logger(), "CANNOT WRITE LOG: %s", csv_path_.c_str());
      return;
    }
    csv_ << "time_ns,dt_s,motors_on,gain_scale,pitch_rad,roll_rad,pitch_rate_rad_s,roll_rate_rad_s,"
      "x_m,y_m,vx_mps,vy_mps,x_ref_m,y_ref_m,xi_x,xi_y,cmd_x,cmd_y,"
      "w1_ref,w2_ref,w3_ref,w1_meas,w2_meas,w3_meas,w1_pwm,w2_pwm,w3_pwm,"
      "d1_m,d2_m,d3_m,imu_age_s,imu_count,acc_pitch_rad,acc_roll_rad,acc_norm\n";
    csv_.flush();
    RCLCPP_INFO(get_logger(), "LQR LOG: %s", csv_path_.c_str());
  }

  void motors_off(const char * reason)
  {
    motors_on_.store(false);
    wheel_ref_update({{0.0, 0.0, 0.0}});
    RCLCPP_WARN(get_logger(), "MOTORS OFF: %s. Press SPACE to start again.", reason);
    csv_flush_request_ = true;
    RCLCPP_INFO(get_logger(), "LQR LOG saved: %s", csv_path_.c_str());
  }

  void lqr_control_loop()
  {
    const auto now = get_clock()->now();
    double dt = (now - lqr_last_time_).nanoseconds() * 1e-9;
    lqr_last_time_ = now;
    if (dt <= 0.0) {
      return;
    }
    dt = std::min(dt, 0.02);

    double roll = 0.0;
    double pitch = 0.0;
    double roll_rate = 0.0;
    double pitch_rate = 0.0;
    double imu_age = 0.0;
    uint64_t imu_count = 0;
    std::array<double, 3> acc{};
    {
      std::lock_guard<std::mutex> guard(imu_state_lock_);
      roll = imu_state_[0];
      pitch = imu_state_[1];
      roll_rate = imu_state_[2];
      pitch_rate = imu_state_[3];
      imu_count = imu_count_;
      acc = imu_acc_;
      imu_age = std::chrono::duration<double>(
        std::chrono::steady_clock::now() - imu_stamp_).count();
    }

    double x = 0.0;
    double y = 0.0;
    double vx = 0.0;
    double vy = 0.0;
    std::array<double, wheel_velocity::WHEEL_COUNT> measured{};
    std::array<int, wheel_velocity::WHEEL_COUNT> pwm{};
    std::array<double, wheel_velocity::WHEEL_COUNT> wheel_distance{};
    {
      std::lock_guard<std::mutex> guard(wheel_lock_);
      x = lqr_pos_x_meas_;
      y = lqr_pos_y_meas_;
      vx = lqr_vel_x_meas_;
      vy = lqr_vel_y_meas_;
      measured = wheel_meas_vel_;
      pwm = wheel_pwm_;
      wheel_distance = wheel_distance_;
    }

    const double tilt = std::max(std::abs(pitch), std::abs(roll));
    const bool imu_ok = imu_age < lqr_control::IMU_TIMEOUT_S;

    if (start_stop_request_.exchange(false)) {
      if (motors_on_.load()) {
        motors_off("stopped from keyboard");
      } else if (!imu_ok || tilt > lqr_control::MAX_START_TILT) {
        RCLCPP_WARN(
          get_logger(), "Not started: hold it more upright (pitch=%.3f roll=%.3f)", pitch, roll);
      } else {
        axis_x_.start(x);
        axis_y_.start(y);
        wheel_ref_update({{0.0, 0.0, 0.0}});
        motors_on_.store(true);
        RCLCPP_INFO(get_logger(), "BALANCING: let go gently");
      }
    }

    if (motors_on_.load() && tilt > lqr_control::FALL_TILT) {
      motors_off("tilted more than 20 degrees");
    } else if (motors_on_.load() && !imu_ok) {
      motors_off("no fresh IMU data");
    }

    std::array<double, wheel_velocity::WHEEL_COUNT> refs{{0.0, 0.0, 0.0}};
    if (motors_on_.load()) {
      // x axis <-> pitch, y axis <-> roll
      const auto k = scaled_gains();
      // Turn the IMU tilt into the wheel directions.
      static const double imu_c = std::cos(imu_filter::IMU_YAW_DEG * M_PI / 180.0);
      static const double imu_s = std::sin(imu_filter::IMU_YAW_DEG * M_PI / 180.0);
      const double tilt_x = imu_c * pitch - imu_s * roll;
      const double tilt_y = imu_s * pitch + imu_c * roll;
      const double tilt_rate_x = imu_c * pitch_rate - imu_s * roll_rate;
      const double tilt_rate_y = imu_s * pitch_rate + imu_c * roll_rate;
      const double cmd_x = axis_x_.step(k, tilt_x, tilt_rate_x, x, vx, dt);
      const double cmd_y = axis_y_.step(k, tilt_y, tilt_rate_y, y, vy, dt);

      const double c = lqr_control::SQRT2_2;
      const double vx_r = c * cmd_x - c * cmd_y;
      const double vy_r = c * cmd_x + c * cmd_y;
      double w1 = -vy_r * c / lqr_control::r_k;
      double w2 = (-lqr_control::SQRT3_2 * vx_r + 0.5 * vy_r) * c / lqr_control::r_k;
      double w3 = (lqr_control::SQRT3_2 * vx_r + 0.5 * vy_r) * c / lqr_control::r_k;

      const double max_w = std::max({std::abs(w1), std::abs(w2), std::abs(w3)});
      if (max_w > lqr_control::MAX_W_RAD) {
        const double scale = lqr_control::MAX_W_RAD / max_w;
        w1 *= scale;
        w2 *= scale;
        w3 *= scale;
        axis_x_.v_cmd *= scale;
        axis_y_.v_cmd *= scale;
      }

      refs = {{-w3, -w2, -w1}};
      wheel_ref_update(refs);
    }

    lqr_msg_.data = {refs[0], refs[1], refs[2]};
    if (publish_compat_topics_ && vel_pub_) {
      vel_pub_->publish(lqr_msg_);
    }

    if (csv_.is_open()) {
      csv_ << now.nanoseconds() << ',' << dt << ',' << (motors_on_.load() ? 1 : 0) << ','
           << gain_scale_.load() << ',' << pitch << ',' << roll << ',' << pitch_rate << ','
           << roll_rate << ',' << x << ',' << y << ',' << vx << ',' << vy << ','
           << axis_x_.x_ref << ',' << axis_y_.x_ref << ',' << axis_x_.xi << ',' << axis_y_.xi << ','
           << axis_x_.v_cmd << ',' << axis_y_.v_cmd << ','
           << refs[0] << ',' << refs[1] << ',' << refs[2] << ','
           << measured[0] << ',' << measured[1] << ',' << measured[2] << ','
           << pwm[0] << ',' << pwm[1] << ',' << pwm[2] << ','
           << wheel_distance[0] << ',' << wheel_distance[1] << ',' << wheel_distance[2] << ','
           << imu_age << ',' << imu_count << ',' << acc[0] << ',' << acc[1] << ',' << acc[2] << '\n';
      if (++csv_rows_ % 250 == 0 || csv_flush_request_) {
        csv_flush_request_ = false;
        csv_.flush();
      }
    }

    if (++lqr_log_counter_ >= 125) {
      lqr_log_counter_ = 0;
      RCLCPP_INFO(
        get_logger(), "%s pitch=%.3f roll=%.3f x=%.2f y=%.2f vx=%.2f vy=%.2f cmd=%.2f %.2f",
        motors_on_.load() ? "ON " : "OFF", pitch, roll, x, y, vx, vy, axis_x_.v_cmd, axis_y_.v_cmd);
    }
  }

  bool publish_compat_topics_{true};

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr imu_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr wheel_state_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr wheel1_speed_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr vel_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32MultiArray>::SharedPtr dir_pub_;

  rclcpp::CallbackGroup::SharedPtr encoder_group_;
  rclcpp::CallbackGroup::SharedPtr lqr_group_;
  rclcpp::TimerBase::SharedPtr encoder_timer_;
  rclcpp::TimerBase::SharedPtr lqr_timer_;

  int pi_{-1};
  std::atomic<bool> cleaned_up_{false};

  imu_filter::I2cDevice imu_i2c_;
  imu_filter::TiltEkf imu_filter_;
  std::chrono::steady_clock::time_point imu_last_time_;
  std::atomic<bool> imu_stop_{false};
  std::thread imu_thread_;
  std::mutex imu_state_lock_;
  std::array<double, 8> imu_state_{{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0}};
  std_msgs::msg::Float64MultiArray imu_msg_;

  std::array<unsigned, 3> encoder_pins_a_{
    encoder_odom::ENCODER_PIN_1A,
    encoder_odom::ENCODER_PIN_2A,
    encoder_odom::ENCODER_PIN_3A};
  std::array<unsigned, 3> encoder_pins_b_{
    encoder_odom::ENCODER_PIN_1B,
    encoder_odom::ENCODER_PIN_2B,
    encoder_odom::ENCODER_PIN_3B};
  std::array<int, 6> encoder_callbacks_{{-1, -1, -1, -1, -1, -1}};
  std::array<EncoderCallbackContext, 6> encoder_callback_contexts_{};

  std::mutex encoder_lock_;
  std::array<int, 3> encoder_direction_{{0, 0, 0}};
  std::array<int, 3> encoder_ab_state_{{0, 0, 0}};
  std::array<uint64_t, 3> encoder_illegal_transitions_{{0, 0, 0}};
  std::array<int64_t, 3> encoder_position_ticks_{{0, 0, 0}};
  std::array<uint32_t, 3> encoder_last_edge_tick_us_{{0, 0, 0}};
  std::array<bool, 3> encoder_last_edge_tick_valid_{{false, false, false}};
  std::array<std::chrono::steady_clock::time_point, 3> encoder_last_edge_time_{};
  std::array<std::deque<double>, 3> encoder_period_hist_{};
  std::array<double, 3> encoder_period_ema_{{0.0, 0.0, 0.0}};
  std::array<bool, 3> encoder_period_ema_init_{{false, false, false}};
  std::array<int64_t, 3> encoder_prev_ticks_{{0, 0, 0}};
  std::chrono::steady_clock::time_point encoder_prev_time_{std::chrono::steady_clock::now()};
  std::array<double, 3> encoder_dt_accum_{{0.0, 0.0, 0.0}};
  std::array<int64_t, 3> encoder_tick_accum_{{0, 0, 0}};
  std::array<double, 3> encoder_omega_filtered_{{0.0, 0.0, 0.0}};
  double encoder_ticks_per_rev_{static_cast<double>(encoder_odom::PPR)};
  double encoder_wheel_circ_{encoder_odom::PI_VALUE * encoder_odom::WHEEL_DIAMETER};
  std_msgs::msg::Float64MultiArray encoder_msg_;

  std::mutex wheel_lock_;
  std::array<double, wheel_velocity::WHEEL_COUNT> wheel_ref_vel_{{0.0, 0.0, 0.0}};
  std::array<double, wheel_velocity::WHEEL_COUNT> wheel_meas_vel_{{0.0, 0.0, 0.0}};
  rclcpp::Time wheel_last_time_;
  std::array<lqr_core::Wheel, wheel_velocity::WHEEL_COUNT> wheel_ctrl_{};
  std::array<int, wheel_velocity::WHEEL_COUNT> wheel_pwm_{{0, 0, 0}};
  std_msgs::msg::Int32MultiArray dir_msg_;

  double lqr_pos_x_meas_{0.0};
  double lqr_pos_y_meas_{0.0};
  double lqr_vel_x_meas_{0.0};
  double lqr_vel_y_meas_{0.0};

  lqr_core::Axis axis_x_;
  lqr_core::Axis axis_y_;
  std::atomic<double> gain_scale_{1.0};
  std::atomic<bool> motors_on_{false};
  std::atomic<bool> start_stop_request_{false};
  std::chrono::steady_clock::time_point imu_stamp_{};
  std::ofstream csv_;
  std::string csv_path_;
  uint64_t csv_rows_{0};
  bool csv_flush_request_{false};
  uint64_t imu_count_{0};
  std::array<double, 3> imu_acc_{{0.0, 0.0, 0.0}};
  std::array<double, wheel_velocity::WHEEL_COUNT> wheel_distance_{{0.0, 0.0, 0.0}};
  rclcpp::Time lqr_last_time_;
  int lqr_log_counter_{0};
  std_msgs::msg::Float64MultiArray lqr_msg_;

  std::atomic<bool> keyboard_stop_{false};
  std::thread keyboard_thread_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);

  std::shared_ptr<BallbotCombinedNode> node;
  try {
    node = std::make_shared<BallbotCombinedNode>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();
    executor.remove_node(node);
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("ballbot_combined"), "%s", error.what());
  }

  if (node) {
    node->cleanup();
    node.reset();
  }

  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return 0;
}