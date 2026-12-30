#include <sys/file.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <fstream>
#include <cstdlib>
#include <deque>
#include <fcntl.h>
#include <filesystem>
#include <functional>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <linux/joystick.h>
#include <memory>
#include <mutex>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <termios.h>
#include <thread>
#include <tuple>
#include <unistd.h>
#include <utility>
#include <vector>

#include <pigpiod_if2.h>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/int32_multi_array.hpp"
#include "tf2_ros/transform_broadcaster.h"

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

// Balance angle measured from the accelerometer in the balancing logs of 2026-12-30, after the
// frame was repaired.
constexpr double ROLL_OFFSET = 0.036;
constexpr double PITCH_OFFSET = -0.024;
// The IMU is not exactly level on the robot, so turning on the spot also shows up a little in
// the other two gyro axes and looked like a lean: about 1.5 degrees at 1 rad/s, which made the
// robot drive away while turning. Measured in the log of 2026-12-30; rad/s per rad/s of turning.
constexpr double TURN_IN_PITCH_GYRO = -0.017;
constexpr double TURN_IN_ROLL_GYRO = 0.013;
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
// Accelerometer correction time constants while balancing and with the motors off.
constexpr double ACC_TAU_BALANCING_S = 1.5;
constexpr double ACC_TAU_IDLE_S = 0.4;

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
    double acc_tau, double accel_pitch, double accel_roll)
  {
    // Angles from the balance position. Driving with acceleration a makes the accelerometer
    // read a/G too little, so add it back.
    const double roll_acc = std::atan2(ay, az) + ROLL_OFFSET + accel_roll / G;
    const double pitch_acc =
      std::atan2(-ax, std::sqrt(ay * ay + az * az)) + PITCH_OFFSET + accel_pitch / G;

    if (!initialized_) {
      roll_ = roll_acc;
      pitch_ = pitch_acc;
      initialized_ = true;
    }

    const double bx = bx_;
    const double by = by_;
    const double bz = bz_;

    const double r = gz - bz;
    const double p = gx - bx - TURN_IN_ROLL_GYRO * r;
    const double q = gy - by - TURN_IN_PITCH_GYRO * r;

    double roll = roll_;
    double pitch = pitch_;

    const double sphi = std::sin(roll);
    const double cphi = std::cos(roll);
    const double tth = std::tan(pitch);

    roll += dt * (p + sphi * tth * q + cphi * tth * r);
    pitch += dt * (cphi * q - sphi * r);

    const double k_acc = std::min(1.0, dt / acc_tau);
    roll += k_acc * std::remainder(roll_acc - roll, TWO_PI);
    pitch += k_acc * (pitch_acc - pitch);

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

// The measured speed may differ this much from the counted ticks of the last SPEED_CHECK_S.
constexpr double SPEED_CHECK_S = 0.02;
constexpr double SPEED_CHECK_MAX = 3.0;  // rad/s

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
constexpr double V_MAX = 1.4;          // m/s
constexpr double ACCEL_PER_LEAN = 9.0;  // m/s^2 of driving acceleration that 1 rad of lean gives
constexpr double LEAD_MAX = 0.3;       // m, when driving the target waits if the robot is this far behind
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

  // v_ref is the wanted driving speed and a_ref its change; the target place moves with it.
  double step(
    const Gains & k, double theta, double theta_dot, double x, double v, double v_ref,
    double a_ref, double dt)
  {
    if ((x_ref - x) * v_ref < LEAD_MAX * std::abs(v_ref)) {
      x_ref += v_ref * dt;
    }
    x_ref = std::clamp(x_ref, x - X_ERR_MAX, x + X_ERR_MAX);
    const double ex = x - x_ref;
    if (k.i > 1e-9) {
      const double lim = TRIM_MAX * k.th / k.i;
      xi = std::clamp(xi + ex * dt, -lim, lim);
    }
    // Speeding up by a_ref needs a lean of a_ref / ACCEL_PER_LEAN.
    accel = a_ref + k.th * (theta - a_ref / ACCEL_PER_LEAN) + k.thd * theta_dot + k.x * ex + k.v * (v - v_ref) +
      k.c * (v_cmd - v_ref) + k.i * xi;
    accel = std::clamp(accel, -ACCEL_MAX, ACCEL_MAX);
    v_cmd = std::clamp(v_cmd + accel * dt, -V_MAX, V_MAX);
    return v_cmd;
  }
};

// Signed wheel speed controller: feedforward from the identified motor + PI on the signed error.
struct Wheel
{
  double kff{5.0};        // PWM per rad/s
  double friction{38.0};  // PWM
  double kacc{0.4};       // PWM per rad/s^2, the extra push to speed up in time (0.7 in the logs)
  double kp{35.0};        // PWM per rad/s of error
  double ki{12.0};        // PWM per rad of error
  double integral{0.0};   // PWM

  void reset() {integral = 0.0;}

  double step(double ref, double ref_rate, double meas, double dt)
  {
    const double err = ref - meas;
    const double base = kff * ref + friction * std::tanh(ref / 1.0) + kacc * ref_rate + kp * err;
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

// Feedback gains found in simulation matched to the driving logs of 2026-12-28 and 2026-12-30.
// The x, v and integral gains hold the place more firmly than before (0.5, 3.4, 0.08). A larger v gain
// or smaller v_cmd gain makes the robot swing back and forth after stopping. A larger
// theta_dot gain makes it shake 2-4 times per second.
//                              theta theta_dot x     v     v_cmd  integral(x)
constexpr lqr_core::Gains GAINS{15.5, 5.8, 1.1, 3.8, -2.1, 0.12};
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

namespace gamepad
{
// PS4 controller, read directly from the Linux joystick device.
constexpr double DRIVE_SPEED = 0.60;     // m/s with the stick fully pushed
constexpr double DRIVE_ACCEL = 0.50;     // m/s^2, how gently it speeds up
constexpr double STOP_ACCEL = 0.60;      // m/s^2, how gently it stops
constexpr double DRIVE_LEAD = 0.11;      // m, while driving the target stays this close to the robot
constexpr double DRIVE_SMOOTH_S = 0.15;  // s, softens the start and the end of speeding up
constexpr double TURN_SPEED = 1.3;       // rad/s with the right stick fully pushed
constexpr double TURN_ACCEL = 3.0;       // rad/s^2
constexpr double TURN_WHILE_DRIVING = 0.4;  // part of TURN_SPEED left at full driving speed
constexpr double DRIVE_WHILE_TURNING = 0.80;  // part of DRIVE_SPEED left at full turning
constexpr double TURN_KI = 2.0;          // 1/s, makes the gyro reach the wanted turning speed
constexpr double TURN_EXTRA_MAX = 1.7;   // rad/s, most that TURN_KI may add
// Direction hold: without the turn stick the robot turns back when it was twisted. It is slow on
// purpose, and small errors are left alone, so the wheels stay calm.
constexpr bool HOLD_DIRECTION = true;
constexpr double HOLD_START = 0.07;      // rad (4 deg), starts to turn back
constexpr double HOLD_DONE = 0.02;       // rad (1 deg), good enough
constexpr double HOLD_GIVE_UP = 0.8;     // rad (45 deg), twisted this far: keep the new direction
constexpr double HOLD_KP = 1.5;          // rad/s per rad
constexpr double HOLD_SPEED = 0.5;       // rad/s, fastest turning back
constexpr double TURN_SIGN = -1.0;       // stick right turns clockwise; Triangle swaps it
constexpr double FRONT_DEG = 0.0;        // direction of "forward"; find it with the D-pad
constexpr double FRONT_STEP_DEG = 15.0;
constexpr double DEADZONE = 0.15;
constexpr double SIGNAL_TIMEOUT_S = 0.3;  // no motion-sensor data for this long: signal lost
constexpr double SILENCE_TIMEOUT_S = 2.0;  // used only if the motion sensor cannot be read

constexpr double TOGGLE_PAUSE_S = 0.5;  // a second press of Options sooner than this is ignored

constexpr int AXIS_LEFT_X = 0;
constexpr int AXIS_LEFT_Y = 1;
constexpr int AXIS_RIGHT_X = 3;
constexpr int AXIS_DPAD_X = 6;
constexpr int BUTTON_CIRCLE = 1;
constexpr int BUTTON_TRIANGLE = 2;
constexpr int BUTTON_OPTIONS = 9;

// Opens the PS4 controller if it is connected. Returns -1 if not.
inline int open_joystick(std::string & name)
{
  for (int i = 0; i < 4; ++i) {
    const std::string path = "/dev/input/js" + std::to_string(i);
    const int fd = ::open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0) {
      continue;
    }
    char text[128] = {};
    if (::ioctl(fd, JSIOCGNAME(sizeof(text) - 1), text) >= 0) {
      const std::string label(text);
      if (label.find("Controller") == std::string::npos ||
        label.find("Motion") != std::string::npos || label.find("Touchpad") != std::string::npos)
      {
        ::close(fd);
        continue;
      }
    }
    name = "js" + std::to_string(i);
    return fd;
  }
  return -1;
}

// The motion sensors send data all the time, so silence there means the connection is lost.
inline int open_motion_sensor(const std::string & js_name)
{
  namespace fs = std::filesystem;
  std::error_code error;
  const fs::path inputs = fs::path("/sys/class/input") / js_name / "device" / "device" / "input";
  for (fs::directory_iterator it(inputs, error), end; !error && it != end; it.increment(error)) {
    std::ifstream file(it->path() / "name");
    std::string label;
    std::getline(file, label);
    if (label.find("Motion Sensors") == std::string::npos) {
      continue;
    }
    std::error_code sub_error;
    for (fs::directory_iterator sub(it->path(), sub_error); !sub_error && sub != end;
      sub.increment(sub_error))
    {
      const std::string node = sub->path().filename().string();
      if (node.rfind("event", 0) == 0) {
        return ::open(("/dev/input/" + node).c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
      }
    }
  }
  return -1;
}
}  // namespace gamepad

namespace ros_drive
{
// /cmd_vel and /odom use the ROS directions: x forward, y left, positive turning is
// counterclockwise. "Forward" is the same direction as on the gamepad.
constexpr double CMD_VEL_TIMEOUT_S = 0.5;  // no /cmd_vel for this long: stop and balance in place
constexpr int ODOM_EVERY = 5;              // control loops per /odom message (50 per second)
}  // namespace ros_drive

class BallbotCombinedNode : public rclcpp::Node
{
public:
  BallbotCombinedNode()
  : Node("ballbot_combined_node"),
    imu_i2c_("/dev/i2c-1", imu_filter::I2C_ADDRESS),
    imu_last_time_(std::chrono::steady_clock::now()),
    wheel_last_time_(std::chrono::steady_clock::now()),
    lqr_last_time_(std::chrono::steady_clock::now())
  {
    // Print only errors in the terminal. Everything else is in the CSV log.
    get_logger().set_level(rclcpp::Logger::Level::Error);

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

    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "cmd_vel", 10, [this](const geometry_msgs::msg::Twist & msg) {cmd_vel_callback(msg);});
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    if (declare_parameter<bool>("publish_tf", true)) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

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


    log_thread_ = std::thread(&BallbotCombinedNode::log_loop, this);
    imu_thread_ = std::thread(&BallbotCombinedNode::imu_loop, this);
    RCLCPP_INFO(get_logger(), "VERSION: PS4 driving 16");
    keyboard_thread_ = std::thread(&BallbotCombinedNode::keyboard_loop, this);
    gamepad_thread_ = std::thread(&BallbotCombinedNode::gamepad_loop, this);

    RCLCPP_INFO(get_logger(), "Combined ballbot node started");
    RCLCPP_INFO(
      get_logger(),
      "publish_compat_topics=%s",
      publish_compat_topics_ ? "true" : "false");
    RCLCPP_INFO(
      get_logger(),
      "MOTORS OFF. Hold the robot upright on the ball and press Options or SPACE to start.");
    RCLCPP_INFO(get_logger(), "Keys: SPACE -> start, q/a -> all gains +/-10%%, x -> exit");
    RCLCPP_INFO(get_logger(), "PS4: Options -> start/stop, left stick -> drive, right stick -> turn, Circle -> motors off");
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
    if (gamepad_thread_.joinable()) {
      gamepad_thread_.join();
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

    // After the motors are off, wait until the whole log is written.
    log_stop_.store(true);
    if (log_thread_.joinable()) {
      log_thread_.join();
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

    // The robot's own acceleration from the wheels, turned into the IMU directions.
    double vx = 0.0;
    double vy = 0.0;
    {
      std::lock_guard<std::mutex> guard(wheel_lock_);
      vx = lqr_vel_x_meas_;
      vy = lqr_vel_y_meas_;
    }
    double accel_pitch = 0.0;
    double accel_roll = 0.0;
    if (motors_on_.load()) {
      const double accel_x = (vx - imu_last_vx_) / dt + gz * vy;
      const double accel_y = (vy - imu_last_vy_) / dt - gz * vx;
      const double yaw = imu_filter::IMU_YAW_DEG * M_PI / 180.0;
      accel_pitch = std::cos(yaw) * accel_x + std::sin(yaw) * accel_y;
      accel_roll = -std::sin(yaw) * accel_x + std::cos(yaw) * accel_y;
    }
    imu_last_vx_ = vx;
    imu_last_vy_ = vy;

    const auto state = imu_filter_.step(
      ax, ay, az, gx, gy, gz, dt,
      motors_on_.load() ? imu_filter::ACC_TAU_BALANCING_S : imu_filter::ACC_TAU_IDLE_S,
      accel_pitch, accel_roll);

    auto & data = imu_msg_.data;
    data[0] = state[0];
    data[1] = state[1];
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

    // The time between a step forward and a step back is not a speed. A flickering signal does
    // this very fast and would look like a very fast wheel.
    if (step != encoder_last_step_[motor_idx]) {
      encoder_last_step_[motor_idx] = step;
      encoder_period_hist_[motor_idx].clear();
      encoder_period_ema_init_[motor_idx] = false;
      return;
    }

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

    // Throw away false speeds: the counted ticks show how fast the wheels can really be.
    encoder_check_.push_back({now, ticks});
    while (encoder_check_.size() > 2 &&
      std::chrono::duration<double>(now - encoder_check_[1].first).count() >=
      encoder_odom::SPEED_CHECK_S)
    {
      encoder_check_.pop_front();
    }
    const double check_s =
      std::chrono::duration<double>(now - encoder_check_.front().first).count();
    if (check_s >= 0.5 * encoder_odom::SPEED_CHECK_S) {
      for (size_t i = 0; i < 3; ++i) {
        const double counted = (ticks[i] - encoder_check_.front().second[i]) /
          encoder_ticks_per_rev_ * encoder_odom::TWO_PI / check_s;
        omega[i] = std::clamp(
          omega[i], counted - encoder_odom::SPEED_CHECK_MAX, counted + encoder_odom::SPEED_CHECK_MAX);
      }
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

  // dt is the time since the last update; without it the wheels get no speed-up push.
  void wheel_ref_update(
    const std::array<double, wheel_velocity::WHEEL_COUNT> & refs, double dt = 0.0)
  {
    constexpr double RATE_MAX = lqr_core::ACCEL_MAX / lqr_control::r_k;
    std::lock_guard<std::mutex> guard(wheel_lock_);
    for (size_t i = 0; i < refs.size(); ++i) {
      wheel_ref_rate_[i] = dt > 0.0 ?
        std::clamp((refs[i] - wheel_ref_vel_[i]) / dt, -RATE_MAX, RATE_MAX) : 0.0;
    }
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

      // steady_clock: the normal clock jumps when the Raspberry Pi gets the time over wifi.
      const auto now = std::chrono::steady_clock::now();
      double dt = std::chrono::duration<double>(now - wheel_last_time_).count();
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
        const double u = wheel_ctrl_[i].step(wheel_ref_vel_[i], wheel_ref_rate_[i], meas, dt);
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

  void cmd_vel_callback(const geometry_msgs::msg::Twist & msg)
  {
    double forward = msg.linear.x;
    double left = msg.linear.y;
    double turn = msg.angular.z;
    if (!std::isfinite(forward) || !std::isfinite(left) || !std::isfinite(turn)) {
      return;
    }
    const double speed = std::hypot(forward, left);
    if (speed > gamepad::DRIVE_SPEED) {
      forward *= gamepad::DRIVE_SPEED / speed;
      left *= gamepad::DRIVE_SPEED / speed;
    }
    turn = std::clamp(turn, -gamepad::TURN_SPEED, gamepad::TURN_SPEED);
    std::lock_guard<std::mutex> guard(cmd_vel_lock_);
    cmd_vel_ = {{forward, left, turn}};
    cmd_vel_time_ = std::chrono::steady_clock::now();
  }

  // Wanted speed in the wheel directions {x, y, turn}. The gamepad wins while a stick is pushed.
  std::array<double, 3> wanted_speed()
  {
    const std::array<double, 3> pad{{drive_x_.load(), drive_y_.load(), turn_.load()}};
    if (std::hypot(pad[0], pad[1]) > 0.005 || std::abs(pad[2]) > 0.01) {
      return pad;
    }
    std::lock_guard<std::mutex> guard(cmd_vel_lock_);
    const double age = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - cmd_vel_time_).count();
    if (age > ros_drive::CMD_VEL_TIMEOUT_S) {
      return {{0.0, 0.0, 0.0}};
    }
    // y of the wheel directions points to the right of x, ROS y points to the left.
    const double angle = front_deg_.load() * M_PI / 180.0;
    const double forward = cmd_vel_[0];
    const double right = -cmd_vel_[1];
    return {{forward * std::cos(angle) - right * std::sin(angle),
      forward * std::sin(angle) + right * std::cos(angle), cmd_vel_[2]}};
  }

  // Turning speed that brings the robot back to the direction it had when the turning ended.
  double hold_direction(double yaw_rate)
  {
    if (!holding_) {
      // First let the robot come to rest, then remember this direction.
      if (std::abs(turn_ref_) < 0.02 && std::abs(yaw_rate) < 0.1) {
        holding_ = true;
        turning_back_ = false;
        hold_heading_ = odom_heading_;
      }
      return 0.0;
    }
    const double error = std::remainder(hold_heading_ - odom_heading_, 2.0 * M_PI);
    if (std::abs(error) > gamepad::HOLD_GIVE_UP) {
      holding_ = false;
      return 0.0;
    }
    turning_back_ = std::abs(error) > (turning_back_ ? gamepad::HOLD_DONE : gamepad::HOLD_START);
    if (!turning_back_) {
      return 0.0;
    }
    return std::clamp(gamepad::HOLD_KP * error, -gamepad::HOLD_SPEED, gamepad::HOLD_SPEED);
  }

  // Place and heading since the program started, from the wheels and the gyro. They stand still
  // while the motors are off, because the wheels may turn in the air then.
  void update_odometry(
    const rclcpp::Time & stamp, double x, double y, double vx, double vy, double yaw_rate, double dt)
  {
    const double dx = x - odom_last_x_;
    const double dy = y - odom_last_y_;
    odom_last_x_ = x;
    odom_last_y_ = y;
    const bool on = motors_on_.load();
    if (on) {
      const double middle = odom_heading_ + 0.5 * yaw_rate * dt;
      odom_x_ += std::cos(middle) * dx + std::sin(middle) * dy;
      odom_y_ += std::sin(middle) * dx - std::cos(middle) * dy;
      odom_heading_ = std::remainder(odom_heading_ + yaw_rate * dt, 2.0 * M_PI);
    }
    if (++odom_counter_ < ros_drive::ODOM_EVERY) {
      return;
    }
    odom_counter_ = 0;

    const double front = front_deg_.load() * M_PI / 180.0;
    const double heading = odom_heading_ - front;
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.pose.pose.position.x = odom_x_;
    odom.pose.pose.position.y = odom_y_;
    odom.pose.pose.orientation.z = std::sin(0.5 * heading);
    odom.pose.pose.orientation.w = std::cos(0.5 * heading);
    if (on) {
      odom.twist.twist.linear.x = std::cos(front) * vx + std::sin(front) * vy;
      odom.twist.twist.linear.y = std::sin(front) * vx - std::cos(front) * vy;
      odom.twist.twist.angular.z = yaw_rate;
    }
    // Rough accuracy; the large values are for directions that are not measured.
    const std::array<double, 6> pose_variance{{0.01, 0.01, 1e6, 1e6, 1e6, 0.03}};
    const std::array<double, 6> twist_variance{{0.0025, 0.0025, 1e6, 1e6, 1e6, 0.0025}};
    for (size_t i = 0; i < 6; ++i) {
      odom.pose.covariance[7 * i] = pose_variance[i];
      odom.twist.covariance[7 * i] = twist_variance[i];
    }
    odom_pub_->publish(odom);

    if (tf_broadcaster_) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header = odom.header;
      transform.child_frame_id = odom.child_frame_id;
      transform.transform.translation.x = odom_x_;
      transform.transform.translation.y = odom_y_;
      transform.transform.rotation = odom.pose.pose.orientation;
      tf_broadcaster_->sendTransform(transform);
    }
  }

  // Left stick: drive. Right stick: turn. Options: start/stop. Circle: motors off.
  // Triangle: swap the turning direction.
  // D-pad left/right: turn the direction that counts as "forward".
  void gamepad_loop()
  {
    using Clock = std::chrono::steady_clock;
    const auto seconds_since = [](Clock::time_point t) {
        return std::chrono::duration<double>(Clock::now() - t).count();
      };
    const auto stop_driving = [this]() {
        drive_x_.store(0.0);
        drive_y_.store(0.0);
        turn_.store(0.0);
      };
    auto last_toggle = Clock::now() - std::chrono::seconds(10);
    double turn_sign = gamepad::TURN_SIGN;

    while (!keyboard_stop_.load() && rclcpp::ok()) {
      std::string name;
      const int fd = gamepad::open_joystick(name);
      if (fd < 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        continue;
      }
      const int motion_fd = gamepad::open_motion_sensor(name);
      RCLCPP_INFO(
        get_logger(), "GAMEPAD connected (%s). Left stick: drive, right stick: turn.", name.c_str());
      if (motion_fd < 0) {
        RCLCPP_WARN(
          get_logger(), "Gamepad signal check is limited: a lost signal is noticed after %.0f s.",
          gamepad::SILENCE_TIMEOUT_S);
      }

      std::array<double, 8> axes{};
      bool stick_ready = false;  // both sticks must be in the middle once before they work
      auto last_event = Clock::now();
      auto last_motion = Clock::now();
      bool connected = true;
      bool signal_ok = true;
      gamepad_connected_.store(true);

      while (connected && !keyboard_stop_.load() && rclcpp::ok()) {
        std::array<pollfd, 2> fds{{{fd, POLLIN, 0}, {motion_fd, POLLIN, 0}}};
        ::poll(fds.data(), motion_fd >= 0 ? 2 : 1, 50);

        if (motion_fd >= 0) {
          std::array<char, 1536> dump{};
          while (::read(motion_fd, dump.data(), dump.size()) > 0) {
            last_motion = Clock::now();
          }
        }

        js_event event{};
        while (true) {
          const ssize_t size = ::read(fd, &event, sizeof(event));
          if (size != static_cast<ssize_t>(sizeof(event))) {
            connected = size < 0 && (errno == EAGAIN || errno == EINTR);
            break;
          }
          last_event = Clock::now();
          const bool initial = (event.type & JS_EVENT_INIT) != 0;
          const int type = event.type & ~JS_EVENT_INIT;
          if (type == JS_EVENT_AXIS && event.number < axes.size()) {
            axes[event.number] = event.value / 32767.0;
            if (event.number == gamepad::AXIS_DPAD_X && !initial && event.value != 0) {
              const double step =
                event.value > 0 ? gamepad::FRONT_STEP_DEG : -gamepad::FRONT_STEP_DEG;
              const double front_deg = std::remainder(front_deg_.load() + step, 360.0);
              front_deg_.store(front_deg);
              RCLCPP_INFO(get_logger(), "GAMEPAD forward direction: %.0f degrees", front_deg);
            }
          } else if (type == JS_EVENT_BUTTON && !initial && event.value != 0) {
            if (event.number == gamepad::BUTTON_CIRCLE) {
              gamepad_stop_request_.store(true);
            } else if (event.number == gamepad::BUTTON_OPTIONS) {
              if (seconds_since(last_toggle) > gamepad::TOGGLE_PAUSE_S) {
                last_toggle = Clock::now();
                toggle_request_.store(true);
              }
            } else if (event.number == gamepad::BUTTON_TRIANGLE) {
              turn_sign = -turn_sign;
              RCLCPP_INFO(get_logger(), "GAMEPAD turning direction: %.0f", turn_sign);
            }
          }
        }

        const bool ok = motion_fd >= 0 ?
          seconds_since(last_motion) < gamepad::SIGNAL_TIMEOUT_S :
          seconds_since(last_event) < gamepad::SILENCE_TIMEOUT_S;
        if (!ok && signal_ok && motion_fd >= 0) {
          RCLCPP_WARN(get_logger(), "GAMEPAD signal lost: stopping and balancing in place");
          stick_ready = false;
        }
        signal_ok = ok;

        double right = axes[gamepad::AXIS_LEFT_X];
        double forward = -axes[gamepad::AXIS_LEFT_Y];
        const double push = std::hypot(right, forward);
        const double turn = axes[gamepad::AXIS_RIGHT_X];
        if (push < gamepad::DEADZONE && std::abs(turn) < gamepad::DEADZONE) {
          stick_ready = true;
        }
        if (!connected || !ok || !stick_ready) {
          stop_driving();
          continue;
        }
        // 0 inside the dead zone, 1 when fully pushed
        const auto strength = [](double amount) {
            return std::max(0.0, std::min(amount, 1.0) - gamepad::DEADZONE) /
                   (1.0 - gamepad::DEADZONE);
          };
        turn_.store(
          std::copysign(gamepad::TURN_SPEED * strength(std::abs(turn)), turn) * turn_sign);
        const double speed = gamepad::DRIVE_SPEED * strength(push) / std::max(push, 1e-6);
        forward *= speed;
        right *= speed;
        const double angle = front_deg_.load() * M_PI / 180.0;
        drive_x_.store(forward * std::cos(angle) - right * std::sin(angle));
        drive_y_.store(forward * std::sin(angle) + right * std::cos(angle));
      }

      stop_driving();
      gamepad_connected_.store(false);
      ::close(fd);
      if (motion_fd >= 0) {
        ::close(motion_fd);
      }
      if (!keyboard_stop_.load() && rclcpp::ok()) {
        RCLCPP_WARN(get_logger(), "GAMEPAD disconnected: balancing in place");
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
      }
    }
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
            start_request_.store(true);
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

  // Deletes the oldest logs, so that KEEP_LOGS are left together with the new one. Only files
  // named like LQR_run_20261228_194810.csv are touched.
  void delete_old_logs(const std::string & folder)
  {
    namespace fs = std::filesystem;
    std::vector<std::pair<fs::file_time_type, fs::path>> logs;
    std::error_code error;
    for (fs::directory_iterator it(folder, error), end; !error && it != end; it.increment(error)) {
      const std::string name = it->path().filename().string();
      const bool is_log = name.size() >= 27 && name.compare(0, 8, "LQR_run_") == 0 &&
        name.compare(name.size() - 4, 4, ".csv") == 0 &&
        name.find_first_not_of("0123456789_", 8) == name.size() - 4;
      std::error_code file_error;
      if (!is_log || !fs::is_regular_file(it->symlink_status(file_error))) {
        continue;
      }
      // A file with only the header line has no ride in it, so it counts as the oldest.
      const bool empty = fs::file_size(it->path(), file_error) < 1000;
      const auto time = fs::last_write_time(it->path(), file_error);
      if (!file_error) {
        logs.emplace_back(empty ? fs::file_time_type::min() : time, it->path());
      }
    }
    std::sort(logs.rbegin(), logs.rend());
    for (size_t i = KEEP_LOGS - 1; i < logs.size(); ++i) {
      std::error_code file_error;
      if (fs::remove(logs[i].second, file_error)) {
        RCLCPP_INFO(get_logger(), "Old log deleted: %s", logs[i].second.c_str());
      }
    }
  }

  // A new file for every start of the program, so a run is never overwritten. It is made when the
  // motors start for the first time, so switching the robot on without a ride leaves no file.
  void open_log()
  {
    const char * home = std::getenv("HOME");
    const std::string folder = home != nullptr ? home : "/tmp";
    delete_old_logs(folder);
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
      "d1_m,d2_m,d3_m,imu_age_s,imu_count,acc_pitch_rad,acc_roll_rad,acc_norm,"
      "vref_x_mps,vref_y_mps,gamepad,turn_ref_rad_s,yaw_rate_rad_s,"
      "heading_rad,hold_heading_rad\n";
    csv_.flush();
    RCLCPP_INFO(get_logger(), "LQR LOG: %s", csv_path_.c_str());
  }

  // The SD card can be busy for seconds. The control loop must never wait for it, so it only puts
  // text into memory here, and log_loop() does all the writing and printing.
  void say(bool warning, const char * format, ...) __attribute__((format(printf, 3, 4)))
  {
    char text[320];
    va_list args;
    va_start(args, format);
    std::vsnprintf(text, sizeof(text), format, args);
    va_end(args);
    std::lock_guard<std::mutex> guard(log_lock_);
    if (log_messages_.size() < 1000) {
      log_messages_.emplace_back(warning, text);
    }
  }

  void log_loop()
  {
    auto last_flush = std::chrono::steady_clock::now();
    bool last_round = false;
    while (!last_round) {
      last_round = log_stop_.load();
      std::string rows;
      std::vector<std::pair<bool, std::string>> messages;
      {
        std::lock_guard<std::mutex> guard(log_lock_);
        rows.swap(log_rows_);
        messages.swap(log_messages_);
      }
      for (const auto & message : messages) {
        if (message.first) {
          RCLCPP_WARN(get_logger(), "%s", message.second.c_str());
        } else {
          RCLCPP_INFO(get_logger(), "%s", message.second.c_str());
        }
      }
      if (!rows.empty() && !log_opened_) {
        log_opened_ = true;
        open_log();
      }
      if (csv_.is_open()) {
        csv_.write(rows.data(), static_cast<std::streamsize>(rows.size()));
        const auto now = std::chrono::steady_clock::now();
        if (last_round || now - last_flush > std::chrono::seconds(1)) {
          last_flush = now;
          csv_.flush();
        }
      }
      if (!last_round) {
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
    }
  }

  void motors_off(const char * reason)
  {
    motors_on_.store(false);
    wheel_ref_update({{0.0, 0.0, 0.0}});
    say(true, "MOTORS OFF: %s. Press Options or SPACE to start again.", reason);
  }

  void lqr_control_loop()
  {
    const auto now = get_clock()->now();
    const auto steady_now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(steady_now - lqr_last_time_).count();
    lqr_last_time_ = steady_now;
    if (dt <= 0.0) {
      return;
    }
    dt = std::min(dt, 0.02);

    double roll = 0.0;
    double pitch = 0.0;
    double roll_rate = 0.0;
    double pitch_rate = 0.0;
    double yaw_rate = 0.0;
    double imu_age = 0.0;
    uint64_t imu_count = 0;
    std::array<double, 3> acc{};
    {
      std::lock_guard<std::mutex> guard(imu_state_lock_);
      roll = imu_state_[0];
      pitch = imu_state_[1];
      roll_rate = imu_state_[2];
      pitch_rate = imu_state_[3];
      yaw_rate = imu_state_[4];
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

    // Options starts and stops, SPACE only starts. Circle, x and Ctrl+C stop.
    const bool toggle_request = toggle_request_.exchange(false);
    const bool start_request = start_request_.exchange(false) || toggle_request;
    if (gamepad_stop_request_.exchange(false) || (toggle_request && motors_on_.load())) {
      if (motors_on_.load()) {
        motors_off("stopped from gamepad");
      }
    } else if (start_request && !motors_on_.load()) {
      if (!imu_ok || tilt > lqr_control::MAX_START_TILT) {
        say(true, "Not started: hold it more upright (pitch=%.3f roll=%.3f)", pitch, roll);
      } else {
        axis_x_.start(x);
        axis_y_.start(y);
        v_ref_x_ = 0.0;
        v_ref_y_ = 0.0;
        a_ref_x_ = 0.0;
        a_ref_y_ = 0.0;
        turn_ref_ = 0.0;
        turn_extra_ = 0.0;
        holding_ = false;
        driving_ = false;
        wheel_ref_update({{0.0, 0.0, 0.0}});
        motors_on_.store(true);
        say(false, "BALANCING: let go gently");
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

      // Bring the driving speed gently to what the gamepad asks for.
      std::array<double, 3> wanted = wanted_speed();
      // Fast driving and fast turning together can tip it over, so it drives slower while turning.
      const double turn_part = std::min(1.0, std::abs(wanted[2]) / gamepad::TURN_SPEED);
      const double drive_scale = 1.0 - (1.0 - gamepad::DRIVE_WHILE_TURNING) * turn_part;
      wanted[0] *= drive_scale;
      wanted[1] *= drive_scale;
      double ax = (wanted[0] - v_ref_x_) / (4.0 * gamepad::DRIVE_SMOOTH_S);
      double ay = (wanted[1] - v_ref_y_) / (4.0 * gamepad::DRIVE_SMOOTH_S);
      const bool want_to_drive = std::hypot(wanted[0], wanted[1]) > 0.005;
      const double max_accel = want_to_drive ? gamepad::DRIVE_ACCEL : gamepad::STOP_ACCEL;
      const double limit = std::min(1.0, max_accel / std::max(std::hypot(ax, ay), 1e-6));
      ax *= limit;
      ay *= limit;
      a_ref_x_ += (ax - a_ref_x_) * dt / gamepad::DRIVE_SMOOTH_S;
      a_ref_y_ += (ay - a_ref_y_) * dt / gamepad::DRIVE_SMOOTH_S;
      v_ref_x_ += a_ref_x_ * dt;
      v_ref_y_ += a_ref_y_ * dt;

      // x and y turn with the robot. The target place and the speed keep their direction on the
      // floor, so turn their numbers back.
      const double turned = yaw_rate * dt;
      const auto keep_direction = [turned](double & a, double & b) {
          const double old_a = a;
          a -= turned * b;
          b += turned * old_a;
        };
      double to_target_x = axis_x_.x_ref - x;
      double to_target_y = axis_y_.x_ref - y;
      keep_direction(to_target_x, to_target_y);

      // While driving and stopping the target stays close, so the robot stops where it is and is
      // not pulled back to an old place. When it stands, this place is held.
      if (want_to_drive) {
        driving_ = true;
        stop_time_ = 0.0;
      } else if (driving_) {
        stop_time_ += dt;
        driving_ = stop_time_ < 0.3 || (stop_time_ < 1.5 && std::hypot(vx, vy) > 0.08);
      }
      const double distance = std::hypot(to_target_x, to_target_y);
      if (driving_ && distance > gamepad::DRIVE_LEAD) {
        to_target_x *= gamepad::DRIVE_LEAD / distance;
        to_target_y *= gamepad::DRIVE_LEAD / distance;
      }
      axis_x_.x_ref = x + to_target_x;
      axis_y_.x_ref = y + to_target_y;
      keep_direction(axis_x_.v_cmd, axis_y_.v_cmd);

      // Driving a curve also needs acceleration to the inside.
      const double a_x = a_ref_x_ + yaw_rate * v_ref_y_;
      const double a_y = a_ref_y_ - yaw_rate * v_ref_x_;

      const double cmd_x = axis_x_.step(k, tilt_x, tilt_rate_x, x, vx, v_ref_x_, a_x, dt);
      const double cmd_y = axis_y_.step(k, tilt_y, tilt_rate_y, y, vy, v_ref_y_, a_y, dt);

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

      // The same extra speed on all wheels turns the robot and does not move it.
      const double turn_change = gamepad::TURN_ACCEL * dt;
      const double drive_part = std::min(1.0, std::hypot(v_ref_x_, v_ref_y_) / gamepad::DRIVE_SPEED);
      double turn_goal = wanted[2] * (1.0 - (1.0 - gamepad::TURN_WHILE_DRIVING) * drive_part);
      if (gamepad::HOLD_DIRECTION && std::abs(wanted[2]) < 0.005) {
        turn_goal = hold_direction(yaw_rate);
      } else {
        holding_ = false;
      }
      turn_ref_ += std::clamp(turn_goal - turn_ref_, -turn_change, turn_change);
      // Part of the turning goes into the ball, so add speed until the gyro shows turn_ref_.
      // Only slowly: feeding the gyro straight into the wheels makes them vibrate.
      if (std::abs(turn_ref_) > 0.01) {
        turn_extra_ = std::clamp(
          turn_extra_ + gamepad::TURN_KI * (turn_ref_ - yaw_rate) * dt,
          -gamepad::TURN_EXTRA_MAX, gamepad::TURN_EXTRA_MAX);
      } else {
        turn_extra_ *= 1.0 - dt / 0.3;
      }
      const double w_turn = (turn_ref_ + turn_extra_) * lqr_control::R_BALL * c / lqr_control::r_k;

      refs = {{-w3 + w_turn, -w2 + w_turn, -w1 + w_turn}};
      wheel_ref_update(refs, dt);
    }

    update_odometry(now, x, y, vx, vy, yaw_rate, dt);

    lqr_msg_.data = {refs[0], refs[1], refs[2]};
    if (publish_compat_topics_ && vel_pub_) {
      vel_pub_->publish(lqr_msg_);
    }

    // With the motors off nothing is logged, except the first seconds after stopping. The program
    // may run all day after an automatic start.
    log_time_left_ = motors_on_.load() ? 2.0 : std::max(0.0, log_time_left_ - dt);
    if (log_time_left_ > 0.0) {
      csv_row_.str("");
      csv_row_ << now.nanoseconds() << ',' << dt << ',' << (motors_on_.load() ? 1 : 0) << ','
           << gain_scale_.load() << ',' << pitch << ',' << roll << ',' << pitch_rate << ','
           << roll_rate << ',' << x << ',' << y << ',' << vx << ',' << vy << ','
           << axis_x_.x_ref << ',' << axis_y_.x_ref << ',' << axis_x_.xi << ',' << axis_y_.xi << ','
           << axis_x_.v_cmd << ',' << axis_y_.v_cmd << ','
           << refs[0] << ',' << refs[1] << ',' << refs[2] << ','
           << measured[0] << ',' << measured[1] << ',' << measured[2] << ','
           << pwm[0] << ',' << pwm[1] << ',' << pwm[2] << ','
           << wheel_distance[0] << ',' << wheel_distance[1] << ',' << wheel_distance[2] << ','
           << imu_age << ',' << imu_count << ',' << acc[0] << ',' << acc[1] << ',' << acc[2] << ','
           << v_ref_x_ << ',' << v_ref_y_ << ',' << (gamepad_connected_.load() ? 1 : 0) << ','
           << turn_ref_ << ',' << yaw_rate << ','
           << odom_heading_ << ',' << (holding_ ? hold_heading_ : odom_heading_) << '\n';
      std::lock_guard<std::mutex> guard(log_lock_);
      if (log_rows_.size() < 20000000) {
        log_rows_ += csv_row_.str();
      }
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
  std::array<int, 3> encoder_last_step_{{0, 0, 0}};
  std::deque<std::pair<std::chrono::steady_clock::time_point, std::array<int64_t, 3>>>
  encoder_check_{};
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
  std::array<double, wheel_velocity::WHEEL_COUNT> wheel_ref_rate_{{0.0, 0.0, 0.0}};
  std::array<double, wheel_velocity::WHEEL_COUNT> wheel_meas_vel_{{0.0, 0.0, 0.0}};
  std::chrono::steady_clock::time_point wheel_last_time_;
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
  std::atomic<bool> start_request_{false};
  std::atomic<bool> toggle_request_{false};
  std::atomic<double> front_deg_{gamepad::FRONT_DEG};
  std::chrono::steady_clock::time_point imu_stamp_{};
  std::ofstream csv_;
  static constexpr size_t KEEP_LOGS = 2;  // the newest ones, with the current one
  std::string csv_path_;
  bool log_opened_{false};
  std::ostringstream csv_row_;
  double log_time_left_{0.0};
  std::mutex log_lock_;
  std::string log_rows_;
  std::vector<std::pair<bool, std::string>> log_messages_;
  std::atomic<bool> log_stop_{false};
  std::thread log_thread_;
  uint64_t imu_count_{0};
  std::array<double, 3> imu_acc_{{0.0, 0.0, 0.0}};
  std::array<double, wheel_velocity::WHEEL_COUNT> wheel_distance_{{0.0, 0.0, 0.0}};
  std::chrono::steady_clock::time_point lqr_last_time_;
  std_msgs::msg::Float64MultiArray lqr_msg_;

  std::atomic<bool> keyboard_stop_{false};
  std::thread keyboard_thread_;
  std::thread gamepad_thread_;
  std::atomic<bool> gamepad_connected_{false};
  std::atomic<bool> gamepad_stop_request_{false};
  std::atomic<double> drive_x_{0.0};
  std::atomic<double> drive_y_{0.0};
  std::atomic<double> turn_{0.0};
  double v_ref_x_{0.0};
  double v_ref_y_{0.0};
  double a_ref_x_{0.0};
  double a_ref_y_{0.0};
  double turn_ref_{0.0};
  double turn_extra_{0.0};
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::mutex cmd_vel_lock_;
  std::array<double, 3> cmd_vel_{{0.0, 0.0, 0.0}};  // forward, left, turn
  std::chrono::steady_clock::time_point cmd_vel_time_{};
  double odom_x_{0.0};
  double odom_y_{0.0};
  double odom_heading_{0.0};
  bool holding_{false};
  bool turning_back_{false};
  double hold_heading_{0.0};
  double odom_last_x_{0.0};
  double odom_last_y_{0.0};
  int odom_counter_{0};
  bool driving_{false};
  double stop_time_{0.0};
  double imu_last_vx_{0.0};  // only used by the IMU loop
  double imu_last_vy_{0.0};
};

int main(int argc, char ** argv)
{
  // Two programs at once would both drive the motors.
  const int lock_file = ::open("/tmp/ballbot_LQR.lock", O_RDWR | O_CREAT | O_CLOEXEC, 0666);
  if (lock_file < 0 || ::flock(lock_file, LOCK_EX | LOCK_NB) != 0) {
    std::fprintf(
      stderr, "The robot program is already running. Stop it first: sudo systemctl stop ballbot\n");
    return 1;
  }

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