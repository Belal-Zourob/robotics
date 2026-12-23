// isfr_bridge — the instructor-owned Webots controller for every TIAGo world
// in this course. It does not implement any robot behaviour itself: it
// enumerates whatever devices the world declares, publishes their readings
// over a ZeroMQ PUB socket, and accepts motor commands over a ZeroMQ REP
// socket. isfr.robot (Python) is the client. See DECISIONS.md for why this
// exists instead of student code importing `controller` directly.
//
// One assumption worth knowing: a device *kind* — the lidar, the RGB
// camera, the depth camera — publishes to one shared topic regardless of
// how many such devices the world declares. TIAGo has exactly one of each,
// so this is currently unobservable; a world with two cameras would need
// per-device topics, which is not implemented.
//
// Student code never edits this file.

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <unordered_map>
#include <unordered_set>

#include <webots/Accelerometer.hpp>
#include <webots/Camera.hpp>
#include <webots/DistanceSensor.hpp>
#include <webots/Gyro.hpp>
#include <webots/InertialUnit.hpp>
#include <webots/Lidar.hpp>
#include <webots/Motor.hpp>
#include <webots/PositionSensor.hpp>
#include <webots/RangeFinder.hpp>
#include <webots/Robot.hpp>

#include "vendor/nlohmann/json.hpp"
#include "vendor/zmq.hpp"

using json = nlohmann::json;
using namespace webots;

namespace {

// This controller carries no robot geometry, no kinematics, and no actuator
// verbs. It sets the velocity or position setpoints it is told to, on the
// motors the world declares, and publishes raw sensor readings. isfr.robot
// (Python) owns differential drive, the gripper, wheel odometry, and the
// simulation-time clock — see DECISIONS.md, "the thin-bridge reversal".

// The client's own REQ timeout (isfr/bus.py, Bus timeout_ms) is deliberately
// shorter than this: if the two were equal a client sitting exactly at its
// limit would time out at the same instant the bridge gives up on it,
// leaving the two sides disagreeing about mode with no error on either.
constexpr int SYNC_TIMEOUT_MS = 2000;
// Cameras and range finders are enabled at this coarser period rather than
// the simulator's own basic time step: grounding a detection does not need
// 30 Hz, and a 640x480 BGRA frame is ~1.2 MB, so encoding one on every tick
// costs real time nothing is asking for.
constexpr int IMAGE_SAMPLING_MS = 100;

// Every device this bridge knows how to talk to, keyed by its Webots device
// name. Populated once at startup by enumerating the world rather than by
// hardcoding a device list, so the bridge adapts to whatever the .wbt
// actually declares.
struct Devices {
  std::unordered_map<std::string, Motor *> motors;
  std::unordered_map<std::string, PositionSensor *> position_sensors;
  std::unordered_map<std::string, DistanceSensor *> distance_sensors;
  std::unordered_map<std::string, Camera *> cameras;
  std::unordered_map<std::string, RangeFinder *> range_finders;
  std::unordered_map<std::string, Lidar *> lidars;
  InertialUnit *imu = nullptr;
  Gyro *gyro = nullptr;
  Accelerometer *accel = nullptr;
};

Devices discover(Robot *robot, int timestep) {
  Devices d;
  for (int i = 0; i < robot->getNumberOfDevices(); ++i) {
    Device *dev = robot->getDeviceByIndex(i);
    const std::string &name = dev->getName();
    if (auto *m = dynamic_cast<Motor *>(dev)) {
      d.motors[name] = m;
    } else if (auto *ps = dynamic_cast<PositionSensor *>(dev)) {
      ps->enable(timestep);
      d.position_sensors[name] = ps;
    } else if (auto *ds = dynamic_cast<DistanceSensor *>(dev)) {
      ds->enable(timestep);
      d.distance_sensors[name] = ds;
    } else if (auto *cam = dynamic_cast<Camera *>(dev)) {
      cam->enable(IMAGE_SAMPLING_MS);
      d.cameras[name] = cam;
    } else if (auto *rf = dynamic_cast<RangeFinder *>(dev)) {
      rf->enable(IMAGE_SAMPLING_MS);
      d.range_finders[name] = rf;
    } else if (auto *lid = dynamic_cast<Lidar *>(dev)) {
      lid->enable(timestep);
      d.lidars[name] = lid;
    } else if (auto *imu = dynamic_cast<InertialUnit *>(dev)) {
      imu->enable(timestep);
      d.imu = imu;
    } else if (auto *gyro = dynamic_cast<Gyro *>(dev)) {
      gyro->enable(timestep);
      d.gyro = gyro;
    } else if (auto *accel = dynamic_cast<Accelerometer *>(dev)) {
      accel->enable(timestep);
      d.accel = accel;
    }
    // Devices of a kind this bridge does not (yet) speak to — LEDs, a
    // Speaker, a Keyboard — are simply left out of every map above; they do
    // not need to be recognised for the bridge to work.
  }
  return d;
}

json describe(const Devices &d, int basic_time_step) {
  json devices = json::array();
  for (const auto &[name, m] : d.motors)
    // The limits come straight from the Webots device. isfr.robot clamps
    // targets and rejects the velocity-controlled motors against these —
    // the bridge does not editorialise about commands (see DECISIONS.md).
    // Webots reports min == max == 0 for an unbounded joint; the client
    // applies the same "only clamp when lo < hi" rule the old in-bridge
    // clamp did.
    devices.push_back({{"name", name},
                       {"type", "motor"},
                       {"min_position", m->getMinPosition()},
                       {"max_position", m->getMaxPosition()},
                       {"max_velocity", m->getMaxVelocity()}});
  for (const auto &[name, dev] : d.position_sensors)
    devices.push_back({{"name", name}, {"type", "position_sensor"}});
  for (const auto &[name, dev] : d.distance_sensors)
    devices.push_back({{"name", name}, {"type", "distance_sensor"}});
  for (const auto &[name, dev] : d.cameras)
    devices.push_back({{"name", name}, {"type", "camera"}});
  for (const auto &[name, dev] : d.range_finders)
    devices.push_back({{"name", name}, {"type", "range_finder"}});
  for (const auto &[name, dev] : d.lidars)
    devices.push_back({{"name", name}, {"type", "lidar"}});
  if (d.imu)
    devices.push_back({{"name", d.imu->getName()}, {"type", "inertial_unit"}});
  if (d.gyro)
    devices.push_back({{"name", d.gyro->getName()}, {"type", "gyro"}});
  if (d.accel)
    devices.push_back({{"name", d.accel->getName()}, {"type", "accelerometer"}});
  // The maps above are unordered, so without this the array order varies
  // between runs of the same world. isfr.robot resolves the gripper by first
  // substring match, so a deterministic order also makes that unambiguous
  // and keeps describe() output diffable across runs.
  std::sort(devices.begin(), devices.end(),
            [](const json &a, const json &b) { return a["name"] < b["name"]; });
  return {{"ok", true}, {"devices", devices}, {"basic_time_step", basic_time_step}};
}

// Set position or velocity setpoints on named motors. With velocity=true the
// command object is "velocities" and a motor is first switched into velocity
// mode (position target INFINITY) and remembered in `velocity_mode` so
// publish_sensors knows its getVelocity() is a live command rather than a
// constant max-velocity setpoint; with velocity=false it is "positions". No
// kinematics, no clamping, no name-based policy: isfr.robot turns (linear,
// angular) and the gripper verbs into per-motor commands and decides what may
// be commanded — see DECISIONS.md, "the thin-bridge reversal". Webots itself
// still clamps a setpoint to the device's own limits.
json handle_joints(const json &cmd, Devices &d, bool velocity,
                    std::unordered_set<std::string> &velocity_mode) {
  const char *field = velocity ? "velocities" : "positions";
  if (!cmd.contains(field) || !cmd[field].is_object())
    return {{"ok", false}, {"error", std::string("missing '") + field + "' object"}};
  json results = json::object();
  for (const auto &[name, value] : cmd[field].items()) {
    auto it = d.motors.find(name);
    if (it == d.motors.end()) {
      results[name] = "error: unknown motor";
      continue;
    }
    double target = value.get<double>();
    if (!std::isfinite(target)) {
      results[name] = "error: target must be finite";
      continue;
    }
    if (velocity) {
      if (!velocity_mode.count(name)) {
        it->second->setPosition(INFINITY);
        velocity_mode.insert(name);
      }
      it->second->setVelocity(target);
    } else {
      it->second->setPosition(target);
      velocity_mode.erase(name);
    }
    results[name] = "ok";
  }
  return {{"ok", true}, {"results", results}};
}

json handle_command(const json &cmd, Devices &d, std::unordered_set<std::string> &velocity_mode,
                     int basic_time_step, bool &sync_mode) {
  std::string op = cmd.value("op", "");
  if (op == "describe")
    return describe(d, basic_time_step);
  if (op == "joints/position")
    return handle_joints(cmd, d, false, velocity_mode);
  if (op == "joints/velocity")
    return handle_joints(cmd, d, true, velocity_mode);
  if (op == "mode") {
    sync_mode = cmd.value("sync", sync_mode);
    return {{"ok", true}, {"sync", sync_mode}};
  }
  if (op == "step")
    // "sync" here reports whether the bridge is still honouring step() as a
    // barrier when this reply is sent — see ServeResult::is_step and its use
    // in main(), which is what actually makes step() a barrier at all.
    return {{"ok", true}, {"sync", sync_mode}};
  return {{"ok", false}, {"error", "unknown op: " + op}};
}

// One parsed-and-dispatched command, with the reply not yet sent — the
// caller decides when. This is what lets main() delay the reply to a
// "step" command until after the simulator has actually advanced, instead
// of acknowledging before the work is done.
struct ServeResult {
  bool received = false;
  bool is_step = false;
  json reply;
};

ServeResult serve_one(zmq::socket_t &rep, Devices &d, std::unordered_set<std::string> &velocity_mode,
                       int basic_time_step, bool &sync_mode, zmq::recv_flags flags) {
  ServeResult result;
  zmq::message_t msg;
  if (!rep.recv(msg, flags))
    return result;
  result.received = true;

  json cmd;
  try {
    cmd = json::parse(msg.to_string());
  } catch (const json::parse_error &e) {
    // A malformed frame is not an unknown op — reporting it as one hides a
    // real client bug (e.g. Python's json emitting bare NaN, which nlohmann
    // rejects) behind a misleading message.
    result.reply = {{"ok", false}, {"error", std::string("malformed JSON: ") + e.what()}};
    return result;
  }

  try {
    if (!cmd.is_object())
      result.reply = {{"ok", false}, {"error", "command must be a JSON object"}};
    else
      result.reply = handle_command(cmd, d, velocity_mode, basic_time_step, sync_mode);
  } catch (const std::exception &e) {
    // A well-formed but wrong-typed field (cmd.value<T>()/value.get<T>()
    // throwing nlohmann::json::type_error) must not be able to take the
    // whole bridge down — this is instructor-owned infrastructure taking
    // arbitrary input from student code.
    result.reply = {{"ok", false}, {"error", std::string("bad command: ") + e.what()}};
  }

  result.is_step = cmd.is_object() && cmd.value("op", "") == "step";
  return result;
}

// Per-tick publisher bookkeeping: a monotonic tick stamped into every
// published header (so a client can wait for a specific one — see the "step"
// reply in main and isfr.robot's sync-mode reads), and the last time image
// devices were published, for the free-running throttle below.
struct PublishState {
  unsigned long long tick = 0;
  double last_image_time = -1.0;
};

// One frame per message: the topic, NUL, the JSON header, and for images a
// second NUL and the raw data. Single-frame so each subscriber can set
// ZMQ_CONFLATE, which keeps only the newest message but mangles multipart ones
// (see DECISIONS.md). Neither the topic nor dump()'s output ever contains a
// NUL byte, so the first two split the frame unambiguously.
void publish(zmq::socket_t &pub, const std::string &topic, const json &header, const void *data = nullptr,
             size_t len = 0) {
  std::string frame = topic;
  frame += '\0';
  frame += header.dump();
  if (data) {
    frame += '\0';
    frame.append(static_cast<const char *>(data), len);
  }
  pub.send(zmq::buffer(frame), zmq::send_flags::none);
}

void publish_sensors(zmq::socket_t &pub, Robot *robot, const Devices &d, PublishState &state,
                      const std::unordered_set<std::string> &velocity_mode) {
  double time = robot->getTime();

  json positions = json::object();
  for (const auto &[name, ps] : d.position_sensors)
    positions[name] = ps->getValue();
  // Only the motors this bridge has put into velocity mode: for a
  // position-controlled joint Motor::getVelocity() is the constant
  // max-velocity setpoint, not a command. Those joints' targets are
  // observable through `positions` above. Empty until the first
  // joints/velocity command.
  json commanded_velocity = json::object();
  for (const auto &name : velocity_mode) {
    auto it = d.motors.find(name);
    if (it != d.motors.end())
      commanded_velocity[name] = it->second->getVelocity();
  }
  publish(pub, "sensor/joints",
          {{"time", time}, {"tick", state.tick}, {"positions", positions}, {"commanded_velocity", commanded_velocity}});

  // sensor/imu is the raw inertial reading. isfr.WheelOdometry (Python) does
  // the pose integration now, off the encoder angles in sensor/joints and
  // this yaw. Published only when the world has an inertial device; the
  // client checks describe() before subscribing, so a world without one
  // costs nothing. roll/pitch/yaw are present only with an inertial unit —
  // a client tells a real reading from a missing one via describe(), not a
  // flag here (there is no "has_imu" field: describe() is the one source).
  bool have_imu = d.imu != nullptr;
  if (have_imu || d.gyro || d.accel) {
    json imu = {{"time", time}, {"tick", state.tick}};
    if (have_imu) {
      const double *rpy = d.imu->getRollPitchYaw();
      imu["roll"] = rpy[0];
      imu["pitch"] = rpy[1];
      imu["yaw"] = rpy[2];
    }
    if (d.gyro) {
      const double *g = d.gyro->getValues();
      imu["angular_velocity"] = {g[0], g[1], g[2]};
    }
    if (d.accel) {
      const double *a = d.accel->getValues();
      imu["linear_acceleration"] = {a[0], a[1], a[2]};
    }
    publish(pub, "sensor/imu", imu);
  }

  json sonar = json::object();
  for (const auto &[name, ds] : d.distance_sensors)
    sonar[name] = ds->getValue();
  if (!sonar.empty())
    publish(pub, "sensor/sonar", {{"time", time}, {"tick", state.tick}, {"values", sonar}});

  // Every getImage()/getRangeImage() below returns NULL before that
  // device's first measurement is ready. Skipping the publish rather than
  // building a message from a null pointer avoids undefined behaviour; the
  // client just sees an ordinary "nothing published yet" timeout on its
  // first read of that topic, not a crash.
  for (const auto &[name, lid] : d.lidars) {
    int resolution = lid->getHorizontalResolution();
    const float *ranges = lid->getLayerRangeImage(0);
    if (!ranges)
      continue;
    double fov = lid->getFov();
    // Webots orders the range image left to right (index 0 on the robot's
    // left), the opposite of angle_min = -fov/2 below, so reverse it to
    // match the header: ranges[i] at angle_min + i * angle_increment,
    // counter-clockwise positive (the ROS LaserScan convention).
    std::vector<float> range_image(ranges, ranges + resolution);
    std::reverse(range_image.begin(), range_image.end());
    json header = {{"time", time},
                    {"tick", state.tick},
                    {"name", name},
                    {"ranges", range_image},
                    {"angle_min", -fov / 2.0},
                    {"angle_max", fov / 2.0},
                    {"angle_increment", resolution > 1 ? fov / (resolution - 1) : 0.0},
                    {"range_min", lid->getMinRange()},
                    {"range_max", lid->getMaxRange()}};
    publish(pub, "sensor/scan", header);
  }

  // Image devices are enabled at IMAGE_SAMPLING_MS, but the render period is
  // not the bus period: publish_sensors runs every basic time step, so
  // without a throttle the bridge would re-send the same ~1.2 MB BGRA
  // buffer several times per refresh. Throttle to the sampling period in
  // both modes — the schedule is on sim time, so two identical step
  // sequences still publish the same frames at the same ticks, and the
  // client reads "newest available", which in sync mode is the frame as of
  // the current step.
  bool publish_images =
      state.last_image_time < 0.0 || time - state.last_image_time >= IMAGE_SAMPLING_MS / 1000.0;
  if (publish_images) {
    state.last_image_time = time;
    for (const auto &[name, cam] : d.cameras) {
      const unsigned char *image = cam->getImage();
      if (!image)
        continue;
      json header = {{"time", time},           {"tick", state.tick},        {"name", name},
                      {"width", cam->getWidth()}, {"height", cam->getHeight()}, {"encoding", "bgra8"}};
      size_t len = static_cast<size_t>(cam->getWidth()) * cam->getHeight() * 4;
      publish(pub, "sensor/camera", header, image, len);
    }

    for (const auto &[name, rf] : d.range_finders) {
      const float *range_image = rf->getRangeImage();
      if (!range_image)
        continue;
      json header = {{"time", time},           {"tick", state.tick},
                      {"name", name},            {"width", rf->getWidth()},
                      {"height", rf->getHeight()}, {"encoding", "float32"},
                      {"min_range", rf->getMinRange()}, {"max_range", rf->getMaxRange()}};
      size_t len = static_cast<size_t>(rf->getWidth()) * rf->getHeight() * sizeof(float);
      publish(pub, "sensor/depth", header, range_image, len);
    }
  }
}

}  // namespace

int main() {
  Robot *robot = new Robot();
  int timestep = static_cast<int>(robot->getBasicTimeStep());

  Devices d = discover(robot, timestep);

  // No motors are touched at startup: a joint the client never commands
  // holds exactly the pose the world declares, and handle_joints switches a
  // motor into velocity mode (position target INFINITY) the first time it
  // is velocity-commanded.

  // Ports default to 5555/5556 (what isfr.robot's Bus defaults to) but can be
  // overridden so Robot(pub_port=..., cmd_port=...) has somewhere real to
  // point — e.g. two worlds side by side, or a test harness.
  const char *pub_env = std::getenv("ISFR_PUB_PORT");
  const char *cmd_env = std::getenv("ISFR_CMD_PORT");
  int pub_port = pub_env && *pub_env ? std::atoi(pub_env) : 5555;
  int cmd_port = cmd_env && *cmd_env ? std::atoi(cmd_env) : 5556;
  std::string pub_addr = "tcp://127.0.0.1:" + std::to_string(pub_port);
  std::string cmd_addr = "tcp://127.0.0.1:" + std::to_string(cmd_port);

  zmq::context_t ctx(1);
  zmq::socket_t pub(ctx, zmq::socket_type::pub);
  // Bounds the publisher's own queue: a 640x480 BGRA frame is ~1.2 MB, and
  // the default HWM of 1000 would let a stalled subscriber grow Webots'
  // resident memory by over a gigabyte. isfr.bus's subscribers conflate, so
  // they never push back and this queue fills only behind a client process
  // that has stopped altogether. When it is full PUB drops the *new* message,
  // not the oldest — which is why the subscribers must conflate rather than
  // queue (DECISIONS.md).
  pub.set(zmq::sockopt::sndhwm, 20);
  zmq::socket_t rep(ctx, zmq::socket_type::rep);
  rep.set(zmq::sockopt::rcvtimeo, SYNC_TIMEOUT_MS);

  try {
    pub.bind(pub_addr);
    rep.bind(cmd_addr);
  } catch (const zmq::error_t &e) {
    std::cerr << "isfr_bridge: cannot bind " << pub_port << "/" << cmd_port << " (" << e.what()
              << ") -- another Webots instance or isfr_bridge is probably already running" << std::endl;
    delete robot;
    return 1;
  }

  std::cerr << "isfr_bridge: PUB " << pub_addr << ", REP " << cmd_addr << " — " << d.motors.size() << " motors, "
            << d.position_sensors.size() << " position sensors, " << d.cameras.size() << " cameras, "
            << d.lidars.size() << " lidars" << std::endl;

  bool sync_mode = false;
  PublishState state;
  // Motors this bridge has switched into velocity mode (position target
  // INFINITY) in response to a joints/velocity command. Transport-local
  // bookkeeping, not knowledge of TIAGo: publish_sensors reports
  // getVelocity() as a live command only for these.
  std::unordered_set<std::string> velocity_mode;

  // Exactly one robot->step()+publish_sensors() call per outer-loop
  // iteration, whichever branch below triggers it — free-running calls it
  // once per iteration unconditionally; sync mode calls it inline, at the
  // point a "step" command is actually served, so that the step's reply
  // (sent after this returns) is only sent once the new sample already
  // exists. That ordering is the whole point of sync mode: without it, a
  // client's read immediately after step() can legitimately race and see
  // the pre-step sample.
  auto advance = [&]() -> bool {
    if (robot->step(timestep) == -1)
      return false;
    ++state.tick;
    // PUB learns that a subscriber has consumed messages only when it
    // processes its command mailbox, which send() does at most every few
    // milliseconds. Stepped faster than that, a subscriber's pipe looks full
    // after SNDHWM messages and PUB drops new ones to a reader that is
    // keeping up. Reading ZMQ_EVENTS processes the mailbox unthrottled.
    (void)pub.get(zmq::sockopt::events);
    publish_sensors(pub, robot, d, state, velocity_mode);
    return true;
  };

  bool running = true;
  while (running) {
    if (sync_mode) {
      bool got_step = false;
      while (!got_step && sync_mode && running) {
        ServeResult result = serve_one(rep, d, velocity_mode, timestep, sync_mode, zmq::recv_flags::none);
        if (!result.received) {
          std::cerr << "isfr_bridge: no step command within " << SYNC_TIMEOUT_MS
                    << "ms, dropping back to free-running" << std::endl;
          sync_mode = false;
          break;
        }
        if (result.is_step) {
          running = advance();
          got_step = true;
          // Report the tick the client is now synchronised to, so its next
          // read can wait for a sample carrying at least this tick rather
          // than race the PUB/REP sockets.
          result.reply["tick"] = state.tick;
        }
        rep.send(zmq::buffer(result.reply.dump()), zmq::send_flags::none);
      }
    } else {
      while (true) {
        ServeResult result = serve_one(rep, d, velocity_mode, timestep, sync_mode, zmq::recv_flags::dontwait);
        if (!result.received)
          break;
        if (result.is_step)
          result.reply["tick"] = state.tick;  // free-running: step() is a no-op, report the current tick
        rep.send(zmq::buffer(result.reply.dump()), zmq::send_flags::none);
      }
      running = advance();
    }
  }

  delete robot;
  return 0;
}
