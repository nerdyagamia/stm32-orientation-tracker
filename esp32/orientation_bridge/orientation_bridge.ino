/*
 * The ESP32 between the STM32 and ROS 2 Jazzy, with micro-ROS.
 *
 *   STM32 PA9 (TX) -> IO16      the angles, 50 times a second, as APP/LINK.h describes them
 *   STM32 PA10 (RX) <- IO17     not used yet
 *   USB                         to the computer, where the micro-ROS agent runs at 115200
 *
 * Topics:
 *   /mpu6050/yaw, /mpu6050/pitch, /mpu6050/roll     std_msgs/Float32, degrees, 10 times a second
 *   /mpu6050/rpy                                    geometry_msgs/Vector3Stamped, x roll, y pitch, z yaw, 50 times a second
 *   /mpu6050/status                                 std_msgs/UInt8, the flags in APP/LINK.h, once a second
 *
 * The USB port belongs to ROS, so nothing may be printed on it. The blue lamp tells instead:
 *   on: angles go to ROS    slow blinking: no agent    quick blinking: nothing comes from the STM32
 *
 * Needs the library micro_ros_arduino for Jazzy (v2.0.8-jazzy).
 */
#include <micro_ros_arduino.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/u_int8.h>
#include <geometry_msgs/msg/vector3_stamped.h>

#define SENSOR "mpu6050"              // the first part of the topics' names

const int LAMP = 2, FROM_STM32 = 16, TO_STM32 = 17;
const size_t FRAME = 16;

struct Angles {
  float roll, pitch, yaw;             // degrees
  uint8_t flags;
  uint32_t came;                      // millis() when it came, 0: never
};
Angles angles = {};

rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rcl_publisher_t rollTopic, pitchTopic, yawTopic, rpyTopic, statusTopic;
geometry_msgs__msg__Vector3Stamped rpy;
char frameName[] = "imu_link";
bool connected = false;
int failed = 0;                       // messages one after another that the agent did not take

// ---- from the STM32
uint16_t crcOf(const uint8_t *bytes, size_t count) {      // CRC-16/CCITT-FALSE
  uint16_t crc = 0xFFFF;
  while (count--) {
    crc ^= *bytes++ << 8;
    for (int i = 0; i < 8; i++) crc = crc & 0x8000 ? crc << 1 ^ 0x1021 : crc << 1;
  }
  return crc;
}

// Takes what has come, up to the next whole and undamaged set of angles. True when there is one.
bool readAngles() {
  static uint8_t frame[FRAME];
  static size_t have = 0;
  while (Serial2.available()) {
    frame[have++] = Serial2.read();
    if (have == 1 && frame[0] != 0xA5) have = 0;
    if (have == 2 && frame[1] != 0x5A) have = frame[1] == 0xA5 ? 1 : 0;
    if (have < FRAME) continue;
    if (crcOf(frame + 2, 12) == (frame[14] | frame[15] << 8)) {
      have = 0;
      angles.flags = frame[3];
      angles.roll = (int16_t)(frame[8] | frame[9] << 8) / 100.0f;
      angles.pitch = (int16_t)(frame[10] | frame[11] << 8) / 100.0f;
      angles.yaw = (int16_t)(frame[12] | frame[13] << 8) / 100.0f;
      angles.came = max(1UL, millis());
      return true;
    } else {                          // the two marks were in the middle of another one: look for the next
      size_t at = 1;
      while (at < FRAME && !(frame[at] == 0xA5 && (at + 1 == FRAME || frame[at + 1] == 0x5A))) at++;
      memmove(frame, frame + at, FRAME - at);
      have = FRAME - at;
    }
  }
  return false;
}

// ---- to ROS
bool addTopic(rcl_publisher_t *topic, const rosidl_message_type_support_t *kind, const char *name) {
  if (rclc_publisher_init_default(topic, &node, kind, name) != RCL_RET_OK) return false;
  // An agent that is gone must not hold up the loop: 20 ms instead of a second
  return rmw_uros_set_publisher_session_timeout(rcl_publisher_get_rmw_handle(topic), 20) == RMW_RET_OK;
}

bool connect() {
  allocator = rcl_get_default_allocator();
  if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) return false;
  if (rclc_node_init_default(&node, "orientation", SENSOR, &support) != RCL_RET_OK) return false;
  const rosidl_message_type_support_t *number = ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32);
  bool good = addTopic(&rollTopic, number, "roll") && addTopic(&pitchTopic, number, "pitch") && addTopic(&yawTopic, number, "yaw")
              && rclc_publisher_init_best_effort(&rpyTopic, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3Stamped), "rpy") == RCL_RET_OK
              && addTopic(&statusTopic, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt8), "status");
  if (good) rmw_uros_sync_session(200);                    // the computer's clock, for the time of each message
  return good;
}

void letGo() {
  // The agent is gone: do not wait for it to agree
  (void)!rmw_uros_set_context_entity_destroy_session_timeout(rcl_context_get_rmw_context(&support.context), 0);
  for (rcl_publisher_t *t : {&rollTopic, &pitchTopic, &yawTopic, &rpyTopic, &statusTopic}) (void)!rcl_publisher_fini(t, &node);
  (void)!rcl_node_fini(&node);
  rclc_support_fini(&support);
}

void send(rcl_publisher_t *topic, const void *message) {
  failed = rcl_publish(topic, message, NULL) == RCL_RET_OK ? 0 : failed + 1;
}

void publishNumber(rcl_publisher_t *topic, float value) {
  std_msgs__msg__Float32 message = {value};
  send(topic, &message);
}

void publish() {
  static uint8_t count = 0;
  int64_t now = rmw_uros_epoch_nanos();
  rpy.header.stamp.sec = now / 1000000000LL;
  rpy.header.stamp.nanosec = now % 1000000000LL;
  rpy.vector.x = angles.roll;
  rpy.vector.y = angles.pitch;
  rpy.vector.z = angles.yaw;
  (void)!rcl_publish(&rpyTopic, &rpy, NULL);            // best effort: the next one comes in 20 ms anyway
  if (count % 5 == 0) {
    publishNumber(&rollTopic, angles.roll);
    publishNumber(&pitchTopic, angles.pitch);
    publishNumber(&yawTopic, angles.yaw);
  }
  if (count == 0) {
    std_msgs__msg__UInt8 message = {angles.flags};
    send(&statusTopic, &message);
  }
  count = (count + 1) % 50;
}

void setup() {
  pinMode(LAMP, OUTPUT);
  Serial2.setRxBufferSize(1024);
  Serial2.begin(115200, SERIAL_8N1, FROM_STM32, TO_STM32);
  set_microros_transports();
  geometry_msgs__msg__Vector3Stamped__init(&rpy);
  rpy.header.frame_id = {frameName, strlen(frameName), sizeof frameName};
}

void loop() {
  static uint32_t asked = 0;
  static uint8_t unheard = 0;
  while (readAngles()) {
    if (connected) publish();         // each of them, also where two came at once
  }
  uint32_t now = millis();
  bool silent = !angles.came || now - angles.came > 500;

  if (!connected && now - asked > 500) {
    asked = now;
    if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) {
      connected = connect();
      if (!connected) letGo();
      unheard = failed = 0;
    }
  } else if (connected && now - asked > 2000) {            // is the agent still there?
    asked = now;
    // Not a ping: an agent that was started again answers that too, but does not know our topics any more.
    // This also keeps our clock the same as the computer's.
    unheard = rmw_uros_sync_session(50) == RMW_RET_OK ? 0 : unheard + 1;
  }
  if (connected && (unheard >= 3 || failed >= 25)) {
    letGo();
    connected = false;
  }
  digitalWrite(LAMP, silent ? now / 100 % 2 : connected ? HIGH : now / 500 % 2);
  delay(1);                           // rest: a set of angles takes longer than this to come in
}
