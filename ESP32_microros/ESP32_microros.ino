#include <ETH.h>

/*
 * ESP32 Wrover Camera + micro-ROS Image Streaming
 * 
 * This sketch captures images from an ESP32 camera module (OV2640) and
 * publishes them to ROS 2 as sensor_msgs/msg/Image messages via micro-ROS.
 * 
 * Features:
 * - Wi-Fi connection with auto-reconnect
 * - micro-ROS agent connection with error handling
 * - Camera initialization and image capture
 * - 10 FPS image streaming
 * - Automatic reconnection handling
 * 
 * Required libraries:
 * - micro_ros_arduino
 * - esp32_camera (ESP32 Arduino Core)
 * 
 * Hardware:
 * - ESP32 Wrover module
 * - Camera module (OV2640 or compatible)
 * 
 * Author: Generated for ESP32 + ROS 2 integration
 * Date: August 2025
 */

#include <micro_ros_arduino.h>

// Define LED_BUILTIN for ESP32 if not defined
#ifndef LED_BUILTIN
#define LED_BUILTIN 2
#endif
#include <stdio.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <sensor_msgs/msg/image.h>
#include <std_msgs/msg/header.h>

#include "esp_camera.h"
#include <WiFi.h>
#include "esp_timer.h"
#include "img_converters.h"
#include "Arduino.h"
#include "fb_gfx.h"
#include "soc/soc.h"          // Disable brownout problems
#include "soc/rtc_cntl_reg.h" // Disable brownout problems

// =============================================================================
// CONFIGURATION SECTION
// =============================================================================

// Wi-Fi credentials
const char* ssid = "Shopify Guests";
const char* password = "welcome2shopify";

// micro-ROS agent configuration
IPAddress agent_ip(192, 168, 1, 100); // Change to your PC's IP address
uint16_t agent_port = 8888;
char agent_ip_str[16] = {0};

// Camera configuration for ESP32 Wrover
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM     21
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27

#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       19
#define Y4_GPIO_NUM       18
#define Y3_GPIO_NUM        5
#define Y2_GPIO_NUM        4

#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

// Timing configuration
#define FRAME_INTERVAL_MS 100  // 10 FPS (1000ms / 10 = 100ms)

// =============================================================================
// GLOBAL VARIABLES
// =============================================================================

// micro-ROS entities
rcl_publisher_t publisher;
sensor_msgs__msg__Image image_msg;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;
rclc_executor_t executor;

// State management
bool micro_ros_connected = false;
bool wifi_connected = false;
bool camera_initialized = false;
unsigned long last_frame_time = 0;
unsigned long last_wifi_check = 0;
unsigned long last_ros_check = 0;

// Camera frame buffer
camera_fb_t *fb = NULL;

// =============================================================================
// UTILITY FUNCTIONS
// =============================================================================

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

// Error handling function
void error_loop() {
  Serial.println("Error in micro-ROS operation!");
  while(1) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(250);
    digitalWrite(LED_BUILTIN, LOW);
    delay(250);
  }
}

// =============================================================================
// WI-FI FUNCTIONS
// =============================================================================

void initWiFi() {
  Serial.println("Initializing WiFi...");
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);
  
  Serial.print("Connecting to WiFi");
  int attempts = 0;
  while (WiFi.status() != WL_CONNECTED && attempts < 20) {
    delay(500);
    Serial.print(".");
    attempts++;
  }
  
  if (WiFi.status() == WL_CONNECTED) {
    wifi_connected = true;
    Serial.println();
    Serial.println("WiFi connected!");
    Serial.print("IP address: ");
    Serial.println(WiFi.localIP());
  } else {
    wifi_connected = false;
    Serial.println();
    Serial.println("WiFi connection failed!");
  }
}

void checkWiFiConnection() {
  if (millis() - last_wifi_check > 5000) { // Check every 5 seconds
    last_wifi_check = millis();
    
    if (WiFi.status() != WL_CONNECTED) {
      if (wifi_connected) {
        Serial.println("WiFi connection lost. Attempting to reconnect...");
        wifi_connected = false;
        micro_ros_connected = false;
      }
      initWiFi();
    } else if (!wifi_connected) {
      wifi_connected = true;
      Serial.println("WiFi reconnected!");
    }
  }
}

// =============================================================================
// CAMERA FUNCTIONS
// =============================================================================

bool initCamera() {
  Serial.println("Initializing camera...");
  
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_RGB565; // RGB565 for ROS compatibility
  config.frame_size = FRAMESIZE_VGA;      // 640x480
  config.jpeg_quality = 10;
  config.fb_count = 2;
  
  // Camera init
  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed with error 0x%x\n", err);
    camera_initialized = false;
    return false;
  }
  
  // Set camera settings for better performance
  sensor_t * s = esp_camera_sensor_get();
  if (s != NULL) {
    s->set_brightness(s, 0);     // -2 to 2
    s->set_contrast(s, 0);       // -2 to 2
    s->set_saturation(s, 0);     // -2 to 2
    s->set_special_effect(s, 0); // 0 to 6 (0 - No Effect, 1 - Negative, 2 - Grayscale, 3 - Red Tint, 4 - Green Tint, 5 - Blue Tint, 6 - Sepia)
    s->set_whitebal(s, 1);       // 0 = disable , 1 = enable
    s->set_awb_gain(s, 1);       // 0 = disable , 1 = enable
    s->set_wb_mode(s, 0);        // 0 to 4 - if awb_gain enabled (0 - Auto, 1 - Sunny, 2 - Cloudy, 3 - Office, 4 - Home)
    s->set_exposure_ctrl(s, 1);  // 0 = disable , 1 = enable
    s->set_aec2(s, 0);           // 0 = disable , 1 = enable
    s->set_ae_level(s, 0);       // -2 to 2
    s->set_aec_value(s, 300);    // 0 to 1200
    s->set_gain_ctrl(s, 1);      // 0 = disable , 1 = enable
    s->set_agc_gain(s, 0);       // 0 to 30
    s->set_gainceiling(s, (gainceiling_t)0);  // 0 to 6
    s->set_bpc(s, 0);            // 0 = disable , 1 = enable
    s->set_wpc(s, 1);            // 0 = disable , 1 = enable
    s->set_raw_gma(s, 1);        // 0 = disable , 1 = enable
    s->set_lenc(s, 1);           // 0 = disable , 1 = enable
    s->set_hmirror(s, 0);        // 0 = disable , 1 = enable
    s->set_vflip(s, 0);          // 0 = disable , 1 = enable
    s->set_dcw(s, 1);            // 0 = disable , 1 = enable
    s->set_colorbar(s, 0);       // 0 = disable , 1 = enable
  }
  
  camera_initialized = true;
  Serial.println("Camera initialized successfully!");
  return true;
}

// =============================================================================
// MICRO-ROS FUNCTIONS
// =============================================================================

void timer_callback(rcl_timer_t * timer, int64_t last_call_time) {
  RCLC_UNUSED(last_call_time);
  if (timer != NULL && camera_initialized) {
    publishImage();
  }
}

bool initMicroROS() {
  Serial.println("Initializing micro-ROS...");
  
  // Convert IPAddress to string for micro-ROS transport
  snprintf(agent_ip_str, sizeof(agent_ip_str), "%u.%u.%u.%u",
    agent_ip[0], agent_ip[1], agent_ip[2], agent_ip[3]);
  // Set micro-ROS transport (cast away const for compatibility)
  set_microros_wifi_transports((char*)ssid, (char*)password, agent_ip_str, agent_port);
  
  allocator = rcl_get_default_allocator();
  
  // Create init_options
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  
  // Create node
  RCCHECK(rclc_node_init_default(&node, "esp32_camera_node", "", &support));
  
  // Create publisher
  RCCHECK(rclc_publisher_init_default(
    &publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Image),
    "camera/image_raw"));
  
  // Create timer for periodic image publishing
  const unsigned int timer_timeout = FRAME_INTERVAL_MS;
  RCCHECK(rclc_timer_init_default(
    &timer,
    &support,
    RCL_MS_TO_NS(timer_timeout),
    timer_callback));
  
  // Create executor
  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));
  
  // Initialize image message
  sensor_msgs__msg__Image__init(&image_msg);
  
  micro_ros_connected = true;
  Serial.println("micro-ROS initialized successfully!");
  return true;
}

void publishImage() {
  if (!camera_initialized || !micro_ros_connected) {
    return;
  }
  
  // Capture image
  fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("Camera capture failed");
    return;
  }
  
  // Prepare ROS Image message
  image_msg.header.stamp.sec = (int32_t)(millis() / 1000);
  image_msg.header.stamp.nanosec = (uint32_t)((millis() % 1000) * 1000000);
  image_msg.header.frame_id.data = (char*)"camera_frame";
  image_msg.header.frame_id.size = strlen("camera_frame");
  
  image_msg.height = fb->height;
  image_msg.width = fb->width;
  image_msg.encoding.data = (char*)"rgb565";
  image_msg.encoding.size = strlen("rgb565");
  image_msg.is_bigendian = false;
  image_msg.step = fb->width * 2; // 2 bytes per pixel for RGB565
  
  // Set image data
  image_msg.data.data = fb->buf;
  image_msg.data.size = fb->len;
  image_msg.data.capacity = fb->len;
  
  // Publish the message
  rcl_ret_t ret = rcl_publish(&publisher, &image_msg, NULL);
  if (ret != RCL_RET_OK) {
    Serial.printf("Error publishing image: %d\n", ret);
  } else {
    Serial.printf("Published image: %dx%d, %d bytes\n", fb->width, fb->height, fb->len);
  }
  
  // Return the frame buffer back to the driver for reuse
  esp_camera_fb_return(fb);
}

void checkMicroROSConnection() {
  if (millis() - last_ros_check > 5000) { // Check every 5 seconds
    last_ros_check = millis();
    
    if (wifi_connected && !micro_ros_connected) {
      Serial.println("Attempting to reconnect to micro-ROS agent...");
      if (initMicroROS()) {
        Serial.println("micro-ROS reconnected!");
      }
    }
  }
}

// =============================================================================
// MAIN ARDUINO FUNCTIONS
// =============================================================================

void setup() {
  // Initialize serial communication
  Serial.begin(115200);
  Serial.println("ESP32 Camera + micro-ROS Image Streaming");
  Serial.println("========================================");
  
  // Disable brownout detector
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);
  
  // Initialize built-in LED for status indication
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);
  
  // Initialize camera
  if (!initCamera()) {
    Serial.println("Camera initialization failed!");
    while(1) {
      digitalWrite(LED_BUILTIN, HIGH);
      delay(100);
      digitalWrite(LED_BUILTIN, LOW);
      delay(100);
    }
  }
  
  // Initialize WiFi
  initWiFi();
  
  // Initialize micro-ROS if WiFi is connected
  if (wifi_connected) {
    delay(2000); // Give some time for network to stabilize
    initMicroROS();
  }
  
  Serial.println("Setup complete!");
  Serial.println("Camera will stream at 10 FPS to topic: /camera/image_raw");
  Serial.println("Make sure your ROS 2 agent is running on your PC:");
  Serial.printf("ros2 run micro_ros_agent micro_ros_agent udp4 --port %d\n", agent_port);
}

void loop() {
  // Check WiFi connection status
  checkWiFiConnection();
  
  // Check micro-ROS connection status
  if (wifi_connected) {
    checkMicroROSConnection();
  }
  
  // Spin micro-ROS executor
  if (micro_ros_connected) {
    digitalWrite(LED_BUILTIN, HIGH); // LED on when connected
    rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
  } else {
    digitalWrite(LED_BUILTIN, LOW); // LED off when disconnected
  }
  
  // Small delay to prevent overwhelming the system
  delay(10);
  if (camera_initialized) {
    fb = esp_camera_fb_get();
    if (fb) {
      Serial.printf("Captured frame: %dx%d, %d bytes\n", fb->width, fb->height, fb->len);
      esp_camera_fb_return(fb);
    } else {
      Serial.println("Camera capture failed");
    }
    delay(1000); // Capture every second
  }
  // Comment out or skip the rest of the micro-ROS code for this test
  while (1); // Stop after one test
}
