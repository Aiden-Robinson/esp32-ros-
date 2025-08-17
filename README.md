# ESP32 Camera + micro-ROS Image Streaming

This project implements image streaming from an ESP32 Wrover camera module to ROS 2 using micro-ROS. The ESP32 captures images at 10 FPS and publishes them as `sensor_msgs/msg/Image` messages.

## Hardware Requirements

- ESP32 Wrover module
- Camera module (OV2640 or compatible)
- Proper camera connections (see pin configuration in code)

## Software Requirements

### Arduino IDE Setup

1. **Install ESP32 Board Package:**
   - Open Arduino IDE
   - Go to File → Preferences
   - Add this URL to "Additional Boards Manager URLs":
     ```
     https://raw.githubusercontent.com/espressif/arduino-esp32/gh-pages/package_esp32_index.json
     ```
   - Go to Tools → Board → Boards Manager
   - Search for "esp32" and install "ESP32 by Espressif Systems"

2. **Install Required Libraries:**
   
   **A. micro_ros_arduino**
   
   There are two ways to install this library:
   
   **Option 1: Using Arduino Library Manager (Recommended)**
   1. Open the Arduino IDE.
   2. Go to **Sketch → Include Library → Manage Libraries...**
   3. In the Library Manager, search for `micro_ros_arduino`.
   4. Click **Install** on the latest version.
   
   **Option 2: Manual Installation**
   1. Download the latest release from: https://github.com/micro-ROS/micro_ros_arduino/releases
   2. Extract the downloaded ZIP file.
   3. Copy the extracted folder into your Arduino `libraries` directory (usually found in your Documents/Arduino/libraries folder).
   4. Restart the Arduino IDE if it was open.
   
   **B. ESP32 Camera Library**
   
   This library is included automatically when you install the ESP32 board package (see step 1 above). You do not need to install it separately. The camera library will be available as `#include <esp_camera.h>` in your sketch.
   
   If you encounter errors related to `esp_camera.h`, make sure you have selected an ESP32 board (e.g., ESP32 Wrover Module) under **Tools → Board** in the Arduino IDE.

### ROS 2 Setup (PC Side)

1. **Install ROS 2** (if not already installed):
   ```bash
   # For Ubuntu 22.04 (adjust for your OS)
   sudo apt update && sudo apt install locales
   sudo locale-gen en_US en_US.UTF-8
   sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
   export LANG=en_US.UTF-8
   
   sudo apt install software-properties-common
   sudo add-apt-repository universe
   sudo apt update && sudo apt install curl -y
   sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.asc | sudo apt-key add -
   sudo sh -c 'echo "deb http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" > /etc/apt/sources.list.d/ros2-latest.list'
   sudo apt update
   sudo apt install ros-humble-desktop
   ```

2. **Install micro-ROS agent:**
   ```bash
   sudo apt install ros-humble-micro-ros-agent
   ```

## Configuration

### 1. Update Wi-Fi Credentials
Edit the following lines in `ESP32_microros.ino`:
```cpp
const char* ssid = "YOUR_WIFI_SSID";
const char* password = "YOUR_WIFI_PASSWORD";
```

### 2. Update ROS Agent IP
Change the IP address to match your PC's IP:
```cpp
IPAddress agent_ip(192, 168, 1, 100); // Change to your PC's IP address
```

To find your PC's IP address:
```bash
ip addr show | grep inet
```

### 3. Camera Pin Configuration
The code is configured for ESP32 Wrover with standard camera module connections. If your wiring is different, update the pin definitions:
```cpp
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
// ... etc
```

## Usage

### 1. Start ROS 2 Agent on PC
```bash
# Source ROS 2
source /opt/ros/humble/setup.bash

# Start micro-ROS agent
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888
```

### 2. Upload and Run ESP32 Code
1. Open `ESP32_microros.ino` in Arduino IDE
2. Select your ESP32 board (Tools → Board → ESP32 Arduino → ESP32 Wrover Module)
3. Select the correct COM port
4. Upload the code

### 3. Monitor Image Stream
In a new terminal, monitor the image topic:
```bash
# Source ROS 2
source /opt/ros/humble/setup.bash

# List topics to verify connection
ros2 topic list

# Monitor image messages (info only)
ros2 topic echo /camera/image_raw --no-arr

# Or use rqt to visualize images
rqt_image_view
```

## Features

- **Automatic Wi-Fi reconnection**: Monitors connection and reconnects if lost
- **micro-ROS error handling**: Attempts to reconnect to ROS agent if connection fails
- **10 FPS streaming**: Configurable frame rate via `FRAME_INTERVAL_MS`
- **Status LED**: Built-in LED indicates connection status
- **Optimized camera settings**: Pre-configured for good image quality and performance

## Troubleshooting

### Common Issues

1. **Camera initialization failed:**
   - Check camera module connections
   - Verify pin definitions match your hardware
   - Ensure adequate power supply

2. **Wi-Fi connection failed:**
   - Verify SSID and password
   - Check signal strength
   - Ensure ESP32 is within range

3. **micro-ROS agent connection failed:**
   - Verify PC IP address in code
   - Check if ROS agent is running
   - Ensure firewall allows UDP traffic on port 8888
   - Try pinging ESP32 from PC: `ping <ESP32_IP>`

4. **No images received in ROS:**
   - Check topic list: `ros2 topic list`
   - Monitor for errors in ESP32 serial output
   - Verify message format: `ros2 topic info /camera/image_raw`

### Serial Monitor Output
Enable Serial Monitor (115200 baud) to see detailed status information:
- Wi-Fi connection status
- Camera initialization
- micro-ROS connection status
- Image publishing confirmation

### Performance Tuning

- **Adjust frame rate**: Modify `FRAME_INTERVAL_MS` (100ms = 10 FPS)
- **Change image size**: Modify `config.frame_size` in `initCamera()`
- **Adjust image quality**: Modify camera sensor settings in `initCamera()`

## Image Format

- **Encoding**: RGB565 (2 bytes per pixel)
- **Default size**: VGA (640x480)
- **Topic**: `/camera/image_raw`
- **Message type**: `sensor_msgs/msg/Image`

## Network Requirements

- ESP32 and PC must be on the same network
- UDP port 8888 must be accessible
- Stable Wi-Fi connection recommended for consistent streaming

## License

This code is provided as-is for educational and development purposes.
