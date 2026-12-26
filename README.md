# tof_imager_ros
![](https://img.shields.io/badge/ROS%202%20Humble-Ubuntu%2022.04-blue) ![](https://img.shields.io/badge/ROS%202%20Jazzy-Ubuntu%2024.04-blue) ![](https://img.shields.io/badge/ROS%202%20Kilted-Ubuntu%2024.04-blue) ![](https://img.shields.io/badge/ROS%202%20Lyrical-Ubuntu%2026.04-blue) ![CI](https://github.com/adityakamath/tof_imager_ros/actions/workflows/ci.yml/badge.svg) ![GitHub License](https://img.shields.io/github/license/adityakamath/tof_imager_ros)

ROS 2 package for the [VL53L5CX](https://www.sparkfun.com/products/18642) and [VL53L7CX](https://www.pololu.com/product/3418/resources) ToF (8x8 Array) Imager. The same implementation works for both sensors; for the VL53L7CX, set ```fov_deg``` to ```60.0```.

Note: This implementation is a bit over-engineered, as I have been experimenting with ROS 2 [managed/lifecycle](https://design.ros2.org/articles/node_lifecycle.html) nodes using Python.

## Implementation details

* ```tof_imager_publisher```: This executable uses the [vl53l5cx_python](https://github.com/Abstract-Horizon/vl53l5cx_python/tree/main) library to access sensor data (for both sensors) over I2C. Distance measurements from the sensor are converted to [Pointcloud2](https://docs.ros2.org/foxy/api/sensor_msgs/msg/PointCloud.html) messages which are published periodically using a timer to the ```/pointcloud``` topic. The sensor works in 8x8 and 4x4 modes, with the resolution of 8x8 as default. This implementation is designed as a lifecycle component and can be run individually as well.

* ```tof_imager.launch.py```: This is the launch file that launches ```tof_imager_publisher``` as a lifecycle node, loads its parameters, configures the sensor and then activates it once configured, so the point cloud is published without any further steps. The node can also be started alone and driven with ```ros2 lifecycle```.

### Lifecycle

```mermaid
stateDiagram-v2
    [*] --> Unconfigured
    Unconfigured --> Inactive: configure (launch file)
    Inactive --> Active: activate (launch file, on reaching inactive)
    Active --> Inactive: deactivate
    Inactive --> Unconfigured: cleanup
    note right of Inactive
        configure: validate mode and resolution,
        init the sensor, set resolution, frequency and mode,
        check the sensor is alive
    end note
    note right of Active
        activate: start ranging, create the
        pointcloud publisher and the polling timer
    end note
```

A failed `configure` (invalid `mode` or `resolution`, or `Sensor not alive`) returns the transition to failure and the node stays unconfigured. On deactivate the timer and publisher are destroyed and ranging stops, so the sensor idles.

### Each timer tick

```mermaid
flowchart TD
    A["timer tick"] --> B{"pointcloud publisher active<br/>and has a subscriber?"}
    B -- no --> Z["return (I2C bus left alone)"]
    B -- yes --> C{"check_data_ready()"}
    C -- "raises" --> R["log error, stop_ranging then start_ranging"] --> Z
    C -- "no new data" --> Z
    C -- "ready" --> D["get_ranging_data()"]
    D --> E["distance_mm to x, y, z<br/>(z = boresight)"]
    E --> F["publish PointCloud2 on /pointcloud"]
```

## Parameters

* ```frame_id```: Parent frame for the Pointcloud2 message (Default: ```tof_frame```). Points are zone centres across the ```fov_deg``` field of view with ```z``` along the sensor's boresight and ```(x, y, z)``` right-handed (the sensor's row order is mirrored into ```x```); orient the frame in the robot's URDF so that ```x``` and ```y``` follow how the sensor is mounted
* ```resolution```: 4 for 4x4 OR 8 for 8x8 (Default: ```8```)
* ```mode```: 1 for Continuous mode OR 3 for Autonomous mode (Default: ```1```)
* ```ranging_freq```: Ranging frequency, limited to 15Hz for 8x8 and 60Hz for 4x4 (Default: ```15```)
* ```i2c_bus```: Number of the I2C bus the sensor is on, as in ```/dev/i2c-N``` (Default: ```1```). Use another bus to give the sensor its own pins, e.g. ```dtoverlay=i2c3``` on a Raspberry Pi 4 gives ```/dev/i2c-3```
* ```fov_deg```: Field of view in degrees, used to place the points (Default: ```45.0```, the VL53L5CX). Set ```60.0``` for the VL53L7CX
* ```valid_only```: Publish only zones whose target status is valid (5 or 9); the others are set to distance 0, like zones with no target (Default: ```false```). Turning it on also reads the target status from the sensor
* ```timer_period```: Longest polling period in seconds (Default: ```0.1```). The node polls at least twice per ranging period, so the period used is the smaller of this and half the ranging period

`config/sensor_params.yaml` is keyed `/**/tof_imager`, so it applies to the node in any namespace. For a robot namespaced `robot1`, set `frame_id` to `robot1/tof_frame`.

Ranging starts when the node is activated and stops when it is deactivated. While active, the sensor is read only when ```pointcloud``` has a subscriber.

More info about the mode and ranging frequency parameters can be found in the Datasheets for [VL53L5CX](https://www.st.com/resource/en/datasheet/vl53l5cx.pdf) and [VL53L7CX](https://www.pololu.com/file/0J1992/vl53l7cx.pdf), and Guides for [VL53L5CX](https://www.st.com/resource/en/user_manual/um2884-a-guide-to-using-the-vl53l5cx-multizone-timeofflight-ranging-sensor-with-wide-field-of-view-ultra-lite-driver-uld-stmicroelectronics.pdf) and [VL53L7CX](https://www.pololu.com/file/0J1993/um3038-a-guide-to-using-the-vl53l7cx-timeofflight-multizone-ranging-sensor-with-90-fov-stmicroelectronics.pdf).

## How to use

* Connect the VL53L5CX or VL53L7CX to the I2C GPIO pins of a Raspberry Pi device:
  * 3.3V to any 3.3V pin
  * SDA to BCM 2
  * SCL to BCM 3
  * GND to any ground pin
* Enable and update I2C on the Raspberry Pi
  Note: These steps are only for Ubuntu. For Raspbian, follow the steps [here](https://github.com/pimoroni/vl53l5cx-python)
  * Enable I2C:
    ```
    sudo apt install -y i2c-tools python3-pip
    sudo pip3 install smbus2
    ```
  * Update baud rate by editing the I2C setting in ```/boot/firmware/config.txt``` with the baud rate (1MHz in this case):
    ```
    dtparam=i2c_arm=on,i2c_arm_baudrate=1000000
    ```
* Clone this repository, with its submodule, in a ROS 2 workspace (the [vl53l5cx_python](https://github.com/Abstract-Horizon/vl53l5cx_python) library is in ```vl53l5cx_python/```):
  ```
  $ git clone --recursive https://github.com/adityakamath/tof_imager_ros
  ```
  If already cloned without ```--recursive```: ```git submodule update --init```.
* Install the required libraries into the Python that ROS uses. ```vl53l5cx_python``` is not a ROS package, so colcon does not build it:
  ```
  $ pip3 install ./vl53l5cx_python
  ```
  On Ubuntu 24.04 pip refuses system-wide installs; add ```--break-system-packages```, as a virtual environment is not visible to ROS nodes.
* Check the ```sensor_params.yaml``` file in the config directory, and make any necessary changes.
* Build the package and run the launch file: ```ros2 launch tof_imager_ros tof_imager.launch.py```. The launch file configures and activates the node, so ```ros2 lifecycle get /tof_imager``` should report ```active```.
* If the node exits immediately, the log shows the cause: ```No module named 'vl53l5cx'``` means the library above is missing from the Python ROS uses, and ```Sensor not alive``` points to wiring or I2C.

## Tests

```
python3 -m pytest test/test_tof_imager_publisher.py
```

The tests run the node against a fake sensor, so no hardware is needed. They check the point cloud against a per-pixel reference at 4x4 and 8x8, the sensor configuration, the lifecycle transitions, the publishing conditions and the size of the I2C writes. Run them from a shell where ROS and ```vl53l5cx``` are available (source your ROS installation first).

## Results

This package was tested using both [VL53L5CX ToF Imager](https://www.sparkfun.com/products/18642) and [VL53L7CX](https://www.pololu.com/product/3418/resources) and a Raspberry Pi 4 (4GB) running ROS 2 Humble.

The following results were achieved for the two devices:

VL53L5CX:
* With default I2C baud rates:
  * resolution=8, ranging_freq=15Hz, Both modes: ~6.1Hz
* With I2C baud rate=1MHz:
  * resolution=8, ranging_frequency=15Hz:
    * Continuous mode, timer_period=0.1: ~15Hz
    * Autonomous mode, timer_period=0.1: ~10Hz
    * Autonomous mode, timer_period=0.01: ~15Hz
  * resolution=4, ranging_frequency=60Hz:
    * Both modes, timer_period=0.01: ~56.5Hz
    * Both modes, timer_period=0.025: ~40Hz
   
VL53L7CX:
* With I2C baud rate=1MHz:
  * resolution=8, ranging_frequency=15Hz:
    * Continuous mode: ~7Hz
    * Autonomous mode: ~6Hz
  * resolution=4, ranging_frequency=60Hz, Both modes: ~18Hz:
