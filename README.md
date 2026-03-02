# Mobile Dualarm (m2a)

[![pipeline status](https://gitlab.lrz.de/AM/m2a/badges/main/pipeline.svg)](https://gitlab.lrz.de/AM/m2a/commits/main)

## Environment & System Configuration
The project is developed and tested with the following configuration:
* Ubuntu 20.04
* Kernel: 5.13.0-27-generic
* gcc/g++ 9.3.0
* cmake 3.16.3
* C++17

## Build
1. Install *ROS Noetic* as described [here](http://wiki.ros.org/noetic/Installation/Ubuntu).
1. Install *gazebo_ros*: `sudo apt-get install ros-noetic-gazebo-ros-pkgs ros-noetic-gazebo-ros-control`
1. Make sure you have the most up to date packages:
   ```bash
   rosdep update
   sudo apt-get update
   sudo apt-get dist-upgrade
   ```
1. Install *catkin*: `sudo apt-get install python3-catkin-tools`
1. Install `clang` tools: `sudo apt install clang-tools clang-format clang-tidy`
1. Install `ninja-build` which is required when working with the *CLion* IDE: `sudo apt-get install -y ninja-build`
1. Install `python3-toml` to automatically generate *STL* visualization files for *SSV* collision objects: `sudo apt-get install python3-toml`
1. Clone the project with all its submodules: `git clone --recursive git@gitlab.lrz.de:AM/m2a.git`
1. Install necessary packages for the agv software stack:`sudo apt install python3-wstool python3-osrf-pycommon`
1. Clone meta repository of agv: `git clone -b develop git@gitlab.lrz.de:fml_tugger_train/fml_tugger_train.git m2a/fml_tugger_train`
1. Update rosdep and create folder for agv software stack:
   ```bash
   sudo cp m2a/fml_tugger_train/custom_rosdep.yaml /etc/ros/rosdep/fml_tugger_train.yaml
   rosdep update
   mkdir m2a/catkin_ws/src/navigation
   cd m2a/catkin_ws/src/navigation
   wstool init
   ```
1. Clone all git projects of agv. You will need to rerun this every time you want to update the agv software stack:
   ```bash
   wstool merge ../../../fml_tugger_train/rosinstall/tugger_train_software.rosinstall -y
   # On the robot you also need to install the drivers for the hardware.
   wstool merge ../../../fml_tugger_train/rosinstall/tugger_train_drivers.rosinstall -y
   # If you want to run simulation, you will need additional packages: 
   wstool merge ../../../fml_tugger_train/rosinstall/tugger_train_simulator.rosinstall -y
   wstool update
   # Remove package azure-kinect-ros-driver as it is currently not needed for this project and requires further installation steps.
   sudo rm -rf azure_kinect_ros_driver/
   ```
1. Install *ros control* packages:
   ```bash
   sudo apt-get install ros-noetic-ros-control
   sudo apt-get install ros-noetic-ros-controllers
   ```
1. Configure the *catkin* workspace and build the project:
   ```bash
   cd ../..
   source /opt/ros/noetic/setup.bash
   rosdep install -y -r --from-paths src --ignore-src --rosdistro ${ROS_DISTRO}
   catkin config --extend /opt/ros/${ROS_DISTRO} --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON -DCMAKE_BUILD_TYPE=Release
   catkin build # In case, building fails, check the .gitlab-ci.yml file for missing packages.
   ```
1. The `dual_arm` package defines its own *Gazebo* models. You have to update the `GAZEBO_MODEL_PATH` environment variable in the `~/.bashrc` so that *Gazebo* can find these models. See also [here](https://answers.gazebosim.org//question/24935/how-to-include-a-model-which-is-not-in-default-path/
   ). Therefore, at the end of your `~/.bashrc` add the following:
   ```bash
   # Set the Gazebo model path.
   export GAZEBO_MODEL_PATH=$GAZEBO_MODEL_PATH:<path_to_the_m2a_project>/catkin_ws/src/dual_arm/models
   ```
1. Now you should be able to run the examples (do not forget to source the project with `source devel/setup.bash`):
   * [FRANKA example](https://frankaemika.github.io/docs/franka_ros.html#franka-gazebo):
    `roslaunch franka_gazebo panda.launch x:=-0.5 world:=$(rospack find franka_gazebo)/world/stone.sdf controller:=cartesian_impedance_example_controller rviz:=true`
   * Custom application: `roslaunch dual_arm dual_move_test.launch simulation:=true`

## Documentation
1. Install doxygen via `apt install doxygen`.
1. Building and opening the html documentation e.g. with firefox:
   ```bash
   cd <path_to_this_project>/doc/
   doxygen Doxyfile        # Build the documentation
   firefox html/index.html # Alternative: `google-chrome html/index.html` etc.
   ```

## Working on the project
1. `catkin build` will only rebuild a binary if the source code changes so this command will only take a few minutes in the future. Since building the whole project from scratch takes a *long* time, be careful about cleaning the workspace. Avoid using `catkin clean` if possible. Rather use `catkin clean my_package` if one of the packages produces build errors.
1. Always source the *catkin* workspace in a new terminal: `source catkin_ws/devel/setup.bash`
1. Optional: Save the previous command to your `.bashrc` so it gets executed when opening a new terminal, i.e. `echo 'source <path_to_this_project>/catkin_ws/devel/setup.bash' >> ~/.bashrc`
1. If you found an error in these instructions, please adapt the `README.md`.
