# REACTER:Perception-Informed Trajectory Planner for Aerial Tracking in Cluttered Environments

<div align="center">
    <img src="misc/overall.gif" width = 95% >
</div>


## 1. Introduction
REACTER is a perception-informed tracking framework that enables quadrotors to tracking moving target safely and adaptively without occlusion in cluttered environments. Experiments show that our method achieves over 25% higher tracking success rate than state-of-the-art planners in complex environments. The overall structure of the paper is shown in the figure below.

<div align="center">
    <img src="misc/Architecture.png" width = 95% >
</div>

## 2. Prerequisites
### 2.1 Ubuntu and ROS
The code has been tested and passed on Ubuntu 20.04, ROS Noetic. Other version may require minor modification.

ROS can be intalled here: [One-click ROS installation link](https://fishros.org.cn/forum/topic/20/%E5%B0%8F%E9%B1%BC%E7%9A%84%E4%B8%80%E9%94%AE%E5%AE%89%E8%A3%85%E7%B3%BB%E5%88%97)

### 2.2 Armadillo
Install [Armadillo](http://arma.sourceforge.net/), which is required by uav_simulator.
```
sudo apt install libompl-dev
```

### 2.3 ompl
Install [ompl](https://ompl.kavrakilab.org/), which is required by [gcopter](https://github.com/ZJU-FAST-Lab/GCOPTER).
```
sudo apt-get install libarmadillo-dev
```

### 2.4 Build
```
mkdir -p ~/REACTER/src
cd -p ~/REACTER/src
catkin_init_workspace
git clone https://github.com/ZJU-FAST-Lab/GCOPTER
cd .. 
catkin_make
```
## 3. Run Sumulation
### 3.1 Load the tracking node.
First, run the following command to start the main tracking node.
```
source devel/setup.bash
roslaunch track_manager reacter.launch
```
You will see the simulated environment below.

<div align="center">
    <img src="misc/Rviz_windows.png" width = 95% >
</div>

### 3.2 Generate the trajectory of target
Here, we provide two methods for generating the target's motion trajectory. The basic logic is as follows: first, a series of waypoints are generated. Then, based on these waypoints, gcopter will optimize a smooth trajectory that passes through all of them, simulating the target's actual flight path.

**Method 1**:  Automatically load waypoints from a YAML file. The waypoints are defined in ```/waypoint_recorder/config/target_waypts.yaml```.
```
roslaunch waypoint_recorder waypoint_recorder.launch 
```
**Method 2** Manually select a series of waypoints using the 2D Nav Goal tool in RViz.

**Note**: Regardless of the input method, press __Ctrl + F__ to mark the end. The system will then automatically generate the target's motion trajectory.

### 3.3 Use your own map
You can also use self-built maps for tracking simulation. We provide a map construction tool in the map_generator package, allowing you to freely set obstacles. You just need to remap your own map topic to ```/manual_global_cloud```.

### 3.4 Other parameters
Our framework contains extensive configuration parameters, which can be found in ```src/track_manager/config/track_manager.yaml```, requiring careful adjustment. Users can refer to the provided examples for guidance. 

### 3.5 Benchmarking and Comparison
We benchmark our framework against three SOTA tracking systems: [Fast Tracker](https://github.com/ZJU-FAST-Lab/Fast-tracker), [Elastic Tracker](https://github.com/ZJU-FAST-Lab/Elastic-Tracker), [Auto Filmer](https://github.com/ZJU-FAST-Lab/Auto-Filmer). For fair comparison under identical conditions, we implemented minor modifications to their source code. The original implementations can be found in their respective repositories.
<div align="center">
    <img src="misc/benchmark.gif" width = 95% >
</div>

## 4.  Implementation Details
• **Simulation Environment**  
All simulations were conducted on a Lenovo Legion desktop running Ubuntu 20.04, equipped with an Intel Core i7-11800H CPU and an NVIDIA GTX 3050 GPU. The simulation environment is developed based on ROS, using RViz for visualization. 

• **Simulation Details**  
In the simulation, the target drone follows a randomly generated trajectory. Specifically, a set of waypoints is manually defined in RViz, and then a smooth minimum-jerk trajectory passing through these waypoints is optimized to simulate the target’s motion. To ensure a challenging evaluation, we intentionally include sharp turns and narrow passages in the trajectory, mimicking realistic conditions where the target traverse complex environments. This allows to assess the robustness of the tracking algorithm under abrupt maneuvers and tight spaces.
Consistent with the practice in many prior works, and to focus the evaluation purely on tracking performance (rather than detection), the target’s position is assumed to be known during both simulation and real-world experiments. In simulation, the target continuously broadcasts its position to the tracker. In real-world experiments, the target is equipped with an Intel RealSense T265 camera that provides real-time pose estimates, which are transmitted to the tracker. Note that trajectory prediction is performed online using a constrained polynomial-based regression based on history observations.


• **Real-World Setup** 
For real-world experiments, the hardware platform was adapted from the [REAL400](https://github.com/NEU-REAL/REAL_DRONE_400) quadrotor, with the full bill of materials (BOM) and 3D SolidWorks models made available to readers. The onboard tracker runs on an Intel NUC i5 computer. The quadrotor employs VINS-Fusion for localization, which fuses flight controller IMU data with depth images to provide robust state estimation.
Our ODIs construction and corner detection modules are tightly integrated with this ESDF map. For target prediction, we use a constrained polynomial-based regression, with varying weights to distinguish the confidence of observations with different timestamps. For trajectory optimization, we first perform trajectory parameterization and gradient propagation using the MINCO framework, followed by backend optimization with the L-BFGS solver, a lightweight library for unconstrained nonlinear optimization.

## 5. More about the framework
Regarding the time consumption of each module within the algorithm, we have conducted detailed profiling of all major components. The results are summarized in TABLE I.
<div align="center">
    <img src="misc/table.png" width = 95% >
</div>


## 6. Acknowledgments
REACTER is developed based on a number of excellent open-source projects. We sincerely appreciate the contributors of the following repositories.

* **[GCOPTER](https://github.com/ZJU-FAST-Lab/GCOPTER)** – A valuable resource that efficiently performs differentiable trajectory optimization and serves as the foundation of our trajectory optimization method.

* **[FUEL](https://github.com/HKUST-Aerial-Robotics/FUEL)** - Our ObsCluster is built upon FUEL as its foundation.

* **[DecompUtil](https://github.com/sikang/DecompUtil)** - A convex decomposition tool that was instrumental in implementing our algorithms.

* **[Mockamap](https://github.com/HKUST-Aerial-Robotics/mockamap)** - A simple ROS-based map generator that assisted in our development and testing.
  
* **[REAL_DRONE_400](https://github.com/NEU-REAL/REAL_DRONE_400)** – A powerful open-source UAV hardware platform with a comprehensive Bill of Materials (BOM) and a highly detailed step-by-step assembly tutorial.