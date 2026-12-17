realtime_tools
===========

See [ros_control](http://wiki.ros.org/ros_control) and [realtime_tools](http://wiki.ros.org/realtime_tools) documentation on ros.org



### Build Status

[![Build Status](https://travis-ci.org/ros-controls/realtime_tools.png?branch=melodic-devel)](https://travis-ci.org/ros-controls/realtime_tools)

## Publication

If you find this work useful please give credits to the authors by citing:

* S. Chitta, E. Marder-Eppstein, W. Meeussen, V. Pradeep, A. Rodríguez Tsouroukdissian, J. Bohren, D. Coleman, B. Magyar, G. Raiola, M. Lüdtke and E. Fernandez Perdomo
**"ros_control: A generic and simple control framework for ROS"**,
The Journal of Open Source Software, 2017. ([PDF](http://www.theoj.org/joss-papers/joss.00456/10.21105.joss.00456.pdf))

```
@article{ros_control,
author = {Chitta, Sachin and Marder-Eppstein, Eitan and Meeussen, Wim and Pradeep, Vijay and Rodr{\'i}guez Tsouroukdissian, Adolfo  and Bohren, Jonathan and Coleman, David and Magyar, Bence and Raiola, Gennaro and L{\"u}dtke, Mathias and Fern{\'a}ndez Perdomo, Enrique},
title = {ros\_control: A generic and simple control framework for ROS},
journal = {The Journal of Open Source Software},
year = {2017},
doi = {10.21105/joss.00456},
URL = {http://www.theoj.org/joss-papers/joss.00456/10.21105.joss.00456.pdf}
}
```

## Realtime Publisher

The `realtime_tools::RealtimePublisher` allows users that write C++
[realtime controllers](https://index.ros.org/p/pr2_controller_manager)
to publish messages on a ROS topic from a hard realtime loop. The normal
ROS publisher is not realtime safe, and should not be used from within
the update loop of a realtime controller. The realtime publisher is a
wrapper around the ROS publisher; the wrapper creates an extra
non-realtime thread that publishes messages on a ROS topic. The example
below shows a typical usage of the realtime publisher in the `init()`
and `update()` methods of a realtime controller:


```cplusplus
#include <realtime_tools/realtime_publisher.h>

bool MyController::init(pr2_mechanism_model::RobotState *robot,
                        ros::NodeHandle &n)
{
  ...

  realtime_pub = new 
    realtime_tools::RealtimePublisher<mgs_type>(n, "topic", 4);
  return true;
}


void MyController::update()
{
  if (realtime_pub->trylock()){
    realtime_pub->msg_.a_field = "hallo";
    realtime_pub->msg_.header.stamp = ros::Time::now();
    realtime_pub->unlockAndPublish();
  }
  ...
}
```
