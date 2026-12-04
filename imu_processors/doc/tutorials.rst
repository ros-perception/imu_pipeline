Tutorial
========

A gyroscope at rest doesn't measure exactly zero: it has a bias, which makes an integrated heading drift.
This tutorial integrates the heading of a gyroscope with a bias, first as it is, then after removing the bias.
A ``ros2 topic pub`` plays the IMU, and another one the velocity commands of the robot.

.. code-block:: console

   $ sudo apt install ros-rolling-imu-processors

Open a new terminal for each step, and source ROS 2 in each one.

1. Publish a gyroscope with a bias
----------------------------------

The robot is not turning, but the gyroscope measures 0.05 rad/s around z:

.. code-block:: console

   $ ros2 topic pub -r 50 /imu sensor_msgs/msg/Imu \
       "{header: {stamp: now, frame_id: imu_link}, angular_velocity: {z: 0.05}}"

2. Integrate the heading
------------------------

.. code-block:: console

   $ ros2 run imu_processors imu_integrator_node

The heading drifts 0.05 rad every second.
The yaw is ``2 * atan2(z, w)`` of the orientation: after 10 seconds, ``z`` is about 0.25.

.. code-block:: console

   $ ros2 topic echo /imu_integrated --field orientation

Stop ``imu_integrator_node``.

3. Tell the bias remover that the robot is stopped
--------------------------------------------------

Publish zero velocity commands:

.. code-block:: console

   $ ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{}"

4. Remove the bias
------------------

.. code-block:: console

   $ ros2 run imu_processors imu_bias_remover_node --ros-args -p use_cmd_vel:=true

While the robot is stopped, the bias goes up to 0.05 in about 6 seconds:

.. code-block:: console

   $ ros2 topic echo /bias --field vector.z
   0.018...
   ...
   0.048...

and the angular velocity on ``imu_biased`` is zero.

5. Integrate the heading without the bias
-----------------------------------------

.. code-block:: console

   $ ros2 run imu_processors imu_integrator_node --ros-args -r imu:=imu_biased

The heading doesn't drift any more: the ``z`` of the orientation stays the same.

.. code-block:: console

   $ ros2 topic echo /imu_integrated --field orientation

6. Move the robot
-----------------

Stop the ``cmd_vel`` publisher of step 3, and make the robot drive straight:

.. code-block:: console

   $ ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/TwistStamped "{twist: {linear: {x: 0.5}}}"

The bias stops changing, and ``imu_biased`` has the measured angular velocity minus the bias.
After about 10 seconds stopped, it is around 0.0001 rad/s: the heading drifts by that much, instead of 0.05 rad/s.
The longer the robot was stopped before, the closer the bias is to the real one.
