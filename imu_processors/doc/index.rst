imu_processors
==============

``imu_processors`` has two small nodes that process ``sensor_msgs/msg/Imu`` messages:

* ``imu_bias_remover`` estimates the bias of the gyroscope while the robot is stopped, and removes it.
* ``imu_integrator`` integrates the angular velocity around z into a heading, for robots that move on a plane.

It is part of `imu_pipeline <https://docs.ros.org/en/rolling/p/imu_pipeline/>`_.

.. code-block:: console

   $ sudo apt install ros-rolling-imu-processors
   $ ros2 run imu_processors imu_bias_remover_node --ros-args -p use_cmd_vel:=true
   $ ros2 run imu_processors imu_integrator_node

Follow :doc:`tutorials` to remove the bias of a gyroscope and integrate its heading step by step.

.. toctree::
   :maxdepth: 2

   self
   tutorials
   Package information </standards>

1. imu_bias_remover_node
------------------------

The node is also the component ``imu_processors::ImuBiasRemover``.

The robot is stopped when all the velocities of the last ``cmd_vel`` message are below ``cmd_vel_threshold``,
or when all the velocities of the last ``odom`` message are below ``odom_threshold``.
Then, for each IMU message, the node:

* updates the bias with the angular velocity: ``bias = accumulator_alpha * angular_velocity + (1 - accumulator_alpha) * bias``;
* publishes the message with a zero angular velocity.

When the robot moves, the node publishes the message with the bias subtracted from its angular velocity.
Only the angular velocity is corrected: the other fields are copied.

Subscribed topics:

.. list-table::
   :header-rows: 1
   :widths: 20 35 45

   * - Topic
     - Type
     - Description
   * - ``imu``
     - ``sensor_msgs/msg/Imu``
     - IMU data.
   * - ``cmd_vel``
     - ``geometry_msgs/msg/TwistStamped``, or ``geometry_msgs/msg/Twist`` if ``use_stamped`` is false
     - Velocity commands. Only if ``use_cmd_vel`` is true.
   * - ``odom``
     - ``nav_msgs/msg/Odometry``
     - Odometry. Only if ``use_odom`` is true.

Published topics:

.. list-table::
   :header-rows: 1
   :widths: 20 35 45

   * - Topic
     - Type
     - Description
   * - ``imu_biased``
     - ``sensor_msgs/msg/Imu``
     - The IMU data without the bias. Despite its name, the bias is removed.
   * - ``bias``
     - ``geometry_msgs/msg/Vector3Stamped``
     - The current bias, with the header of the IMU message.

Parameters:

.. list-table::
   :header-rows: 1
   :widths: 25 10 10 55

   * - Parameter
     - Type
     - Default
     - Description
   * - ``use_cmd_vel``
     - bool
     - ``false``
     - Use ``cmd_vel`` to know when the robot is stopped.
   * - ``use_stamped``
     - bool
     - ``true``
     - ``cmd_vel`` is ``geometry_msgs/msg/TwistStamped``. If false, ``geometry_msgs/msg/Twist``.
   * - ``use_odom``
     - bool
     - ``false``
     - Use ``odom`` to know when the robot is stopped.
   * - ``cmd_vel_threshold``
     - double
     - ``0.001``
     - Velocities below it, in absolute value, are zero.
   * - ``odom_threshold``
     - double
     - ``0.001``
     - Velocities below it, in absolute value, are zero.
   * - ``accumulator_alpha``
     - double
     - ``0.01``
     - Weight of each new measurement in the bias. Smaller is slower and smoother: with 0.01 and an IMU at 50 Hz, the bias gets two thirds of the way in about 2 seconds, and settles in about 6.

With ``use_cmd_vel`` and ``use_odom`` both false, the default, the node never knows that the robot is stopped:
the bias stays at zero, and the IMU data is published unchanged.

2. imu_integrator_node
----------------------

The node is also the component ``imu_processors::ImuIntegrator``.

For each IMU message, the node adds ``angular_velocity.z * dt`` to the yaw of the orientation, where ``dt`` is the time since the previous message, from their stamps.
The yaw starts at 0, and roll and pitch are always 0.
The node publishes the message with this orientation: the other fields are copied, except ``orientation_covariance``, which is zero.

Subscribed topics:

.. list-table::
   :header-rows: 1
   :widths: 20 30 50

   * - Topic
     - Type
     - Description
   * - ``imu``
     - ``sensor_msgs/msg/Imu``
     - IMU data, with stamps.

Published topics:

.. list-table::
   :header-rows: 1
   :widths: 20 30 50

   * - Topic
     - Type
     - Description
   * - ``imu_integrated``
     - ``sensor_msgs/msg/Imu``
     - The IMU data, with the integrated yaw as ``orientation``.

Parameters:

.. list-table::
   :header-rows: 1
   :widths: 25 10 10 55

   * - Parameter
     - Type
     - Default
     - Description
   * - ``min_angular_velocity``
     - double
     - ``0.0``
     - Angular velocities below it, in absolute value, are not integrated.
   * - ``static_dt``
     - double
     - ``0.0``
     - If larger than 0.0001, the ``dt`` of every message, in seconds, instead of the time between stamps.

Messages without a stamp are not integrated, unless ``static_dt`` is set.
