Tutorial
========

This tutorial converts the data of an IMU that uses North-East-Down (NED) axes to the East-North-Up (ENU) axes used by ROS,
the same as ``ned_to_enu.launch.xml``.
A ``ros2 topic pub`` plays the IMU.

.. code-block:: console

   $ sudo apt install ros-rolling-imu-transformer

Open a new terminal for each step, and source ROS 2 in each one.

1. Publish the transform between both frames
--------------------------------------------

The IMU reports its data in the frame ``imu_link_ned``: x forward, y right, z down.
``imu_link`` is the same IMU in ENU axes: x forward, y left, z up.
The rotation between them is 90 degrees of yaw and 180 degrees of roll:

.. code-block:: console

   $ ros2 run tf2_ros static_transform_publisher --yaw 1.5708 --roll 3.1416 --frame-id imu_link_ned --child-frame-id imu_link

2. Start imu_transformer
------------------------

.. code-block:: console

   $ ros2 run imu_transformer imu_transformer_node --ros-args \
       -r imu_in:=imu_ned -r imu_out:=imu_enu -r mag_in:=mag_ned -r mag_out:=mag_enu \
       -p target_frame:=imu_link

``ros2 launch imu_transformer ned_to_enu.launch.xml`` does steps 1 and 2, but today its static transform fails to start (see :ref:`Known issues`).

3. Publish IMU data in NED
--------------------------

An IMU that measures gravity, and turns at 1, 2 and 3 rad/s around its NED axes:

.. code-block:: console

   $ ros2 topic pub -r 10 /imu_ned sensor_msgs/msg/Imu \
       "{header: {stamp: now, frame_id: imu_link_ned}, orientation: {w: 1.0}, angular_velocity: {x: 1.0, y: 2.0, z: 3.0}, linear_acceleration: {z: -9.81}}"

4. Check the ENU data
---------------------

.. code-block:: console

   $ ros2 topic echo --once /imu_enu
   header:
     ...
     frame_id: imu_link
   orientation:
     x: 0.707105482506466
     y: 0.7071080798547033
     z: -2.597353007557415e-06
     w: -2.5973434669646147e-06
   ...
   angular_velocity:
     x: 1.999996326781404
     y: 0.9999853071458557
     z: -3.0000073463832213
   ...
   linear_acceleration:
     x: -4.154696606282343e-21
     y: 7.206828412717359e-05
     z: 9.809999999735277

* The x and y of ``angular_velocity`` are swapped, and z changes sign.
* Gravity, ``-9.81`` along z down, is ``9.81`` along z up.
* ``orientation`` is the orientation of ``imu_link`` in the same North-East-Down fixed frame:
  180 degrees around the axis between x and y. ``imu_transformer`` doesn't change the fixed frame of the orientation.

The small errors come from the rounded angles of step 1.

5. Magnetometer data
--------------------

.. code-block:: console

   $ ros2 topic pub -r 10 /mag_ned sensor_msgs/msg/MagneticField \
       "{header: {stamp: now, frame_id: imu_link_ned}, magnetic_field: {x: 0.2, y: 0.0, z: 0.4}}"

.. code-block:: console

   $ ros2 topic echo --once /mag_enu --field magnetic_field
   x: -7.34641020683213e-07
   y: 0.19999706142917115
   z: -0.4000014692712473

6. Without the transform
------------------------

Stop the ``static_transform_publisher`` of step 1, and start ``imu_transformer`` again.
Nothing is published on ``imu_enu``, and ``imu_transformer`` prints:

.. code-block:: console

   [INFO] [...] [imu_transformer]: Message Filter dropping message: frame 'imu_link_ned' at time ... for reason '...'

Start the ``static_transform_publisher`` again: the data is published again.
