imu_transformer
===============

``imu_transformer`` transforms ``sensor_msgs/msg/Imu`` and ``sensor_msgs/msg/MagneticField`` messages into another frame with tf2.
Use it when the IMU is not mounted in the frame that the rest of the robot expects, like an IMU mounted upside down,
or an IMU that reports its data in North-East-Down (NED) axes when ROS uses East-North-Up (ENU) axes (`REP 103 <https://www.ros.org/reps/rep-0103.html>`_).
It is part of `imu_pipeline <https://docs.ros.org/en/rolling/p/imu_pipeline/>`_.

.. code-block:: console

   $ sudo apt install ros-rolling-imu-transformer
   $ ros2 run imu_transformer imu_transformer_node --ros-args -p target_frame:=base_link

Follow :doc:`tutorials` to convert the data of a NED IMU to ENU step by step.

.. toctree::
   :maxdepth: 2

   self
   tutorials
   Package information </standards>

1. imu_transformer_node
-----------------------

The node is also the component ``imu_transformer::ImuTransformer``.

Subscribed topics:

.. list-table::
   :header-rows: 1
   :widths: 20 30 50

   * - Topic
     - Type
     - Description
   * - ``imu_in``
     - ``sensor_msgs/msg/Imu``
     - IMU data, in the frame of its ``header.frame_id``.
   * - ``mag_in``
     - ``sensor_msgs/msg/MagneticField``
     - Magnetometer data, in the frame of its ``header.frame_id``.

Published topics:

.. list-table::
   :header-rows: 1
   :widths: 20 30 50

   * - Topic
     - Type
     - Description
   * - ``imu_out``
     - ``sensor_msgs/msg/Imu``
     - The IMU data, in ``target_frame``.
   * - ``mag_out``
     - ``sensor_msgs/msg/MagneticField``
     - The magnetometer data, in ``target_frame``.

Parameters:

.. list-table::
   :header-rows: 1
   :widths: 20 15 15 50

   * - Parameter
     - Type
     - Default
     - Description
   * - ``target_frame``
     - string
     - ``base_link``
     - The frame to transform the data into.

A message is published only when tf2 has the transform from its ``header.frame_id`` to ``target_frame`` at its stamp.
Until then, the messages are dropped, with an ``INFO`` message like ``Message Filter dropping message: frame 'imu_link' ...``.

2. What is transformed
----------------------

Only the rotation of the transform is used: the translation is ignored.

.. list-table::
   :header-rows: 1
   :widths: 40 60

   * - Field
     - Transformed
   * - ``angular_velocity``, ``linear_acceleration``, ``magnetic_field``
     - Rotated into ``target_frame``, with their covariances.
   * - ``orientation``
     - The orientation of ``target_frame`` in the same fixed frame as the input.
       The fixed frame doesn't change: an orientation relative to North-East-Down stays relative to North-East-Down.
   * - ``orientation_covariance``
     - Copied.
   * - ``header.frame_id``
     - Set to ``target_frame``.

For example, with an IMU in a NED frame ``imu_link_ned``, and ``target_frame`` its ENU frame ``imu_link``:

.. list-table::
   :header-rows: 1
   :widths: 30 35 35

   * - Field
     - ``imu_in`` (NED)
     - ``imu_out`` (ENU)
   * - ``angular_velocity``
     - ``(1, 2, 3)``
     - ``(2, 1, -3)``
   * - ``linear_acceleration`` at rest
     - ``(0, 0, -9.81)``
     - ``(0, 0, 9.81)``

3. Launch file
--------------

``ned_to_enu.launch.xml`` converts the data of an IMU in the NED frame ``imu_link_ned``, on ``imu_ned`` and ``mag_ned``,
to its ENU frame ``imu_link``, on ``imu_enu`` and ``mag_enu``.
It publishes the static transform between both frames, and runs the node.

.. code-block:: console

   $ ros2 launch imu_transformer ned_to_enu.launch.xml

See :ref:`Known issues`: today the static transform fails to start.

.. _Known issues:

4. Known issues
---------------

* ``ned_to_enu.launch.xml`` passes the transform to ``static_transform_publisher`` with positional arguments, which it doesn't accept any more:
  it fails with ``error parsing command line arguments: Frame id must not be empty``, and no data is published.
  Publish the transform yourself, as in :doc:`tutorials`.
