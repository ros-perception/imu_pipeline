imu_pipeline
============

``imu_pipeline`` has tools to process ``sensor_msgs/msg/Imu`` messages before other nodes use them.
The ``imu_pipeline`` package itself has no code: it depends on the packages below, to install them at once.

.. code-block:: console

   $ sudo apt install ros-rolling-imu-pipeline

.. toctree::
   :maxdepth: 2

   self
   Package information </standards>

Packages
--------

.. list-table::
   :header-rows: 1
   :widths: 30 70

   * - Package
     - Description
   * - `imu_transformer <https://docs.ros.org/en/rolling/p/imu_transformer/>`_
     - Transforms IMU and magnetometer data into another frame with tf2, for example from North-East-Down to East-North-Up axes.
   * - `imu_processors <https://docs.ros.org/en/rolling/p/imu_processors/>`_
     - Removes the bias of the gyroscope while the robot is stopped, and integrates the heading of robots that move on a plane.
