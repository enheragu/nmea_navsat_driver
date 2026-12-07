nmea_navsat_driver testing
==========================

Unit tests (``test/unit``)
--------------------------

Plain ``unittest`` tests of the parser, the ROS driver (``RosNMEADriver`` with
faked parameters and publishers), the serial node and the NTRIP client (against
a caster on localhost). They need no ROS master,
no rostest and no serial port; ``nmea_test_utils.py`` puts this checkout's
``src/`` first on ``sys.path``, so they test the working copy.

* In a catkin workspace (registered with ``catkin_add_nosetests``)::

    catkin_make run_tests && catkin_test_results build/test_results

* In a network-isolated ROS Noetic container, without a workspace::

    docker build -t nmea-navsat-driver-test test/unit   # once, needs network
    test/unit/run_docker.sh [unittest targets, e.g. test_parser.TestZda]

* On a machine with ROS Noetic, nmea_msgs and pyserial::

    cd test/unit && python3 -m unittest -v

Upstream tester (not built)
---------------------------

``test_driver.py`` plays pre-recorded GNSS logs (``logs/``) through a virtual
serial port or TCP server into the launch files and checks the messages the
driver publishes. It needs ``catkin_virtualenv`` (for PyVirtualSerialPorts,
``requirements.txt``), so this fork's ``CMakeLists.txt`` does not register it.

* ``config_launch.yaml`` defines which launch files are called, which
  interface they use and which messages are in scope.
* ``config_log.yaml`` defines which logs are played in which mode and at which
  speed, which messages are expected in which quantity and the bounds of their
  fields: these decide whether the test passes. It also defines the
  parameters passed to the launch files.
* ``config_tester.yaml`` holds the general settings of the tester.
