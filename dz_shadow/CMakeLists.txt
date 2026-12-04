cmake_minimum_required(VERSION 3.0.2)
project(dz_shadow)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
  nav_msgs
  v2x_msgs
  vehicle_msgs
  control_msgs
  ublox_msgs
  message_generation
)

catkin_python_setup()

add_message_files(
  FILES
  LeaderState.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS message_runtime rospy std_msgs nav_msgs v2x_msgs vehicle_msgs control_msgs ublox_msgs
)

catkin_install_python(PROGRAMS
  nodes/leader_tracker.py
  nodes/dz_decider.py
  nodes/spat_dz_trigger.py
  nodes/spat_sim_dz.py
  nodes/dz_signal_web.py
  nodes/fake_sensors.py
  scripts/check_models.py
  scripts/export_mlp_weights.py
  scripts/mark_stopline.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  # Pure-python unit tests (no roscore needed): leader selection / kinematics, yellow trigger -> P0,
  # 2.0 s fallback commit, phase sequencer.
  catkin_add_nosetests(test/test_core.py)
  # Integration test with fake sensor publishers (needs roscore; run with: rostest dz_shadow dz_shadow_fake.test)
  find_package(rostest REQUIRED)
  add_rostest(test/dz_shadow_fake.test)
endif()
