cmake_minimum_required(VERSION 3.8)
project(spider_robot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

install(PROGRAMS
  scripts/spider_gait.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME spider_gait
)
install(PROGRAMS
  scripts/spider_gait_backup.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME spider_gait_backup
)
install(PROGRAMS
  scripts/odom_tf_broadcaster.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME odom_tf_broadcaster
)
install(
  DIRECTORY urdf meshes rviz scripts
  DESTINATION share/${PROJECT_NAME}/
)


ament_package()
