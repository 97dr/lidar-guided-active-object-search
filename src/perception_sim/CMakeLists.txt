cmake_minimum_required(VERSION 3.8)
project(perception_sim)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(DIRECTORY config launch worlds models maps DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/check_sim.py scripts/target_observer scripts/residential_navigator scripts/residential_active_search DESTINATION lib/${PROJECT_NAME})
ament_package()
