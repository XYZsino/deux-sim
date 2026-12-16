cmake_minimum_required(VERSION 3.8)
project(deux_sim_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME} "srv/SubmitPlan.srv" "srv/Grasp.srv" "srv/Tool.srv"
  "action/RunSimSkill.action"
  "srv/SolveIK.srv" "srv/PlanMotion.srv" "srv/ExecuteTrajectory.srv"
  "srv/MoveToPose.srv" "srv/CloseGripper.srv" "srv/LocalizeObject.srv"
  "srv/ObserveShelf.srv" "srv/NavigateTo.srv" "srv/MoveWrist.srv" "srv/SetGripper.srv" "srv/MoveJoints.srv"
  "srv/GetCctv.srv" "srv/SyncSkillList.srv" "srv/GetPlan.srv"
  DEPENDENCIES geometry_msgs trajectory_msgs sensor_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
