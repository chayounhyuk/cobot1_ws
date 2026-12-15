# M0609 실기 ROS 2 인터페이스

2026-12-14 15:08 KST · ROS 2 Jazzy · 도메인 30 · dsr01. 탐색 시점에 토픽 34개와 서비스 237개(두산 dsr_msgs2 136개), 별도 액션 조회에서 3개를 확인했다. 탐색 목록에는 구독 전용 명령 토픽과 ROS 내부 관리 서비스도 포함된다. 목록에 보이는 것만으로 데이터 수신이나 동작을 판정할 수 없다.

## PyQt에서 확인한 응답

실물 대기 중 자동·일반 모드, J3와 J5 약 90°, TCP XYZ 366.10 / 5.08 / 216.42 mm, 선속도 0.0 mm/s. [장비 화면](../presentation/2026-12-14/m0609-pose.png)과 [센서 화면](../presentation/2026-12-14/m0609-force.png)은 실제 응답을 읽은 PyQt 캡처다.

| 화면 | ROS 경로 (서비스 기준점 /dsr01/dsr_controller2) | 필드 | 목표 조회 주기 |
|---|---|---|---|
| 6축 골격 | /dsr01/dynamic_joint_states | joint_1~6 position, rad → ° | 발행 시 |
| 실기 판별 | system/get_robot_system | robot_system = 0 | 응답 후 750 ms |
| 상태 | system/get_robot_state | robot_state | 500 ms |
| 운전 모드 | system/get_robot_mode | robot_mode | 1 s |
| 일반·감속 | system/get_robot_speed_mode | speed_mode | 1 s |
| TCP | aux_control/get_current_posx | task_pos_info[0].data 앞 6개, 베이스 XYZ mm, ABC ° | 250 ms |
| 속도 | aux_control/get_current_velx | vel, 앞·뒤 3성분 각각의 크기 | 250 ms |
| 공구 | aux_control/get_tool_force | tool_force, 베이스 힘 N과 공구 모멘트 N·m | 250 ms |
| 관절 토크 | aux_control/get_joint_torque | jts, N·m | 500 ms |
| 외부 토크 | aux_control/get_external_torque | ext_torque, N·m | 500 ms |

[수집기](../scripts/robot_telemetry.py) → [브리지](../scripts/doosan-real-stop-bridge.py) → GET /api/doosan-real-stop/status → [PyQt](../desktop/hmi.py). 약 300 ms마다 조회한다. 개별 서비스 응답이 600 ms 이상 걸리거나 기존 표본이 조회 주기보다 650 ms 이상 오래되면 해당 값을 숨긴다. 실기 판별 응답이 2초 이상 지연되면 8개 조회값을 숨긴다. 관절은 500 ms 기준을 별도로 사용한다. 시간은 브리지 기준이며 드라이버 내부 캐시의 측정 시각은 확인할 수 없다.

## 오류와 검증 범위

- /dsr01/error, /dsr01/robot_disconnection 발행자는 dsr_controller2로 확인했다. RobotError의 level, group, code, msg1~3을 읽고 최근 20건을 메모리에 보관한다. 충돌 관련 코드 9011, 7060, 7067은 최근 이벤트로 표시한다. 오류 이력이 비어 있어도 정상으로 판정하지 않는다.
- 상태 5·9는 안전 정지, 6은 비상정지다. 운전 모드 0·1 이외의 값은 설치된 헤더와 서비스 설명이 달라 원시 코드로 표시한다. 별도 도메인 89에서 상태 6, 오류 9011, TCP 응답 지연과 복구를 확인했다. 실물 비상정지나 충돌을 유발하지 않았다.
- 실기 공정의 시작·일시정지·재개를 담당할 팀 프로그램의 인터페이스는 확인되지 않았다. 현재 공정 버튼은 모의 주문에만 적용된다. 실기 Quick Stop 요청과 컨트롤러의 비상정지 상태는 별도로 표시한다. 실기 이동 중의 갱신 지연과 외부 프로그램의 후속 명령 차단은 미검증이다.

## 발견된 액션

```text
/dsr01/motion/movej_h2r [dsr_msgs2/action/MovejH2r]
/dsr01/motion/movel_h2r [dsr_msgs2/action/MovelH2r]
/rg6_controller [control_msgs/action/GripperCommand]
```

## 토픽

```text
/clicked_point [geometry_msgs/msg/PointStamped]
/diagnostics [diagnostic_msgs/msg/DiagnosticArray]
/dsr01/controller_manager/activity [controller_manager_msgs/msg/ControllerManagerActivity]
/dsr01/controller_manager/introspection_data/full [pal_statistics_msgs/msg/Statistics]
/dsr01/controller_manager/introspection_data/names [pal_statistics_msgs/msg/StatisticsNames]
/dsr01/controller_manager/introspection_data/values [pal_statistics_msgs/msg/StatisticsValues]
/dsr01/controller_manager/statistics/full [pal_statistics_msgs/msg/Statistics]
/dsr01/controller_manager/statistics/names [pal_statistics_msgs/msg/StatisticsNames]
/dsr01/controller_manager/statistics/values [pal_statistics_msgs/msg/StatisticsValues]
/dsr01/dsr_controller2/alter_motion_stream [dsr_msgs2/msg/AlterMotionStream]
/dsr01/dsr_controller2/servoj_rt_stream [dsr_msgs2/msg/ServojRtStream]
/dsr01/dsr_controller2/servoj_stream [dsr_msgs2/msg/ServojStream]
/dsr01/dsr_controller2/servol_rt_stream [dsr_msgs2/msg/ServolRtStream]
/dsr01/dsr_controller2/servol_stream [dsr_msgs2/msg/ServolStream]
/dsr01/dsr_controller2/speedj_rt_stream [dsr_msgs2/msg/SpeedjRtStream]
/dsr01/dsr_controller2/speedj_stream [dsr_msgs2/msg/SpeedjStream]
/dsr01/dsr_controller2/speedl_rt_stream [dsr_msgs2/msg/SpeedlRtStream]
/dsr01/dsr_controller2/speedl_stream [dsr_msgs2/msg/SpeedlStream]
/dsr01/dsr_controller2/torque_rt_stream [dsr_msgs2/msg/TorqueRtStream]
/dsr01/dsr_controller2/transition_event [lifecycle_msgs/msg/TransitionEvent]
/dsr01/dynamic_joint_states [control_msgs/msg/DynamicJointState]
/dsr01/error [dsr_msgs2/msg/RobotError]
/dsr01/gripper_joint_states [sensor_msgs/msg/JointState]
/dsr01/joint_state_broadcaster/transition_event [lifecycle_msgs/msg/TransitionEvent]
/dsr01/joint_states [sensor_msgs/msg/JointState]
/dsr01/robot_description [std_msgs/msg/String]
/dsr01/robot_disconnection [dsr_msgs2/msg/RobotDisconnection]
/initialpose [geometry_msgs/msg/PoseWithCovarianceStamped]
/move_base_simple/goal [geometry_msgs/msg/PoseStamped]
/onrobot_joint_states [sensor_msgs/msg/JointState]
/parameter_events [rcl_interfaces/msg/ParameterEvent]
/rosout [rcl_interfaces/msg/Log]
/tf [tf2_msgs/msg/TFMessage]
/tf_static [tf2_msgs/msg/TFMessage]
```

## 서비스와 응답 필드

설치된 dsr_msgs2/srv 정의에서 응답 필드를 추출했다. 다른 패키지는 타입만 표기했다.

| 서비스 | 타입 | 응답 필드 |
|---|---|---|
| `/dsr01/OnRobotRGControllerServer/describe_parameters` | `rcl_interfaces/srv/DescribeParameters` |  |
| `/dsr01/OnRobotRGControllerServer/get_parameter_types` | `rcl_interfaces/srv/GetParameterTypes` |  |
| `/dsr01/OnRobotRGControllerServer/get_parameters` | `rcl_interfaces/srv/GetParameters` |  |
| `/dsr01/OnRobotRGControllerServer/get_type_description` | `type_description_interfaces/srv/GetTypeDescription` |  |
| `/dsr01/OnRobotRGControllerServer/list_parameters` | `rcl_interfaces/srv/ListParameters` |  |
| `/dsr01/OnRobotRGControllerServer/set_parameters` | `rcl_interfaces/srv/SetParameters` |  |
| `/dsr01/OnRobotRGControllerServer/set_parameters_atomically` | `rcl_interfaces/srv/SetParametersAtomically` |  |
| `/dsr01/controller_manager/cleanup_controller` | `controller_manager_msgs/srv/CleanupController` |  |
| `/dsr01/controller_manager/configure_controller` | `controller_manager_msgs/srv/ConfigureController` |  |
| `/dsr01/controller_manager/describe_parameters` | `rcl_interfaces/srv/DescribeParameters` |  |
| `/dsr01/controller_manager/get_logger_levels` | `rcl_interfaces/srv/GetLoggerLevels` |  |
| `/dsr01/controller_manager/get_parameter_types` | `rcl_interfaces/srv/GetParameterTypes` |  |
| `/dsr01/controller_manager/get_parameters` | `rcl_interfaces/srv/GetParameters` |  |
| `/dsr01/controller_manager/get_type_description` | `type_description_interfaces/srv/GetTypeDescription` |  |
| `/dsr01/controller_manager/list_controller_types` | `controller_manager_msgs/srv/ListControllerTypes` |  |
| `/dsr01/controller_manager/list_controllers` | `controller_manager_msgs/srv/ListControllers` |  |
| `/dsr01/controller_manager/list_hardware_components` | `controller_manager_msgs/srv/ListHardwareComponents` |  |
| `/dsr01/controller_manager/list_hardware_interfaces` | `controller_manager_msgs/srv/ListHardwareInterfaces` |  |
| `/dsr01/controller_manager/list_parameters` | `rcl_interfaces/srv/ListParameters` |  |
| `/dsr01/controller_manager/load_controller` | `controller_manager_msgs/srv/LoadController` |  |
| `/dsr01/controller_manager/reload_controller_libraries` | `controller_manager_msgs/srv/ReloadControllerLibraries` |  |
| `/dsr01/controller_manager/set_hardware_component_state` | `controller_manager_msgs/srv/SetHardwareComponentState` |  |
| `/dsr01/controller_manager/set_logger_levels` | `rcl_interfaces/srv/SetLoggerLevels` |  |
| `/dsr01/controller_manager/set_parameters` | `rcl_interfaces/srv/SetParameters` |  |
| `/dsr01/controller_manager/set_parameters_atomically` | `rcl_interfaces/srv/SetParametersAtomically` |  |
| `/dsr01/controller_manager/switch_controller` | `controller_manager_msgs/srv/SwitchController` |  |
| `/dsr01/controller_manager/unload_controller` | `controller_manager_msgs/srv/UnloadController` |  |
| `/dsr01/dsr_controller2/aux_control/get_control_mode` | `dsr_msgs2/srv/GetControlMode` | int8 control_mode, boolean success |
| `/dsr01/dsr_controller2/aux_control/get_control_space` | `dsr_msgs2/srv/GetControlSpace` | int8 space, boolean success |
| `/dsr01/dsr_controller2/aux_control/get_current_posj` | `dsr_msgs2/srv/GetCurrentPosj` | double[6] pos, boolean success |
| `/dsr01/dsr_controller2/aux_control/get_current_posx` | `dsr_msgs2/srv/GetCurrentPosx` | sequence<std_msgs/Float64MultiArray> task_pos_info, boolean success |
| `/dsr01/dsr_controller2/aux_control/get_current_rotm` | `dsr_msgs2/srv/GetCurrentRotm` | sequence<std_msgs/Float64MultiArray> rot_matrix, boolean success |
| `/dsr01/dsr_controller2/aux_control/get_current_solution_space` | `dsr_msgs2/srv/GetCurrentSolutionSpace` | int8 sol_space, boolean success |
| `/dsr01/dsr_controller2/aux_control/get_current_tool_flange_posx` | `dsr_msgs2/srv/GetCurrentToolFlangePosx` | double[6] pos, boolean success |
| `/dsr01/dsr_controller2/aux_control/get_current_velj` | `dsr_msgs2/srv/GetCurrentVelj` | double[6] joint_speed, boolean success |
| `/dsr01/dsr_controller2/aux_control/get_current_velx` | `dsr_msgs2/srv/GetCurrentVelx` | double[6] vel, boolean success |
| `/dsr01/dsr_controller2/aux_control/get_desired_posj` | `dsr_msgs2/srv/GetDesiredPosj` | double[6] pos, boolean success |
| `/dsr01/dsr_controller2/aux_control/get_desired_posx` | `dsr_msgs2/srv/GetDesiredPosx` | double[6] pos, boolean success |
| `/dsr01/dsr_controller2/aux_control/get_desired_velj` | `dsr_msgs2/srv/GetDesiredVelj` | double[6] joint_vel, boolean success |
| `/dsr01/dsr_controller2/aux_control/get_desired_velx` | `dsr_msgs2/srv/GetDesiredVelx` | double[6] vel, boolean success |
| `/dsr01/dsr_controller2/aux_control/get_external_torque` | `dsr_msgs2/srv/GetExternalTorque` | double[6] ext_torque, boolean success |
| `/dsr01/dsr_controller2/aux_control/get_joint_torque` | `dsr_msgs2/srv/GetJointTorque` | double[6] jts, boolean success |
| `/dsr01/dsr_controller2/aux_control/get_orientation_error` | `dsr_msgs2/srv/GetOrientationError` | float ori_error, boolean success |
| `/dsr01/dsr_controller2/aux_control/get_robot_link_info` | `dsr_msgs2/srv/GetRobotLinkInfo` | float[6] d, float[6] a, float[6] alpha, float[6] theta, float[6] offset, float gradient, float rotation, boolean success |
| `/dsr01/dsr_controller2/aux_control/get_solution_space` | `dsr_msgs2/srv/GetSolutionSpace` | int8 sol_space, boolean success |
| `/dsr01/dsr_controller2/aux_control/get_tool_force` | `dsr_msgs2/srv/GetToolForce` | double[6] tool_force, boolean success |
| `/dsr01/dsr_controller2/describe_parameters` | `rcl_interfaces/srv/DescribeParameters` |  |
| `/dsr01/dsr_controller2/drl/drl_pause` | `dsr_msgs2/srv/DrlPause` | boolean success |
| `/dsr01/dsr_controller2/drl/drl_resume` | `dsr_msgs2/srv/DrlResume` | boolean success |
| `/dsr01/dsr_controller2/drl/drl_start` | `dsr_msgs2/srv/DrlStart` | boolean success |
| `/dsr01/dsr_controller2/drl/drl_stop` | `dsr_msgs2/srv/DrlStop` | boolean success |
| `/dsr01/dsr_controller2/drl/get_drl_state` | `dsr_msgs2/srv/GetDrlState` | int8 drl_state, boolean success |
| `/dsr01/dsr_controller2/force/align_axis1` | `dsr_msgs2/srv/AlignAxis1` | boolean success |
| `/dsr01/dsr_controller2/force/align_axis2` | `dsr_msgs2/srv/AlignAxis2` | boolean success |
| `/dsr01/dsr_controller2/force/calc_coord` | `dsr_msgs2/srv/CalcCoord` | double[6] conv_posx, boolean success |
| `/dsr01/dsr_controller2/force/check_force_condition` | `dsr_msgs2/srv/CheckForceCondition` | boolean success |
| `/dsr01/dsr_controller2/force/check_orientation_condition1` | `dsr_msgs2/srv/CheckOrientationCondition1` | boolean success |
| `/dsr01/dsr_controller2/force/check_orientation_condition2` | `dsr_msgs2/srv/CheckOrientationCondition2` | boolean success |
| `/dsr01/dsr_controller2/force/check_position_condition` | `dsr_msgs2/srv/CheckPositionCondition` | boolean success |
| `/dsr01/dsr_controller2/force/coord_transform` | `dsr_msgs2/srv/CoordTransform` | double[6] conv_posx, boolean success |
| `/dsr01/dsr_controller2/force/get_user_cart_coord` | `dsr_msgs2/srv/GetUserCartCoord` | double[6] conv_posx, int8 ref, boolean success |
| `/dsr01/dsr_controller2/force/get_workpiece_weight` | `dsr_msgs2/srv/GetWorkpieceWeight` | float weight, boolean success |
| `/dsr01/dsr_controller2/force/is_done_bolt_tightening` | `dsr_msgs2/srv/IsDoneBoltTightening` | boolean success |
| `/dsr01/dsr_controller2/force/overwrite_user_cart_coord` | `dsr_msgs2/srv/OverwriteUserCartCoord` | int8 id, boolean success |
| `/dsr01/dsr_controller2/force/parallel_axis1` | `dsr_msgs2/srv/ParallelAxis1` | boolean success |
| `/dsr01/dsr_controller2/force/parallel_axis2` | `dsr_msgs2/srv/ParallelAxis2` | boolean success |
| `/dsr01/dsr_controller2/force/release_compliance_ctrl` | `dsr_msgs2/srv/ReleaseComplianceCtrl` | boolean success |
| `/dsr01/dsr_controller2/force/release_force` | `dsr_msgs2/srv/ReleaseForce` | boolean success |
| `/dsr01/dsr_controller2/force/reset_workpiece_weight` | `dsr_msgs2/srv/ResetWorkpieceWeight` | boolean success |
| `/dsr01/dsr_controller2/force/set_desired_force` | `dsr_msgs2/srv/SetDesiredForce` | boolean success |
| `/dsr01/dsr_controller2/force/set_stiffnessx` | `dsr_msgs2/srv/SetStiffnessx` | boolean success |
| `/dsr01/dsr_controller2/force/set_user_cart_coord1` | `dsr_msgs2/srv/SetUserCartCoord1` | int8 id, boolean success |
| `/dsr01/dsr_controller2/force/set_user_cart_coord2` | `dsr_msgs2/srv/SetUserCartCoord2` | int8 id, boolean success |
| `/dsr01/dsr_controller2/force/set_user_cart_coord3` | `dsr_msgs2/srv/SetUserCartCoord3` | int8 id, boolean success |
| `/dsr01/dsr_controller2/force/task_compliance_ctrl` | `dsr_msgs2/srv/TaskComplianceCtrl` | boolean success |
| `/dsr01/dsr_controller2/get_logger_levels` | `rcl_interfaces/srv/GetLoggerLevels` |  |
| `/dsr01/dsr_controller2/get_parameter_types` | `rcl_interfaces/srv/GetParameterTypes` |  |
| `/dsr01/dsr_controller2/get_parameters` | `rcl_interfaces/srv/GetParameters` |  |
| `/dsr01/dsr_controller2/get_type_description` | `type_description_interfaces/srv/GetTypeDescription` |  |
| `/dsr01/dsr_controller2/io/get_ctrl_box_analog_input` | `dsr_msgs2/srv/GetCtrlBoxAnalogInput` | double value, boolean success |
| `/dsr01/dsr_controller2/io/get_ctrl_box_digital_input` | `dsr_msgs2/srv/GetCtrlBoxDigitalInput` | int8 value, boolean success |
| `/dsr01/dsr_controller2/io/get_ctrl_box_digital_output` | `dsr_msgs2/srv/GetCtrlBoxDigitalOutput` | int8 value, boolean success |
| `/dsr01/dsr_controller2/io/get_tool_digital_input` | `dsr_msgs2/srv/GetToolDigitalInput` | int8 value, boolean success |
| `/dsr01/dsr_controller2/io/get_tool_digital_output` | `dsr_msgs2/srv/GetToolDigitalOutput` | int8 value, boolean success |
| `/dsr01/dsr_controller2/io/set_ctrl_box_analog_input_type` | `dsr_msgs2/srv/SetCtrlBoxAnalogInputType` | boolean success |
| `/dsr01/dsr_controller2/io/set_ctrl_box_analog_output` | `dsr_msgs2/srv/SetCtrlBoxAnalogOutput` | boolean success |
| `/dsr01/dsr_controller2/io/set_ctrl_box_analog_output_type` | `dsr_msgs2/srv/SetCtrlBoxAnalogOutputType` | boolean success |
| `/dsr01/dsr_controller2/io/set_ctrl_box_digital_output` | `dsr_msgs2/srv/SetCtrlBoxDigitalOutput` | boolean success |
| `/dsr01/dsr_controller2/io/set_tool_digital_output` | `dsr_msgs2/srv/SetToolDigitalOutput` | boolean success |
| `/dsr01/dsr_controller2/list_parameters` | `rcl_interfaces/srv/ListParameters` |  |
| `/dsr01/dsr_controller2/modbus/config_create_modbus` | `dsr_msgs2/srv/ConfigCreateModbus` | boolean success |
| `/dsr01/dsr_controller2/modbus/config_delete_modbus` | `dsr_msgs2/srv/ConfigDeleteModbus` | boolean success |
| `/dsr01/dsr_controller2/modbus/get_modbus_input` | `dsr_msgs2/srv/GetModbusInput` | int32 value, boolean success |
| `/dsr01/dsr_controller2/modbus/set_modbus_output` | `dsr_msgs2/srv/SetModbusOutput` | boolean success |
| `/dsr01/dsr_controller2/motion/alter_motion` | `dsr_msgs2/srv/AlterMotion` | boolean success |
| `/dsr01/dsr_controller2/motion/change_operation_speed` | `dsr_msgs2/srv/ChangeOperationSpeed` | boolean success |
| `/dsr01/dsr_controller2/motion/check_motion` | `dsr_msgs2/srv/CheckMotion` | int8 status, boolean success |
| `/dsr01/dsr_controller2/motion/disable_alter_motion` | `dsr_msgs2/srv/DisableAlterMotion` | boolean success |
| `/dsr01/dsr_controller2/motion/enable_alter_motion` | `dsr_msgs2/srv/EnableAlterMotion` | boolean success |
| `/dsr01/dsr_controller2/motion/fkin` | `dsr_msgs2/srv/Fkin` | double[6] conv_posx, boolean success |
| `/dsr01/dsr_controller2/motion/ikin` | `dsr_msgs2/srv/Ikin` | double[6] conv_posj, boolean success |
| `/dsr01/dsr_controller2/motion/jog` | `dsr_msgs2/srv/Jog` | boolean success |
| `/dsr01/dsr_controller2/motion/jog_multi` | `dsr_msgs2/srv/JogMulti` | boolean success |
| `/dsr01/dsr_controller2/motion/move_blending` | `dsr_msgs2/srv/MoveBlending` | boolean success |
| `/dsr01/dsr_controller2/motion/move_circle` | `dsr_msgs2/srv/MoveCircle` | boolean success |
| `/dsr01/dsr_controller2/motion/move_home` | `dsr_msgs2/srv/MoveHome` | int8 res, boolean success |
| `/dsr01/dsr_controller2/motion/move_joint` | `dsr_msgs2/srv/MoveJoint` | boolean success |
| `/dsr01/dsr_controller2/motion/move_jointx` | `dsr_msgs2/srv/MoveJointx` | boolean success |
| `/dsr01/dsr_controller2/motion/move_line` | `dsr_msgs2/srv/MoveLine` | boolean success |
| `/dsr01/dsr_controller2/motion/move_pause` | `dsr_msgs2/srv/MovePause` | boolean success |
| `/dsr01/dsr_controller2/motion/move_periodic` | `dsr_msgs2/srv/MovePeriodic` | boolean success |
| `/dsr01/dsr_controller2/motion/move_resume` | `dsr_msgs2/srv/MoveResume` | boolean success |
| `/dsr01/dsr_controller2/motion/move_spiral` | `dsr_msgs2/srv/MoveSpiral` | boolean success |
| `/dsr01/dsr_controller2/motion/move_spline_joint` | `dsr_msgs2/srv/MoveSplineJoint` | boolean success |
| `/dsr01/dsr_controller2/motion/move_spline_task` | `dsr_msgs2/srv/MoveSplineTask` | boolean success |
| `/dsr01/dsr_controller2/motion/move_stop` | `dsr_msgs2/srv/MoveStop` | boolean success |
| `/dsr01/dsr_controller2/motion/move_wait` | `dsr_msgs2/srv/MoveWait` | boolean success |
| `/dsr01/dsr_controller2/motion/set_ref_coord` | `dsr_msgs2/srv/SetRefCoord` | boolean success |
| `/dsr01/dsr_controller2/motion/set_singular_handling_force` | `dsr_msgs2/srv/SetSingularHandlingForce` | boolean success |
| `/dsr01/dsr_controller2/motion/set_singularity_handling` | `dsr_msgs2/srv/SetSingularityHandling` | boolean success |
| `/dsr01/dsr_controller2/motion/trans` | `dsr_msgs2/srv/Trans` | double[6] trans_pos, boolean success |
| `/dsr01/dsr_controller2/plc/get_input_register_bit` | `dsr_msgs2/srv/GetInputRegisterBit` | boolean success, int32 value |
| `/dsr01/dsr_controller2/plc/get_input_register_float` | `dsr_msgs2/srv/GetInputRegisterFloat` | boolean success, double value |
| `/dsr01/dsr_controller2/plc/get_input_register_int` | `dsr_msgs2/srv/GetInputRegisterInt` | boolean success, int32 value |
| `/dsr01/dsr_controller2/plc/get_output_register_bit` | `dsr_msgs2/srv/GetOutputRegisterBit` | boolean success, int32 value |
| `/dsr01/dsr_controller2/plc/get_output_register_float` | `dsr_msgs2/srv/GetOutputRegisterFloat` | boolean success, double value |
| `/dsr01/dsr_controller2/plc/get_output_register_int` | `dsr_msgs2/srv/GetOutputRegisterInt` | boolean success, int32 value |
| `/dsr01/dsr_controller2/plc/set_output_register_bit` | `dsr_msgs2/srv/SetOutputRegisterBit` | boolean success |
| `/dsr01/dsr_controller2/plc/set_output_register_float` | `dsr_msgs2/srv/SetOutputRegisterFloat` | boolean success |
| `/dsr01/dsr_controller2/plc/set_output_register_int` | `dsr_msgs2/srv/SetOutputRegisterInt` | boolean success |
| `/dsr01/dsr_controller2/realtime/connect_rt_control` | `dsr_msgs2/srv/ConnectRtControl` | boolean success |
| `/dsr01/dsr_controller2/realtime/disconnect_rt_control` | `dsr_msgs2/srv/DisconnectRtControl` | boolean success |
| `/dsr01/dsr_controller2/realtime/get_rt_control_input_data_list` | `dsr_msgs2/srv/GetRtControlInputDataList` | boolean success, string data |
| `/dsr01/dsr_controller2/realtime/get_rt_control_input_version_list` | `dsr_msgs2/srv/GetRtControlInputVersionList` | boolean success, string version |
| `/dsr01/dsr_controller2/realtime/get_rt_control_output_data_list` | `dsr_msgs2/srv/GetRtControlOutputDataList` | boolean success, string data |
| `/dsr01/dsr_controller2/realtime/get_rt_control_output_version_list` | `dsr_msgs2/srv/GetRtControlOutputVersionList` | boolean success, string version |
| `/dsr01/dsr_controller2/realtime/read_data_rt` | `dsr_msgs2/srv/ReadDataRt` | dsr_msgs2/RobotStateRt data |
| `/dsr01/dsr_controller2/realtime/set_accj_rt` | `dsr_msgs2/srv/SetAccjRt` | boolean success |
| `/dsr01/dsr_controller2/realtime/set_accx_rt` | `dsr_msgs2/srv/SetAccxRt` | boolean success |
| `/dsr01/dsr_controller2/realtime/set_rt_control_input` | `dsr_msgs2/srv/SetRtControlInput` | boolean success |
| `/dsr01/dsr_controller2/realtime/set_rt_control_output` | `dsr_msgs2/srv/SetRtControlOutput` | boolean success |
| `/dsr01/dsr_controller2/realtime/set_velj_rt` | `dsr_msgs2/srv/SetVeljRt` | boolean success |
| `/dsr01/dsr_controller2/realtime/set_velx_rt` | `dsr_msgs2/srv/SetVelxRt` | boolean success |
| `/dsr01/dsr_controller2/realtime/start_rt_control` | `dsr_msgs2/srv/StartRtControl` | boolean success |
| `/dsr01/dsr_controller2/realtime/stop_rt_control` | `dsr_msgs2/srv/StopRtControl` | boolean success |
| `/dsr01/dsr_controller2/realtime/write_data_rt` | `dsr_msgs2/srv/WriteDataRt` | boolean success |
| `/dsr01/dsr_controller2/set_logger_levels` | `rcl_interfaces/srv/SetLoggerLevels` |  |
| `/dsr01/dsr_controller2/set_parameters` | `rcl_interfaces/srv/SetParameters` |  |
| `/dsr01/dsr_controller2/set_parameters_atomically` | `rcl_interfaces/srv/SetParametersAtomically` |  |
| `/dsr01/dsr_controller2/system/change_collision_sensitivity` | `dsr_msgs2/srv/ChangeCollisionSensitivity` | boolean success |
| `/dsr01/dsr_controller2/system/get_current_pose` | `dsr_msgs2/srv/GetCurrentPose` | double[6] pos, boolean success |
| `/dsr01/dsr_controller2/system/get_last_alarm` | `dsr_msgs2/srv/GetLastAlarm` | dsr_msgs2/LogAlarm log_alarm, boolean success |
| `/dsr01/dsr_controller2/system/get_robot_mode` | `dsr_msgs2/srv/GetRobotMode` | int8 robot_mode, boolean success |
| `/dsr01/dsr_controller2/system/get_robot_speed_mode` | `dsr_msgs2/srv/GetRobotSpeedMode` | int8 speed_mode, boolean success |
| `/dsr01/dsr_controller2/system/get_robot_state` | `dsr_msgs2/srv/GetRobotState` | int8 robot_state, boolean success |
| `/dsr01/dsr_controller2/system/get_robot_system` | `dsr_msgs2/srv/GetRobotSystem` | int8 robot_system, boolean success |
| `/dsr01/dsr_controller2/system/servo_off` | `dsr_msgs2/srv/ServoOff` | boolean success |
| `/dsr01/dsr_controller2/system/set_robot_control` | `dsr_msgs2/srv/SetRobotControl` | boolean success |
| `/dsr01/dsr_controller2/system/set_robot_mode` | `dsr_msgs2/srv/SetRobotMode` | boolean success |
| `/dsr01/dsr_controller2/system/set_robot_speed_mode` | `dsr_msgs2/srv/SetRobotSpeedMode` | boolean success |
| `/dsr01/dsr_controller2/system/set_robot_system` | `dsr_msgs2/srv/SetRobotSystem` | boolean success |
| `/dsr01/dsr_controller2/system/set_safe_stop_reset_type` | `dsr_msgs2/srv/SetSafeStopResetType` | boolean success |
| `/dsr01/dsr_controller2/system/set_safety_mode` | `dsr_msgs2/srv/SetSafetyMode` | boolean success |
| `/dsr01/dsr_controller2/tcp/config_create_tcp` | `dsr_msgs2/srv/ConfigCreateTcp` | boolean success |
| `/dsr01/dsr_controller2/tcp/config_delete_tcp` | `dsr_msgs2/srv/ConfigDeleteTcp` | boolean success |
| `/dsr01/dsr_controller2/tcp/get_current_tcp` | `dsr_msgs2/srv/GetCurrentTcp` | string info, boolean success |
| `/dsr01/dsr_controller2/tcp/set_current_tcp` | `dsr_msgs2/srv/SetCurrentTcp` | boolean success |
| `/dsr01/dsr_controller2/tool/config_create_tool` | `dsr_msgs2/srv/ConfigCreateTool` | boolean success |
| `/dsr01/dsr_controller2/tool/config_delete_tool` | `dsr_msgs2/srv/ConfigDeleteTool` | boolean success |
| `/dsr01/dsr_controller2/tool/get_current_tool` | `dsr_msgs2/srv/GetCurrentTool` | string info, boolean success |
| `/dsr01/dsr_controller2/tool/set_current_tool` | `dsr_msgs2/srv/SetCurrentTool` | boolean success |
| `/dsr01/dsr_controller2/tool/set_tool_shape` | `dsr_msgs2/srv/SetToolShape` | boolean success |
| `/dsr01/gripper_joint_state_publisher/describe_parameters` | `rcl_interfaces/srv/DescribeParameters` |  |
| `/dsr01/gripper_joint_state_publisher/get_parameter_types` | `rcl_interfaces/srv/GetParameterTypes` |  |
| `/dsr01/gripper_joint_state_publisher/get_parameters` | `rcl_interfaces/srv/GetParameters` |  |
| `/dsr01/gripper_joint_state_publisher/get_type_description` | `type_description_interfaces/srv/GetTypeDescription` |  |
| `/dsr01/gripper_joint_state_publisher/list_parameters` | `rcl_interfaces/srv/ListParameters` |  |
| `/dsr01/gripper_joint_state_publisher/set_parameters` | `rcl_interfaces/srv/SetParameters` |  |
| `/dsr01/gripper_joint_state_publisher/set_parameters_atomically` | `rcl_interfaces/srv/SetParametersAtomically` |  |
| `/dsr01/joint_state_broadcaster/describe_parameters` | `rcl_interfaces/srv/DescribeParameters` |  |
| `/dsr01/joint_state_broadcaster/get_logger_levels` | `rcl_interfaces/srv/GetLoggerLevels` |  |
| `/dsr01/joint_state_broadcaster/get_parameter_types` | `rcl_interfaces/srv/GetParameterTypes` |  |
| `/dsr01/joint_state_broadcaster/get_parameters` | `rcl_interfaces/srv/GetParameters` |  |
| `/dsr01/joint_state_broadcaster/get_type_description` | `type_description_interfaces/srv/GetTypeDescription` |  |
| `/dsr01/joint_state_broadcaster/list_parameters` | `rcl_interfaces/srv/ListParameters` |  |
| `/dsr01/joint_state_broadcaster/set_logger_levels` | `rcl_interfaces/srv/SetLoggerLevels` |  |
| `/dsr01/joint_state_broadcaster/set_parameters` | `rcl_interfaces/srv/SetParameters` |  |
| `/dsr01/joint_state_broadcaster/set_parameters_atomically` | `rcl_interfaces/srv/SetParametersAtomically` |  |
| `/dsr01/joint_state_publisher/describe_parameters` | `rcl_interfaces/srv/DescribeParameters` |  |
| `/dsr01/joint_state_publisher/get_parameter_types` | `rcl_interfaces/srv/GetParameterTypes` |  |
| `/dsr01/joint_state_publisher/get_parameters` | `rcl_interfaces/srv/GetParameters` |  |
| `/dsr01/joint_state_publisher/get_type_description` | `type_description_interfaces/srv/GetTypeDescription` |  |
| `/dsr01/joint_state_publisher/list_parameters` | `rcl_interfaces/srv/ListParameters` |  |
| `/dsr01/joint_state_publisher/set_parameters` | `rcl_interfaces/srv/SetParameters` |  |
| `/dsr01/joint_state_publisher/set_parameters_atomically` | `rcl_interfaces/srv/SetParametersAtomically` |  |
| `/dsr01/m0609/describe_parameters` | `rcl_interfaces/srv/DescribeParameters` |  |
| `/dsr01/m0609/get_logger_levels` | `rcl_interfaces/srv/GetLoggerLevels` |  |
| `/dsr01/m0609/get_parameter_types` | `rcl_interfaces/srv/GetParameterTypes` |  |
| `/dsr01/m0609/get_parameters` | `rcl_interfaces/srv/GetParameters` |  |
| `/dsr01/m0609/get_type_description` | `type_description_interfaces/srv/GetTypeDescription` |  |
| `/dsr01/m0609/list_parameters` | `rcl_interfaces/srv/ListParameters` |  |
| `/dsr01/m0609/set_logger_levels` | `rcl_interfaces/srv/SetLoggerLevels` |  |
| `/dsr01/m0609/set_parameters` | `rcl_interfaces/srv/SetParameters` |  |
| `/dsr01/m0609/set_parameters_atomically` | `rcl_interfaces/srv/SetParametersAtomically` |  |
| `/dsr01/robot_state_publisher/describe_parameters` | `rcl_interfaces/srv/DescribeParameters` |  |
| `/dsr01/robot_state_publisher/get_parameter_types` | `rcl_interfaces/srv/GetParameterTypes` |  |
| `/dsr01/robot_state_publisher/get_parameters` | `rcl_interfaces/srv/GetParameters` |  |
| `/dsr01/robot_state_publisher/get_type_description` | `type_description_interfaces/srv/GetTypeDescription` |  |
| `/dsr01/robot_state_publisher/list_parameters` | `rcl_interfaces/srv/ListParameters` |  |
| `/dsr01/robot_state_publisher/set_parameters` | `rcl_interfaces/srv/SetParameters` |  |
| `/dsr01/robot_state_publisher/set_parameters_atomically` | `rcl_interfaces/srv/SetParametersAtomically` |  |
| `/dsr01/rviz2/describe_parameters` | `rcl_interfaces/srv/DescribeParameters` |  |
| `/dsr01/rviz2/get_parameter_types` | `rcl_interfaces/srv/GetParameterTypes` |  |
| `/dsr01/rviz2/get_parameters` | `rcl_interfaces/srv/GetParameters` |  |
| `/dsr01/rviz2/get_type_description` | `type_description_interfaces/srv/GetTypeDescription` |  |
| `/dsr01/rviz2/list_parameters` | `rcl_interfaces/srv/ListParameters` |  |
| `/dsr01/rviz2/reset_time` | `std_srvs/srv/Empty` |  |
| `/dsr01/rviz2/set_parameters` | `rcl_interfaces/srv/SetParameters` |  |
| `/dsr01/rviz2/set_parameters_atomically` | `rcl_interfaces/srv/SetParametersAtomically` |  |
| `/dsr01/static_transform_publisher/describe_parameters` | `rcl_interfaces/srv/DescribeParameters` |  |
| `/dsr01/static_transform_publisher/get_parameter_types` | `rcl_interfaces/srv/GetParameterTypes` |  |
| `/dsr01/static_transform_publisher/get_parameters` | `rcl_interfaces/srv/GetParameters` |  |
| `/dsr01/static_transform_publisher/get_type_description` | `type_description_interfaces/srv/GetTypeDescription` |  |
| `/dsr01/static_transform_publisher/list_parameters` | `rcl_interfaces/srv/ListParameters` |  |
| `/dsr01/static_transform_publisher/set_parameters` | `rcl_interfaces/srv/SetParameters` |  |
| `/dsr01/static_transform_publisher/set_parameters_atomically` | `rcl_interfaces/srv/SetParametersAtomically` |  |
| `/dsr01/transform_listener_impl_611cf0736ad0/get_type_description` | `type_description_interfaces/srv/GetTypeDescription` |  |
| `/onrobot/pose` | `onrobot_rg_msgs/srv/GripperPose` |  |
| `/onrobot/restartPower` | `std_srvs/srv/Trigger` |  |
| `/onrobot/sendCommand` | `onrobot_rg_msgs/srv/SetCommand` |  |
| `/robot_kitchen_real_stop/describe_parameters` | `rcl_interfaces/srv/DescribeParameters` |  |
| `/robot_kitchen_real_stop/get_parameter_types` | `rcl_interfaces/srv/GetParameterTypes` |  |
| `/robot_kitchen_real_stop/get_parameters` | `rcl_interfaces/srv/GetParameters` |  |
| `/robot_kitchen_real_stop/get_type_description` | `type_description_interfaces/srv/GetTypeDescription` |  |
| `/robot_kitchen_real_stop/list_parameters` | `rcl_interfaces/srv/ListParameters` |  |
| `/robot_kitchen_real_stop/set_parameters` | `rcl_interfaces/srv/SetParameters` |  |
| `/robot_kitchen_real_stop/set_parameters_atomically` | `rcl_interfaces/srv/SetParametersAtomically` |  |

## 추가 실시간 데이터 정의

RobotStateRt.msg에 정의된 필드다. 이번 연결에서 실시간 채널을 가동하거나 ReadDataRt를 호출하지 않았다.

```text
float64 time_stamp
float64[6] actual_joint_position
float64[6] actual_joint_position_abs
float64[6] actual_joint_velocity
float64[6] actual_joint_velocity_abs
float64[6] actual_tcp_position
float64[6] actual_tcp_velocity
float64[6] actual_flange_position
float64[6] actual_flange_velocity
float64[6] actual_motor_torque
float64[6] actual_joint_torque
float64[6] raw_joint_torque
float64[6] raw_force_torque
float64[6] external_joint_torque
float64[6] external_tcp_force
float64[6] target_joint_position
float64[6] target_joint_velocity
float64[6] target_joint_acceleration
float64[6] target_motor_torque
float64[6] target_tcp_position
float64[6] target_tcp_velocity
std_msgs/Float64MultiArray[] jacobian_matrix
float64[6] gravity_torque
std_msgs/Float64MultiArray[] coriolis_matrix
std_msgs/Float64MultiArray[] mass_matrix
uint16 solution_space
float64 singularity
float64 operation_speed_rate
float64[6] joint_temperature
uint16 controller_digital_input
uint16 controller_digital_output
uint8[2] controller_analog_input_type
float64[2] controller_analog_input
uint8[2] controller_analog_output_type
float64[2] controller_analog_output
uint8 flange_digital_input
uint8 flange_digital_output
float64[4] flange_analog_input
uint8[2] external_encoder_strobe_count
uint16[2] external_encoder_count
float64[6] goal_joint_position
float64[6] goal_tcp_position
uint8 robot_mode
uint8 robot_state
uint16 control_mode
uint8[256] reserved
```
