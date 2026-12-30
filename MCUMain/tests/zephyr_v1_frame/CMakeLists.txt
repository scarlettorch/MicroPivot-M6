cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(m6_v1_frame)

if(NOT CONFIG_BOARD_QEMU_CORTEX_M3)
  message(FATAL_ERROR "Offline qemu_cortex_m3 test only")
endif()

set(m6 ${CMAKE_CURRENT_SOURCE_DIR}/../..)
set(comm ${m6}/../../mcu_comm/lib/mcu_comm)
set(vectors ${CMAKE_CURRENT_BINARY_DIR}/vectors.inc)
add_custom_command(
  OUTPUT ${vectors}
  COMMAND ${PYTHON_EXECUTABLE} -B ${CMAKE_CURRENT_SOURCE_DIR}/vectors.py ${vectors}
  DEPENDS vectors.py ${m6}/protocol_v1_wire.py
          ${m6}/../protocol/control-v1.schema.json
          ${m6}/../protocol/examples/control-v1.json
  VERBATIM
)
target_include_directories(app PRIVATE ${comm}/include ${comm}/src ${CMAKE_CURRENT_BINARY_DIR})
target_sources(app PRIVATE ${comm}/src/protocol.c src/main.c ${vectors})

set(kin ${m6}/../../digital_twin/c_kinematics)
target_include_directories(app PRIVATE ${kin}/include ${m6}/core ${m6}/model)
target_sources(app PRIVATE src/motion_test.c ${kin}/src/arm_kinematics.c
  ${m6}/core/roundtrip.c ${m6}/core/lift_codes.c ${m6}/core/workcell.c
  ${m6}/core/motion.c ${m6}/core/tool.c ${m6}/core/lift_control.c
  ${m6}/core/joint_program.c)
