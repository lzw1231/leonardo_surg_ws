# ==============================================================================
# Leonardo Description
# ==============================================================================
cmake_minimum_required(VERSION 3.28)
project(leonardo_description)

# ==============================================================================
# Dependencies
# ==============================================================================

find_package(ament_cmake REQUIRED)

# ==============================================================================
# Install robot description resources
# ==============================================================================

install(
    DIRECTORY
        bringup
        endoscopic_camera_manipulator
        master_tool_manipulator
        patient_side_manipulator
        urdf
    DESTINATION
        share/${PROJECT_NAME}
)

# ==============================================================================
# Export package
# ==============================================================================

ament_package()
