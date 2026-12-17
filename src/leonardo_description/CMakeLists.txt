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
        urdf
        ft3215_description
        master_side_assembly_description
        patient_side_assembly_description

    DESTINATION
        share/${PROJECT_NAME}
)

# ==============================================================================
# Export package
# ==============================================================================

ament_package()
