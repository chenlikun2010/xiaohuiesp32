# For more information about build system see
# https://docs.espressif.com/projects/esp-idf/en/latest/api-guides/build-system.html
# The following five lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.16)

set(PROJECT_VER "2.3.14")

# Add this line to disable the specific warning
add_compile_options(-Wno-missing-field-initializers)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(xiaohui)

# Default `ninja` / IDE Build does not run `idf.py merge-bin`.
# Keep build/merged-binary.bin in sync after each successful app image build.
idf_build_get_property(python PYTHON)
add_custom_command(
    TARGET gen_project_binary
    POST_BUILD
    COMMAND ${python} -m esptool --chip ${IDF_TARGET}
            merge-bin -o "${CMAKE_BINARY_DIR}/merged-binary.bin" @flash_args
    WORKING_DIRECTORY ${CMAKE_BINARY_DIR}
    COMMENT "Updating merged-binary.bin"
    VERBATIM
)

