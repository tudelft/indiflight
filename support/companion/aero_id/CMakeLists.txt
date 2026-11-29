# Packages aero_id (pure Python + numpy) for the companion. Nothing is compiled: the build directory gets
# the package, the self test and the scripts, so the cross-compiler container can deploy it like bbstream:
#   docker run -v rootfs:/rootfs --mount type=bind,src=./,dst=/package --env-file=./remote.env \
#     aarch64-linux-gnu-cross --processes=8 --clean-build --deploy=/home/pi --wd=support/companion/aero_id
# -> ~/aero_id/build-aarch64-linux-gnu/ on the Pi (needs python3-numpy there).
# Native:  mkdir build && cd build && cmake .. && make && make test
cmake_minimum_required (VERSION 3.18)
project(aero_id)

set(SRC ${CMAKE_SOURCE_DIR})
set(OUT ${CMAKE_BINARY_DIR})

# copied on every `make`, so the deployed package always matches the sources
add_custom_target(aero_id_package ALL
    COMMAND ${CMAKE_COMMAND} -E remove_directory ${OUT}/aero_id
    COMMAND ${CMAKE_COMMAND} -E copy_directory ${SRC}/aero_id ${OUT}/aero_id
    COMMAND ${CMAKE_COMMAND} -E remove_directory ${OUT}/aero_id/__pycache__
    COMMAND ${CMAKE_COMMAND} -E copy ${SRC}/selftest.py ${SRC}/README.md ${OUT}/
    COMMENT "Copying the aero_id package to ${OUT}")

file(COPY ${SRC}/scripts/aero_id.sh ${SRC}/scripts/live.sh DESTINATION ${OUT}
     FILE_PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE WORLD_READ WORLD_EXECUTE)

enable_testing()
add_test(NAME aero_id_selftest COMMAND python3 ${OUT}/selftest.py)
set_tests_properties(aero_id_selftest PROPERTIES TIMEOUT 600)
