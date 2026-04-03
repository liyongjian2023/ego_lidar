add_executable(run_mapping_online run_mapping_online.cc)
target_link_libraries(run_mapping_online
        ${PROJECT_NAME} gflags
        )
add_executable(run_mapping_offline run_mapping_offline.cc)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    # Work around old Boost headers using PTHREAD_STACK_MIN in a preprocessor
    # expression, which breaks when glibc exposes it as a dynamic value.
    target_compile_definitions(run_mapping_offline PRIVATE PTHREAD_STACK_MIN=16384)
endif()
target_link_libraries(run_mapping_offline
        ${PROJECT_NAME} gflags
        )
