# Test dynamic parameters
ament_add_gtest(test_dynamic_parameters
  test_dynamic_parameters.cpp
)
ament_target_dependencies(test_dynamic_parameters
  ${dependencies}
)
target_link_libraries(test_dynamic_parameters
  ${library_name}
)

ament_add_gtest(test_costmap_health_layer test_costmap_health_layer.cpp)
ament_target_dependencies(test_costmap_health_layer ${dependencies})
target_link_libraries(test_costmap_health_layer xiaoxin_costmap_health_layer)
