#include "behaviortree_cpp_v3/bt_factory.h"
#include "nav2_controller/keep_last_path.hpp"

BT_REGISTER_NODES(factory)
{
  factory.registerNodeType<xiaoxin_navigation::KeepLastPath>("KeepLastPath");
}
