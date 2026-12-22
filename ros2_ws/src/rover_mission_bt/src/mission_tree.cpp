#include <behaviortree_cpp_v3/bt_factory.h>

#include <exception>
#include <string>

namespace
{
using Leaf = int (*)(const char * id, const char * name);
thread_local std::string last_error;
}

extern "C"
{
BT::Tree * rover_mission_tree_create(
  const char * xml_path, Leaf leaf, const char * const * conditions, const char * const * actions)
{
  try {
    BT::BehaviorTreeFactory factory;
    const auto tick = [leaf](BT::TreeNode & node) {
      const int result = leaf(node.registrationName().c_str(), node.name().c_str());
      if (result < 0) {
        throw BT::RuntimeError("Mission leaf failed: ", node.name());
      }
      return result ? BT::NodeStatus::SUCCESS : BT::NodeStatus::FAILURE;
    };
    for (auto id = conditions; *id; ++id) {
      factory.registerSimpleCondition(*id, tick);
    }
    for (auto id = actions; *id; ++id) {
      factory.registerSimpleAction(*id, tick);
    }
    return new BT::Tree(factory.createTreeFromFile(xml_path));
  } catch (const std::exception & error) {
    last_error = error.what();
    return nullptr;
  }
}

int rover_mission_tree_tick(BT::Tree * tree)
{
  try {
    return tree->tickRoot() == BT::NodeStatus::SUCCESS ? 1 : 0;
  } catch (const std::exception & error) {
    last_error = error.what();
    return -1;
  }
}

const char * rover_mission_tree_error()
{
  return last_error.c_str();
}

void rover_mission_tree_destroy(BT::Tree * tree)
{
  delete tree;
}
}
