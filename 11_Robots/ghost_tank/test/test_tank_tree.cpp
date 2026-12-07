#include <filesystem>
#include <fstream>
#include <string>

#include "ghost_tank/tank_tree.hpp"
#include "ghost_tank_test/tank_test_fixture.hpp"
#include "gtest/gtest.h"

using ghost_tank_test::TankTestFixture;

class TankTreeTest : public TankTestFixture
{
public:
  std::string writeTree(const std::string & name, const std::string & body)
  {
    auto path = std::filesystem::temp_directory_path() /
      ("ghost_tank_test_" + std::to_string(::getpid()) + "_" + name + ".xml");
    std::ofstream file(path);
    file << "<root BTCPP_format=\"4\" main_tree_to_execute=\"Main\"><BehaviorTree ID=\"Main\">" <<
      body << "</BehaviorTree></root>";
    file.close();
    written_.push_back(path);
    return path.string();
  }

  void TearDown() override
  {
    for (const auto & p : written_) {
      std::filesystem::remove(p);
    }
  }

  std::unique_ptr<ghost_tank::TankTree> makeTree(const std::string & path)
  {
    auto tree = std::make_unique<ghost_tank::TankTree>(path);
    tree->set_variable("node_ptr", node_ptr_);
    tree->set_variable("rhi_ptr", rhi_ptr_);
    tree->set_variable("tank_model_ptr", tank_model_ptr_);
    tree->set_variable<double>("auton_time_elapsed", 0.0);
    tree->set_variable<bool>("mirrored", false);
    return tree;
  }

  std::vector<std::filesystem::path> written_;
};

TEST_F(TankTreeTest, BlackboardVariables) {
  ghost_tank::TankTree tree("unused.xml");
  tree.set_variable<int>("answer", 42);
  EXPECT_EQ(tree.get_variable<int>("answer"), 42);
  int value = 0;
  EXPECT_TRUE(tree.get_variable("answer", value));
  EXPECT_EQ(value, 42);
  EXPECT_FALSE(tree.get_variable("missing", value));
}

TEST_F(TankTreeTest, LoadsAndTicksRegisteredNodes) {
  auto tree = makeTree(
    writeTree(
      "sequence",
      "<Sequence><ClampCmd clamp_closed=\"true\"/><LiftPosCmd stage=\"9\"/>"
      "<SetMirrored mirrored=\"true\"/></Sequence>"));
  tree->set_variable<bool>("og_mirrored", false);
  tree->init_tree();
  tree->tick_tree();
  EXPECT_TRUE(tree->get_variable<bool>("clamp_closed"));
  EXPECT_EQ(tree->get_variable<int>("lift_target_stage"), 4);
  EXPECT_TRUE(tree->get_variable<bool>("mirrored"));
}

TEST_F(TankTreeTest, SetPathSwitchesTree) {
  auto tree = makeTree(writeTree("first", "<ArmPosCmd stage=\"1\"/>"));
  tree->set_path(writeTree("second", "<ArmPosCmd stage=\"2\"/>"));
  tree->init_tree();
  tree->tick_tree();
  EXPECT_EQ(tree->get_variable<int>("arm_target_stage"), 2);
}

TEST_F(TankTreeTest, UnknownNodeThrows) {
  auto tree = makeTree(writeTree("unknown", "<NotARealNode/>"));
  EXPECT_THROW(tree->init_tree(), std::exception);
}

TEST_F(TankTreeTest, MissingFileThrows) {
  auto tree = makeTree("/nonexistent/ghost_tank_tree.xml");
  EXPECT_THROW(tree->init_tree(), std::exception);
}

// BUG: TankTree::init_tree registers IntakeCmd under the "IsHanging" ID, so any tree using
// IsHanging with its real ports (test_duration, threshold) fails to load. (The real IsHanging
// class is abstract - it lacks an onHalted() override - so it cannot be registered as-is.)
TEST_F(TankTreeTest, DISABLED_IsHangingRegisteredAsIsHangingNode) {
  auto tree = makeTree(writeTree("hanging", "<IsHanging test_duration=\"1.0\" threshold=\"0.5\"/>"));
  EXPECT_NO_THROW(tree->init_tree());
}
