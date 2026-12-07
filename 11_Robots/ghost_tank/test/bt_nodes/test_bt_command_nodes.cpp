#include <string>
#include <vector>

#include "ghost_tank/tank_tree.hpp"
#include "ghost_tank_test/tank_test_fixture.hpp"
#include "gtest/gtest.h"

using ghost_tank_test::TankTestFixture;

class BTCommandNodeTest : public TankTestFixture
{
public:
  void SetUp() override
  {
    TankTestFixture::SetUp();
    factory_.registerNodeType<LoggingNode>("Logging");
    factory_.registerNodeType<ghost_tank::AutoDone>("AutoDone");
    factory_.registerNodeType<ghost_tank::BiteCmd>("BiteCmd");
    factory_.registerNodeType<ghost_tank::ClampCmd>("ClampCmd");
    factory_.registerNodeType<ghost_tank::ClimbCmd>("ClimbCmd");
    factory_.registerNodeType<ghost_tank::DescorerCmd>("DescorerCmd");
    factory_.registerNodeType<ghost_tank::AdjustSwitcherCmd>("AdjustSwitcherCmd");
    factory_.registerNodeType<ghost_tank::SorterCmd>("SorterCmd");
    factory_.registerNodeType<ghost_tank::AutoSortCmd>("AutoSortCmd");
    factory_.registerNodeType<ghost_tank::SwitcherCmd>("SwitcherCmd");
    factory_.registerNodeType<ghost_tank::LeftBlockerCmd>("LeftBlockerCmd");
    factory_.registerNodeType<ghost_tank::RightBlockerCmd>("RightBlockerCmd");
    factory_.registerNodeType<ghost_tank::LittleWillCmd>("LittleWillCmd");
    factory_.registerNodeType<ghost_tank::MatchLoadingCmd>("MatchLoadingCmd");
    factory_.registerNodeType<ghost_tank::ScoreBallCmd>("ScoreBallCmd");
    factory_.registerNodeType<ghost_tank::ArmPosCmd>("ArmPosCmd");
    factory_.registerNodeType<ghost_tank::LiftPosCmd>("LiftPosCmd");
    factory_.registerNodeType<ghost_tank::ScorePosCmd>("ScorePosCmd");
    factory_.registerNodeType<ghost_tank::OuttakeBallsCmd>("OuttakeBallsCmd");
    factory_.registerNodeType<ghost_tank::ShutoffNode>("ShutoffNode");
    factory_.registerNodeType<ghost_tank::IntakeCmd>("IntakeCmd");
    factory_.registerNodeType<ghost_tank::GoalRushCmd>("GoalRushCmd");
    factory_.registerNodeType<ghost_tank::SetColorTarget>("SetColorTarget");
    factory_.registerNodeType<ghost_tank::SetMirrored>("SetMirrored");
    factory_.registerNodeType<ghost_tank::ConveyorCmd>("ConveyorCmd");
  }

  BT::NodeStatus tickOnce(const std::string & body)
  {
    auto tree = createTree(body);
    return tree.tickExactlyOnce();
  }
};

struct BoolCmdCase
{
  std::string node;
  std::string port;
  std::string blackboard_key;
};

TEST_F(BTCommandNodeTest, BoolCommandNodesWriteBlackboard) {
  const std::vector<BoolCmdCase> cases = {
    {"ClampCmd", "clamp_closed", "clamp_closed"},
    {"BiteCmd", "bite_closed", "bite_closed"},
    {"SorterCmd", "sorter_active", "sorter_active"},
    {"AutoSortCmd", "active", "auto_sort_active"},
    {"SwitcherCmd", "switcher_active", "switcher_active"},
    {"LeftBlockerCmd", "left_blocker_active", "left_blocker_active"},
    {"RightBlockerCmd", "right_blocker_active", "right_blocker_active"},
    {"LittleWillCmd", "little_will_active", "little_will_active"},
    {"ScorePosCmd", "active", "score_pos_up"},
    {"MatchLoadingCmd", "up", "match_loading_up"},
    {"DescorerCmd", "up", "descorer_up"},
    {"SetColorTarget", "target_red", "target_red"},
    {"ConveyorCmd", "fwd", "conveyor_active"},
  };
  for (const auto & c : cases) {
    for (bool value : {true, false}) {
      std::string body = "<" + c.node + " " + c.port + "=\"" + (value ? "true" : "false") + "\"/>";
      EXPECT_EQ(tickOnce(body), BT::NodeStatus::SUCCESS) << body;
      EXPECT_EQ(bb<bool>(c.blackboard_key), value) << body;
    }
  }
}

TEST_F(BTCommandNodeTest, BoolCommandPortDefaults) {
  // Ports with declared defaults may be omitted from the XML.
  EXPECT_EQ(tickOnce("<ScorePosCmd/>"), BT::NodeStatus::SUCCESS);
  EXPECT_FALSE(bb<bool>("score_pos_up"));
  EXPECT_EQ(tickOnce("<MatchLoadingCmd/>"), BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(bb<bool>("match_loading_up"));
  EXPECT_EQ(tickOnce("<DescorerCmd/>"), BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(bb<bool>("descorer_up"));
}

TEST_F(BTCommandNodeTest, MissingRequiredInputThrows) {
  EXPECT_THROW(tickOnce("<ClampCmd/>"), std::exception);
  EXPECT_THROW(tickOnce("<ConveyorCmd/>"), std::exception);
}

struct IntCmdCase
{
  std::string node;
  std::string port;
  std::string blackboard_key;
  int min;
  int max;
};

TEST_F(BTCommandNodeTest, IntCommandNodesClampToRange) {
  const std::vector<IntCmdCase> cases = {
    {"AdjustSwitcherCmd", "direction", "switcher_direction", -1, 1},
    {"ScoreBallCmd", "direction", "score_ball_direction", -1, 1},
    {"OuttakeBallsCmd", "direction", "outtake_direction", -1, 1},
    {"ArmPosCmd", "stage", "arm_target_stage", 0, 2},
    {"LiftPosCmd", "stage", "lift_target_stage", 0, 4},
  };
  for (const auto & c : cases) {
    for (int value : {c.min - 5, c.min, c.max, c.max + 7}) {
      std::string body = "<" + c.node + " " + c.port + "=\"" + std::to_string(value) + "\"/>";
      EXPECT_EQ(tickOnce(body), BT::NodeStatus::SUCCESS) << body;
      EXPECT_EQ(bb<int>(c.blackboard_key), std::clamp(value, c.min, c.max)) << body;
    }
    // Port default is 0.
    EXPECT_EQ(tickOnce("<" + c.node + "/>"), BT::NodeStatus::SUCCESS);
    EXPECT_EQ(bb<int>(c.blackboard_key), 0) << c.node;
  }
}

TEST_F(BTCommandNodeTest, ClimbCmdWritesBothOutputs) {
  EXPECT_EQ(tickOnce("<ClimbCmd climb_extended=\"true\" shoot=\"true\"/>"), BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(bb<bool>("climb_extended"));
  EXPECT_TRUE(bb<bool>("shoot"));
  EXPECT_EQ(tickOnce("<ClimbCmd climb_extended=\"true\"/>"), BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(bb<bool>("climb_extended"));
  EXPECT_FALSE(bb<bool>("shoot"));
}

TEST_F(BTCommandNodeTest, GoalRushCmdWritesAllArms) {
  EXPECT_EQ(
    tickOnce(
      "<GoalRushCmd goal_rush_l_down=\"true\" goal_rush_r_down=\"false\" goal_rush_down=\"true\"/>"),
    BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(bb<bool>("goal_rush_l_down"));
  EXPECT_FALSE(bb<bool>("goal_rush_r_down"));
  EXPECT_TRUE(bb<bool>("goal_rush_down"));

  EXPECT_EQ(tickOnce("<GoalRushCmd/>"), BT::NodeStatus::SUCCESS);
  EXPECT_FALSE(bb<bool>("goal_rush_l_down"));
  EXPECT_FALSE(bb<bool>("goal_rush_r_down"));
  EXPECT_FALSE(bb<bool>("goal_rush_down"));
}

TEST_F(BTCommandNodeTest, IntakeCmdWritesFlags) {
  EXPECT_EQ(
    tickOnce("<IntakeCmd auto=\"true\" ground_intake=\"false\" store_ring=\"true\"/>"),
    BT::NodeStatus::SUCCESS);
  EXPECT_TRUE(bb<bool>("ring_detector_active"));
  EXPECT_FALSE(bb<bool>("ground_intake_active"));
  EXPECT_TRUE(bb<bool>("store_ring"));

  EXPECT_EQ(tickOnce("<IntakeCmd auto=\"false\" ground_intake=\"true\"/>"), BT::NodeStatus::SUCCESS);
  EXPECT_FALSE(bb<bool>("ring_detector_active"));
  EXPECT_TRUE(bb<bool>("ground_intake_active"));
  EXPECT_FALSE(bb<bool>("store_ring"));
}

TEST_F(BTCommandNodeTest, SetMirroredXorsWithOriginalSwitch) {
  for (bool og : {false, true}) {
    for (bool input : {false, true}) {
      blackboard_->set<bool>("og_mirrored", og);
      std::string body = std::string("<SetMirrored mirrored=\"") + (input ? "true" : "false") +
        "\"/>";
      EXPECT_EQ(tickOnce(body), BT::NodeStatus::SUCCESS);
      EXPECT_EQ(bb<bool>("mirrored"), og != input) << "og=" << og << " input=" << input;
      // Repeated ticks do not compound the flip.
      EXPECT_EQ(tickOnce(body), BT::NodeStatus::SUCCESS);
      EXPECT_EQ(bb<bool>("mirrored"), og != input);
    }
  }
}

TEST_F(BTCommandNodeTest, AutoDoneAlwaysFails) {
  EXPECT_EQ(tickOnce("<AutoDone/>"), BT::NodeStatus::FAILURE);
}

TEST_F(BTCommandNodeTest, LoggingSucceeds) {
  EXPECT_EQ(tickOnce("<Logging message=\"hello\"/>"), BT::NodeStatus::SUCCESS);
  EXPECT_THROW(tickOnce("<Logging/>"), std::exception);
}

TEST_F(BTCommandNodeTest, ShutoffNodeStopsDrive) {
  tank_model_ptr_->driveCommandTank(0.6, -0.4);
  expectDriveVoltages(0.6, -0.4);
  EXPECT_EQ(tickOnce("<ShutoffNode/>"), BT::NodeStatus::SUCCESS);
  expectDriveVoltages(0.0, 0.0);
}

TEST_F(BTCommandNodeTest, SequenceOfCommandsAppliesInOrder) {
  EXPECT_EQ(
    tickOnce(
      "<Sequence><ClampCmd clamp_closed=\"true\"/><ArmPosCmd stage=\"2\"/>"
      "<ClampCmd clamp_closed=\"false\"/></Sequence>"),
    BT::NodeStatus::SUCCESS);
  EXPECT_FALSE(bb<bool>("clamp_closed"));
  EXPECT_EQ(bb<int>("arm_target_stage"), 2);
}
