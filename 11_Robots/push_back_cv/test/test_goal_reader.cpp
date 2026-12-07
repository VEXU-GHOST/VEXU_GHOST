#include <set>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "push_back_cv/goal_reader.hpp"

using push_back_cv::msg::FieldBlock;
using push_back_cv::msg::GoalState;
using namespace push_back_cv::goal_reader;

namespace
{

FieldBlock makeBlock(double x, double y, double z, bool is_red)
{
  FieldBlock b;
  b.x = x;
  b.y = y;
  b.z = z;
  b.is_red = is_red;
  return b;
}

GoalRegion makeRegion(
  const std::string & id, double x_min, double x_max, double y_min, double y_max,
  double z_min, double z_max, GoalLogic logic = GoalLogic::None)
{
  GoalRegion g;
  g.id = id;
  g.x_min = x_min;
  g.x_max = x_max;
  g.y_min = y_min;
  g.y_max = y_max;
  g.z_min = z_min;
  g.z_max = z_max;
  g.goal_logic = logic;
  return g;
}

const GoalState * findGoal(const std::vector<GoalState> & states, const std::string & id)
{
  for (const auto & s : states) {
    if (s.id == id) {
      return &s;
    }
  }
  return nullptr;
}

const GoalRegion UNIT_BOX = makeRegion("unit", 0.0, 1.0, 0.0, 1.0, 0.0, 1.0);

}  // namespace

TEST(TestGoalReaderGeometry, inPrismInsideAndOnBoundary) {
  EXPECT_TRUE(inPrism(makeBlock(0.5, 0.5, 0.5, true), UNIT_BOX));
  EXPECT_TRUE(inPrism(makeBlock(0.0, 0.0, 0.0, true), UNIT_BOX));
  EXPECT_TRUE(inPrism(makeBlock(1.0, 1.0, 1.0, true), UNIT_BOX));
}

TEST(TestGoalReaderGeometry, inPrismOutsideEachAxis) {
  EXPECT_FALSE(inPrism(makeBlock(-0.01, 0.5, 0.5, true), UNIT_BOX));
  EXPECT_FALSE(inPrism(makeBlock(1.01, 0.5, 0.5, true), UNIT_BOX));
  EXPECT_FALSE(inPrism(makeBlock(0.5, -0.01, 0.5, true), UNIT_BOX));
  EXPECT_FALSE(inPrism(makeBlock(0.5, 1.01, 0.5, true), UNIT_BOX));
  EXPECT_FALSE(inPrism(makeBlock(0.5, 0.5, -0.01, true), UNIT_BOX));
  EXPECT_FALSE(inPrism(makeBlock(0.5, 0.5, 1.01, true), UNIT_BOX));
}

TEST(TestGoalReaderGeometry, distSqToCenter) {
  EXPECT_DOUBLE_EQ(distSqToCenter(makeBlock(0.5, 0.5, 0.5, true), UNIT_BOX), 0.0);
  EXPECT_DOUBLE_EQ(distSqToCenter(makeBlock(1.5, 0.5, 0.5, true), UNIT_BOX), 1.0);
  EXPECT_DOUBLE_EQ(distSqToCenter(makeBlock(0.0, 0.0, 0.0, true), UNIT_BOX), 0.75);
  const GoalRegion offset = makeRegion("offset", 2.0, 4.0, -1.0, 1.0, 0.0, 0.0);
  EXPECT_DOUBLE_EQ(distSqToCenter(makeBlock(0.0, 3.0, 4.0, false), offset), 9.0 + 9.0 + 16.0);
}

TEST(TestGoalReaderControl, colorOf) {
  EXPECT_EQ(colorOf(makeBlock(0, 0, 0, true)), CONTROL_RED);
  EXPECT_EQ(colorOf(makeBlock(0, 0, 0, false)), CONTROL_BLUE);
}

TEST(TestGoalReaderControl, extremeYEmptyIsNone) {
  EXPECT_EQ(controlFromExtremeY({}, true), CONTROL_NONE);
  EXPECT_EQ(controlFromExtremeY({}, false), CONTROL_NONE);
}

TEST(TestGoalReaderControl, extremeYPicksOutermostBlock) {
  const FieldBlock red_low = makeBlock(0, 0.1, 0, true);
  const FieldBlock blue_mid = makeBlock(0, 0.5, 0, false);
  const FieldBlock blue_high = makeBlock(0, 0.9, 0, false);
  const std::vector<const FieldBlock *> blocks{&blue_mid, &red_low, &blue_high};
  EXPECT_EQ(controlFromExtremeY(blocks, true), CONTROL_RED);
  EXPECT_EQ(controlFromExtremeY(blocks, false), CONTROL_BLUE);
}

TEST(TestGoalReaderControl, extremeYTieKeepsFirstBlock) {
  const FieldBlock red = makeBlock(0, 0.5, 0, true);
  const FieldBlock blue = makeBlock(0, 0.5, 0, false);
  EXPECT_EQ(controlFromExtremeY({&red, &blue}, true), CONTROL_RED);
  EXPECT_EQ(controlFromExtremeY({&blue, &red}, false), CONTROL_BLUE);
}

TEST(TestGoalReaderControl, makeGoalStateCopiesFields) {
  const GoalState gs = makeGoalState("g", 3, 4, CONTROL_BLUE);
  EXPECT_EQ(gs.id, "g");
  EXPECT_EQ(gs.red_count, 3u);
  EXPECT_EQ(gs.blue_count, 4u);
  EXPECT_EQ(gs.control, CONTROL_BLUE);
}

TEST(TestGoalReaderParse, parsesAllLogicKinds) {
  const auto goals = parseGoals(
    YAML::Load(
      R"(
goals:
  - {id: a, x_min: 0, x_max: 1, y_min: 2, y_max: 3, z_min: 4, z_max: 5, goal_logic: min_y}
  - {id: b, x_min: 0, x_max: 1, y_min: 0, y_max: 1, z_min: 0, z_max: 1, goal_logic: max_y}
  - {id: c, x_min: 0, x_max: 1, y_min: 0, y_max: 1, z_min: 0, z_max: 1, goal_logic: both,
     publish_ids: [c1, c2]}
  - {id: d, x_min: 0, x_max: 1, y_min: 0, y_max: 1, z_min: 0, z_max: 1, goal_logic: none}
  - {id: e, x_min: 0, x_max: 1, y_min: 0, y_max: 1, z_min: 0, z_max: 1}
)"));
  ASSERT_EQ(goals.size(), 5u);
  EXPECT_EQ(goals[0].id, "a");
  EXPECT_DOUBLE_EQ(goals[0].x_min, 0.0);
  EXPECT_DOUBLE_EQ(goals[0].x_max, 1.0);
  EXPECT_DOUBLE_EQ(goals[0].y_min, 2.0);
  EXPECT_DOUBLE_EQ(goals[0].y_max, 3.0);
  EXPECT_DOUBLE_EQ(goals[0].z_min, 4.0);
  EXPECT_DOUBLE_EQ(goals[0].z_max, 5.0);
  EXPECT_EQ(goals[0].goal_logic, GoalLogic::MinY);
  EXPECT_EQ(goals[1].goal_logic, GoalLogic::MaxY);
  EXPECT_EQ(goals[2].goal_logic, GoalLogic::Both);
  EXPECT_EQ(goals[2].publish_ids, (std::vector<std::string>{"c1", "c2"}));
  EXPECT_EQ(goals[3].goal_logic, GoalLogic::None);
  EXPECT_EQ(goals[4].goal_logic, GoalLogic::None);
  EXPECT_TRUE(goals[0].publish_ids.empty());
}

TEST(TestGoalReaderParse, unknownLogicFallsBackToNone) {
  const auto goals = parseGoals(
    YAML::Load(
      "goals: [{id: a, x_min: 0, x_max: 1, y_min: 0, y_max: 1, z_min: 0, z_max: 1, "
      "goal_logic: minY}]"));
  ASSERT_EQ(goals.size(), 1u);
  EXPECT_EQ(goals[0].goal_logic, GoalLogic::None);
}

TEST(TestGoalReaderParse, missingGoalsKeyThrows) {
  EXPECT_THROW(parseGoals(YAML::Load("regions: []")), std::runtime_error);
}

TEST(TestGoalReaderParse, bothRequiresExactlyTwoPublishIds) {
  const std::string base =
    "goals: [{id: c, x_min: 0, x_max: 1, y_min: 0, y_max: 1, z_min: 0, z_max: 1, "
    "goal_logic: both";
  EXPECT_THROW(parseGoals(YAML::Load(base + "}]")), std::runtime_error);
  EXPECT_THROW(parseGoals(YAML::Load(base + ", publish_ids: [c1]}]")), std::runtime_error);
  EXPECT_THROW(
    parseGoals(YAML::Load(base + ", publish_ids: [c1, c2, c3]}]")), std::runtime_error);
  EXPECT_NO_THROW(parseGoals(YAML::Load(base + ", publish_ids: [c1, c2]}]")));
}

TEST(TestGoalReaderParse, missingOrBadBoundThrows) {
  EXPECT_THROW(
    parseGoals(YAML::Load("goals: [{id: a, x_min: 0, x_max: 1, y_min: 0, y_max: 1, z_min: 0}]")),
    YAML::Exception);
  EXPECT_THROW(
    parseGoals(
      YAML::Load(
        "goals: [{id: a, x_min: abc, x_max: 1, y_min: 0, y_max: 1, z_min: 0, z_max: 1}]")),
    YAML::Exception);
}

TEST(TestGoalReaderParse, loadMissingFileThrows) {
  EXPECT_THROW(loadGoals("/nonexistent/goal_regions.yaml"), YAML::BadFile);
}

TEST(TestGoalReaderParse, shippedConfigIsWellFormed) {
  const auto goals = loadGoals(GOAL_REGIONS_YAML);
  ASSERT_EQ(goals.size(), 6u);
  const std::vector<std::string> expected_ids{
    "long_goal_1_side_1", "long_goal_1_side_2", "long_goal_2_side_1", "long_goal_2_side_2",
    "center_goal_high", "center_goal_low"};
  const std::vector<GoalLogic> expected_logic{
    GoalLogic::MinY, GoalLogic::MaxY, GoalLogic::MinY, GoalLogic::MaxY,
    GoalLogic::Both, GoalLogic::Both};
  for (size_t i = 0; i < goals.size(); ++i) {
    SCOPED_TRACE(goals[i].id);
    EXPECT_EQ(goals[i].id, expected_ids[i]);
    EXPECT_EQ(goals[i].goal_logic, expected_logic[i]);
    EXPECT_LT(goals[i].x_min, goals[i].x_max);
    EXPECT_LT(goals[i].y_min, goals[i].y_max);
    EXPECT_LT(goals[i].z_min, goals[i].z_max);
  }
  EXPECT_EQ(
    goals[4].publish_ids,
    (std::vector<std::string>{"center_goal_high_side_1", "center_goal_high_side_2"}));
  EXPECT_EQ(
    goals[5].publish_ids,
    (std::vector<std::string>{"center_goal_low_side_1", "center_goal_low_side_2"}));
}

TEST(TestGoalReaderCompute, noGoalsProducesNoStates) {
  EXPECT_TRUE(computeGoalStates({makeBlock(0, 0, 0, true)}, {}).empty());
}

TEST(TestGoalReaderCompute, emptyGoalsReportZeroCountsAndNoControl) {
  std::vector<GoalRegion> goals{
    makeRegion("a", 0, 1, 0, 1, 0, 1, GoalLogic::MinY),
    makeRegion("b", 2, 3, 0, 1, 0, 1, GoalLogic::None)};
  const auto states = computeGoalStates({}, goals);
  ASSERT_EQ(states.size(), 2u);
  for (const auto & s : states) {
    EXPECT_EQ(s.red_count, 0u);
    EXPECT_EQ(s.blue_count, 0u);
    EXPECT_EQ(s.control, CONTROL_NONE);
  }
  EXPECT_EQ(states[0].id, "a");
  EXPECT_EQ(states[1].id, "b");
}

TEST(TestGoalReaderCompute, countsAndControlPerLogic) {
  GoalRegion both = makeRegion("both", 0, 1, 0, 1, 0, 1, GoalLogic::Both);
  both.publish_ids = {"both_lo", "both_hi"};
  std::vector<GoalRegion> goals{
    makeRegion("min", 0, 1, 10, 11, 0, 1, GoalLogic::MinY),
    makeRegion("max", 0, 1, 20, 21, 0, 1, GoalLogic::MaxY),
    both,
    makeRegion("none", 0, 1, 30, 31, 0, 1, GoalLogic::None)};

  const std::vector<FieldBlock> blocks{
    // "min": blue is outermost on -y
    makeBlock(0.5, 10.1, 0.5, false), makeBlock(0.5, 10.5, 0.5, true),
    makeBlock(0.5, 10.9, 0.5, true),
    // "max": red is outermost on +y
    makeBlock(0.5, 20.2, 0.5, false), makeBlock(0.5, 20.8, 0.5, true),
    // "both": red at min y, blue at max y
    makeBlock(0.5, 0.1, 0.5, true), makeBlock(0.5, 0.9, 0.5, false),
    makeBlock(0.5, 0.5, 0.5, false),
    // "none": counts only
    makeBlock(0.5, 30.5, 0.5, true),
    // outside every region
    makeBlock(5.0, 5.0, 5.0, true)};

  const auto states = computeGoalStates(blocks, goals);
  ASSERT_EQ(states.size(), 5u);
  EXPECT_EQ(states[0].id, "min");
  EXPECT_EQ(states[1].id, "max");
  EXPECT_EQ(states[2].id, "both_lo");
  EXPECT_EQ(states[3].id, "both_hi");
  EXPECT_EQ(states[4].id, "none");

  EXPECT_EQ(states[0].red_count, 2u);
  EXPECT_EQ(states[0].blue_count, 1u);
  EXPECT_EQ(states[0].control, CONTROL_BLUE);

  EXPECT_EQ(states[1].red_count, 1u);
  EXPECT_EQ(states[1].blue_count, 1u);
  EXPECT_EQ(states[1].control, CONTROL_RED);

  for (size_t i : {2u, 3u}) {
    EXPECT_EQ(states[i].red_count, 1u);
    EXPECT_EQ(states[i].blue_count, 2u);
  }
  EXPECT_EQ(states[2].control, CONTROL_RED);
  EXPECT_EQ(states[3].control, CONTROL_BLUE);

  EXPECT_EQ(states[4].red_count, 1u);
  EXPECT_EQ(states[4].blue_count, 0u);
  EXPECT_EQ(states[4].control, CONTROL_NONE);
}

TEST(TestGoalReaderCompute, overlappingRegionsAssignBlockToNearestCenterOnly) {
  std::vector<GoalRegion> goals{
    makeRegion("left", 0.0, 2.0, 0, 1, 0, 1, GoalLogic::MinY),
    makeRegion("right", 1.0, 3.0, 0, 1, 0, 1, GoalLogic::MinY)};
  // Both blocks are inside the overlap x in [1, 2]; centers are x=1 and x=2.
  const auto states = computeGoalStates(
    {makeBlock(1.2, 0.5, 0.5, true), makeBlock(1.8, 0.5, 0.5, false)}, goals);
  ASSERT_EQ(states.size(), 2u);
  EXPECT_EQ(states[0].red_count, 1u);
  EXPECT_EQ(states[0].blue_count, 0u);
  EXPECT_EQ(states[0].control, CONTROL_RED);
  EXPECT_EQ(states[1].red_count, 0u);
  EXPECT_EQ(states[1].blue_count, 1u);
  EXPECT_EQ(states[1].control, CONTROL_BLUE);
}

TEST(TestGoalReaderCompute, equidistantOverlapGoesToFirstRegion) {
  std::vector<GoalRegion> goals{
    makeRegion("first", 0, 1, 0, 1, 0, 1),
    makeRegion("second", 0, 1, 0, 1, 0, 1)};
  const auto states = computeGoalStates({makeBlock(0.5, 0.5, 0.5, true)}, goals);
  ASSERT_EQ(states.size(), 2u);
  EXPECT_EQ(states[0].red_count, 1u);
  EXPECT_EQ(states[1].red_count, 0u);
}

TEST(TestGoalReaderCompute, shippedConfigSampleField) {
  const auto goals = loadGoals(GOAL_REGIONS_YAML);
  const std::vector<FieldBlock> blocks{
    // long goal 1, side 1 (x ~3.0, y 1.178..1.660): red is outermost on -y
    makeBlock(3.0, 1.20, 0.40, true), makeBlock(3.0, 1.40, 0.40, false),
    makeBlock(3.0, 1.60, 0.40, false),
    // long goal 1, side 2 (y 1.998..2.478): blue is outermost on +y
    makeBlock(3.0, 2.10, 0.40, true), makeBlock(3.0, 2.45, 0.40, false),
    // long goal 2, side 2: single red
    makeBlock(0.64, 2.2, 0.40, true),
    // center goal high (z 0.1875..0.3125): blue at min y, red at max y
    makeBlock(1.8, 1.60, 0.25, false), makeBlock(1.8, 2.05, 0.25, true),
    // center goal low (z 0.0125..0.1375): single blue
    makeBlock(1.8, 1.8, 0.07, false),
    // on the floor between goals
    makeBlock(1.0, 1.0, 0.0, true), makeBlock(3.0, 1.8, 0.40, true)};

  const auto states = computeGoalStates(blocks, goals);
  ASSERT_EQ(states.size(), 8u);
  std::set<std::string> ids;
  for (const auto & s : states) {
    ids.insert(s.id);
  }
  EXPECT_EQ(ids.size(), 8u);

  const GoalState * g = findGoal(states, "long_goal_1_side_1");
  ASSERT_NE(g, nullptr);
  EXPECT_EQ(g->red_count, 1u);
  EXPECT_EQ(g->blue_count, 2u);
  EXPECT_EQ(g->control, CONTROL_RED);

  g = findGoal(states, "long_goal_1_side_2");
  ASSERT_NE(g, nullptr);
  EXPECT_EQ(g->red_count, 1u);
  EXPECT_EQ(g->blue_count, 1u);
  EXPECT_EQ(g->control, CONTROL_BLUE);

  g = findGoal(states, "long_goal_2_side_1");
  ASSERT_NE(g, nullptr);
  EXPECT_EQ(g->red_count + g->blue_count, 0u);
  EXPECT_EQ(g->control, CONTROL_NONE);

  g = findGoal(states, "long_goal_2_side_2");
  ASSERT_NE(g, nullptr);
  EXPECT_EQ(g->red_count, 1u);
  EXPECT_EQ(g->control, CONTROL_RED);

  g = findGoal(states, "center_goal_high_side_1");
  ASSERT_NE(g, nullptr);
  EXPECT_EQ(g->red_count, 1u);
  EXPECT_EQ(g->blue_count, 1u);
  EXPECT_EQ(g->control, CONTROL_BLUE);

  g = findGoal(states, "center_goal_high_side_2");
  ASSERT_NE(g, nullptr);
  EXPECT_EQ(g->red_count, 1u);
  EXPECT_EQ(g->blue_count, 1u);
  EXPECT_EQ(g->control, CONTROL_RED);

  for (const char * id : {"center_goal_low_side_1", "center_goal_low_side_2"}) {
    g = findGoal(states, id);
    ASSERT_NE(g, nullptr) << id;
    EXPECT_EQ(g->red_count, 0u);
    EXPECT_EQ(g->blue_count, 1u);
    EXPECT_EQ(g->control, CONTROL_BLUE);
  }
}
