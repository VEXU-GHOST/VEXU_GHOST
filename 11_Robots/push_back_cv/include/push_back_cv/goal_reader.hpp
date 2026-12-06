#pragma once

#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "push_back_cv/msg/field_block.hpp"
#include "push_back_cv/msg/goal_state.hpp"
#include "yaml-cpp/yaml.h"

namespace push_back_cv
{
namespace goal_reader
{

constexpr uint8_t CONTROL_NONE = 0;
constexpr uint8_t CONTROL_RED = 1;
constexpr uint8_t CONTROL_BLUE = 2;

enum class GoalLogic { None, MinY, MaxY, Both };

struct GoalRegion
{
  std::string id;
  double x_min, x_max, y_min, y_max, z_min, z_max;
  GoalLogic goal_logic = GoalLogic::None;
  std::vector<std::string> publish_ids;
};

inline bool inPrism(const push_back_cv::msg::FieldBlock & b, const GoalRegion & g)
{
  return b.x >= g.x_min && b.x <= g.x_max &&
         b.y >= g.y_min && b.y <= g.y_max &&
         b.z >= g.z_min && b.z <= g.z_max;
}

inline double distSqToCenter(const push_back_cv::msg::FieldBlock & b, const GoalRegion & g)
{
  const double cx = 0.5 * (g.x_min + g.x_max);
  const double cy = 0.5 * (g.y_min + g.y_max);
  const double cz = 0.5 * (g.z_min + g.z_max);
  const double dx = b.x - cx;
  const double dy = b.y - cy;
  const double dz = b.z - cz;
  return dx * dx + dy * dy + dz * dz;
}

inline uint8_t colorOf(const push_back_cv::msg::FieldBlock & b)
{
  return b.is_red ? CONTROL_RED : CONTROL_BLUE;
}

inline uint8_t controlFromExtremeY(
  const std::vector<const push_back_cv::msg::FieldBlock *> & blocks,
  bool pick_min)
{
  if (blocks.empty()) {
    return CONTROL_NONE;
  }
  const push_back_cv::msg::FieldBlock * best = blocks[0];
  for (const auto * block : blocks) {
    if (pick_min ? (block->y < best->y) : (block->y > best->y)) {
      best = block;
    }
  }
  return colorOf(*best);
}

inline push_back_cv::msg::GoalState makeGoalState(
  const std::string & id,
  uint32_t red_count, uint32_t blue_count, uint8_t control)
{
  push_back_cv::msg::GoalState gs;
  gs.id = id;
  gs.red_count = red_count;
  gs.blue_count = blue_count;
  gs.control = control;
  return gs;
}

inline void parseGoalLogic(const YAML::Node & node, GoalRegion & g)
{
  const std::string logic =
    node["goal_logic"] ? node["goal_logic"].as<std::string>() : "none";
  if (logic == "min_y") {
    g.goal_logic = GoalLogic::MinY;
  } else if (logic == "max_y") {
    g.goal_logic = GoalLogic::MaxY;
  } else if (logic == "both") {
    g.goal_logic = GoalLogic::Both;
    if (node["publish_ids"]) {
      for (const auto & pid : node["publish_ids"]) {
        g.publish_ids.push_back(pid.as<std::string>());
      }
    }
    if (g.publish_ids.size() != 2) {
      throw std::runtime_error(
              "goal_logic both requires exactly 2 publish_ids for " + g.id);
    }
  } else {
    g.goal_logic = GoalLogic::None;
  }
}

inline std::vector<GoalRegion> parseGoals(const YAML::Node & root)
{
  if (!root["goals"]) {
    throw std::runtime_error("goal_regions.yaml missing 'goals' key");
  }

  std::vector<GoalRegion> goals;
  for (const auto & node : root["goals"]) {
    GoalRegion g;
    g.id = node["id"].as<std::string>();
    g.x_min = node["x_min"].as<double>();
    g.x_max = node["x_max"].as<double>();
    g.y_min = node["y_min"].as<double>();
    g.y_max = node["y_max"].as<double>();
    g.z_min = node["z_min"].as<double>();
    g.z_max = node["z_max"].as<double>();
    parseGoalLogic(node, g);
    goals.push_back(g);
  }
  return goals;
}

inline std::vector<GoalRegion> loadGoals(const std::string & path)
{
  return parseGoals(YAML::LoadFile(path));
}

// Each block is assigned to the containing region whose center is nearest.
inline std::vector<push_back_cv::msg::GoalState> computeGoalStates(
  const std::vector<push_back_cv::msg::FieldBlock> & blocks,
  const std::vector<GoalRegion> & goals)
{
  std::vector<push_back_cv::msg::GoalState> out;

  std::vector<std::vector<const push_back_cv::msg::FieldBlock *>> blocks_by_region(
    goals.size());

  for (const auto & block : blocks) {
    int best_idx = -1;
    double best_dist = std::numeric_limits<double>::max();
    for (size_t i = 0; i < goals.size(); ++i) {
      if (!inPrism(block, goals[i])) {
        continue;
      }
      const double dist = distSqToCenter(block, goals[i]);
      if (dist < best_dist) {
        best_dist = dist;
        best_idx = static_cast<int>(i);
      }
    }
    if (best_idx >= 0) {
      blocks_by_region[static_cast<size_t>(best_idx)].push_back(&block);
    }
  }

  for (size_t i = 0; i < goals.size(); ++i) {
    const auto & region = goals[i];
    const auto & in_zone = blocks_by_region[i];

    uint32_t red_count = 0;
    uint32_t blue_count = 0;
    for (const auto * block : in_zone) {
      block->is_red ? red_count++ : blue_count++;
    }

    switch (region.goal_logic) {
      case GoalLogic::MinY:
        out.push_back(
          makeGoalState(
            region.id, red_count, blue_count, controlFromExtremeY(in_zone, true)));
        break;
      case GoalLogic::MaxY:
        out.push_back(
          makeGoalState(
            region.id, red_count, blue_count, controlFromExtremeY(in_zone, false)));
        break;
      case GoalLogic::Both:
        out.push_back(
          makeGoalState(
            region.publish_ids[0], red_count, blue_count,
            controlFromExtremeY(in_zone, true)));
        out.push_back(
          makeGoalState(
            region.publish_ids[1], red_count, blue_count,
            controlFromExtremeY(in_zone, false)));
        break;
      case GoalLogic::None:
      default:
        out.push_back(
          makeGoalState(
            region.id, red_count, blue_count, CONTROL_NONE));
        break;
    }
  }

  return out;
}

}  // namespace goal_reader
}  // namespace push_back_cv
