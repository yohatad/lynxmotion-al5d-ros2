// Offline collision tool for the AL5D-PLTW MoveIt config.
//   collision_tool matrix <urdf> <srdf> [trials=10000] [min_fraction=0.95]
//       Runs MoveIt Setup Assistant's computeDefaultCollisions() (same algorithm and defaults
//       as the "Self-Collisions" page) and prints <disable_collisions> lines.
//   collision_tool check <urdf> <srdf> [joint=value ...]
//       Lists contacts at the given state twice: with every pair enabled, and with the SRDF's ACM.
//   collision_tool sweep <urdf> <srdf> <joint> <from> <to> <step> [joint=value ...]
//       Steps one joint and prints the first/last state in collision (all pairs enabled and with the ACM).
#include <moveit/collision_detection/collision_common.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_model/robot_model.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <moveit_setup_srdf_plugins/compute_default_collisions.hpp>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>

#include <cmath>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <string>

namespace ss = moveit_setup::srdf_setup;

static std::string readFile(const std::string& path)
{
  std::ifstream f(path);
  if (!f)
    throw std::runtime_error("cannot read " + path);
  std::stringstream s;
  s << f.rdbuf();
  return s.str();
}

static planning_scene::PlanningScenePtr makeScene(const std::string& urdf_path, const std::string& srdf_path)
{
  auto urdf_model = urdf::parseURDF(readFile(urdf_path));
  if (!urdf_model)
    throw std::runtime_error("URDF parse failed");
  auto srdf_model = std::make_shared<srdf::Model>();
  if (!srdf_model->initString(*urdf_model, readFile(srdf_path)))
    throw std::runtime_error("SRDF parse failed");
  auto robot_model = std::make_shared<moveit::core::RobotModel>(urdf_model, srdf_model);
  return std::make_shared<planning_scene::PlanningScene>(robot_model);
}

static void applyAssignments(moveit::core::RobotState& st, int argc, char** argv, int first)
{
  for (int i = first; i < argc; ++i)
  {
    std::string a = argv[i];
    auto eq = a.find('=');
    if (eq == std::string::npos)
      throw std::runtime_error("expected joint=value, got " + a);
    st.setVariablePosition(a.substr(0, eq), std::stod(a.substr(eq + 1)));
  }
  st.update();
}

// Returns the colliding link pairs (sorted) and fills max depth.
static std::set<std::pair<std::string, std::string>>
contacts(const planning_scene::PlanningScene& scene, const moveit::core::RobotState& st, bool use_acm,
         double* max_depth = nullptr)
{
  collision_detection::CollisionRequest req;
  req.contacts = true;
  req.max_contacts = 1000;
  req.max_contacts_per_pair = 1;
  collision_detection::CollisionResult res;
  collision_detection::AllowedCollisionMatrix empty;
  // An "all enabled" check: an empty ACM (no entry means collision checking is on).
  scene.checkSelfCollision(req, res, st, use_acm ? scene.getAllowedCollisionMatrix() : empty);
  std::set<std::pair<std::string, std::string>> pairs;
  double depth = 0.0;
  for (const auto& [key, vec] : res.contacts)
  {
    pairs.insert(key.first < key.second ? key : std::make_pair(key.second, key.first));
    for (const auto& c : vec)
      depth = std::max(depth, c.depth);
  }
  if (max_depth)
    *max_depth = depth;
  return pairs;
}

static void printState(const moveit::core::RobotState& st)
{
  for (const auto& n : st.getVariableNames())
    std::cout << "  " << n << " = " << st.getVariablePosition(n) << '\n';
}

int main(int argc, char** argv)
{
  try
  {
    if (argc < 4)
    {
      std::cerr << "usage: collision_tool matrix|check|sweep <urdf> <srdf> ...\n";
      return 2;
    }
    const std::string cmd = argv[1];
    auto scene = makeScene(argv[2], argv[3]);
    moveit::core::RobotState st(scene->getRobotModel());
    st.setToDefaultValues();
    st.update();

    if (cmd == "matrix")
    {
      unsigned trials = argc > 4 ? std::stoul(argv[4]) : 10000;
      double frac = argc > 5 ? std::stod(argv[5]) : 0.95;
      std::cout << "Default state used by the sampler (RobotState::setToDefaultValues):\n";
      printState(st);
      unsigned progress = 0;
      auto map = ss::computeDefaultCollisions(scene, &progress, true, trials, frac, false);
      std::cout << "\nRESULT pairs=" << map.size() << " trials=" << trials << " min_fraction=" << frac << '\n';
      for (const auto& [pair, data] : map)
        std::cout << "PAIR " << pair.first << ' ' << pair.second << ' '
                  << (data.disable_check ? ss::disabledReasonToString(data.reason) : std::string("ENABLED")) << '\n';
      for (const auto& [pair, data] : map)
        if (data.disable_check)
          std::cout << "    <disable_collisions link1=\"" << pair.first << "\" link2=\"" << pair.second
                    << "\" reason=\"" << ss::disabledReasonToString(data.reason) << "\"/>\n";
    }
    else if (cmd == "check")
    {
      applyAssignments(st, argc, argv, 4);
      printState(st);
      for (bool acm : { false, true })
      {
        double depth;
        auto p = contacts(*scene, st, acm, &depth);
        std::cout << (acm ? "WITH SRDF ACM" : "ALL PAIRS ENABLED") << ": " << p.size() << " colliding pair(s)";
        if (!p.empty())
          std::cout << ", max depth " << depth * 1000 << " mm";
        std::cout << '\n';
        for (const auto& [a, b] : p)
          std::cout << "    " << a << " <-> " << b << '\n';
      }
    }
    else if (cmd == "sweep")
    {
      if (argc < 8)
        throw std::runtime_error("sweep needs <joint> <from> <to> <step>");
      const std::string joint = argv[4];
      const double from = std::stod(argv[5]), to = std::stod(argv[6]), step = std::fabs(std::stod(argv[7]));
      applyAssignments(st, argc, argv, 8);
      const int n = static_cast<int>(std::round(std::fabs(to - from) / step));
      const double dir = to >= from ? 1.0 : -1.0;
      for (bool acm : { false, true })
      {
        std::cout << (acm ? "WITH SRDF ACM" : "ALL PAIRS ENABLED") << ":\n";
        std::set<std::pair<std::string, std::string>> prev;
        bool first = true;
        for (int i = 0; i <= n; ++i)
        {
          double v = from + dir * step * i;
          st.setVariablePosition(joint, v);
          st.update();
          double depth;
          auto p = contacts(*scene, st, acm, &depth);
          if (first || p != prev)
          {
            std::cout << "  " << joint << " = " << v << " ->";
            for (const auto& m : scene->getRobotModel()->getMimicJointModels())
              std::cout << ' ' << m->getName() << '=' << st.getVariablePosition(m->getFirstVariableIndex());
            std::cout << " : ";
            if (p.empty())
              std::cout << "free";
            for (const auto& [a, b] : p)
              std::cout << a << "<->" << b << "  ";
            if (!p.empty())
              std::cout << "(depth " << depth * 1000 << " mm)";
            std::cout << '\n';
          }
          prev = p;
          first = false;
        }
      }
    }
    else
      throw std::runtime_error("unknown command " + cmd);
  }
  catch (const std::exception& e)
  {
    std::cerr << "ERROR: " << e.what() << '\n';
    return 1;
  }
  return 0;
}
