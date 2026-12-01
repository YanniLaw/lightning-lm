// Copyright 2026

#ifndef SRC_CORE_OPTIMIZATION_GTSAM_OPTIMIZER_H_
#define SRC_CORE_OPTIMIZATION_GTSAM_OPTIMIZER_H_

#include <cstddef>
#include <cstdint>
#include <memory>
#include <unordered_set>
#include <vector>

#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include "core/optimization/graph_optimizer.h"

namespace gtsam {
class ISAM2;
}

namespace lightning {

class GtsamOptimizer final : public GraphOptimizer {
 public:
  GtsamOptimizer();
  ~GtsamOptimizer() override;

  bool AddNode(const GraphNode& node) override;
  bool AddRelativeConstraint(const RelativeConstraint& constraint) override;
  bool AddHeightConstraint(const HeightConstraint& constraint) override;
  OptimizationResult Optimize(int max_iterations) override;

 private:
  enum class SolverType { kLm, kIsam2 };
  static constexpr SolverType kSolverType = SolverType::kIsam2;

  struct LoopFactor {
    gtsam::NoiseModelFactor::shared_ptr factor;
    std::size_t index;
    double squared_threshold;
    LoopConstraintState state;
  };

  struct Isam2UpdateStats {
    std::size_t updates = 0;
    bool limit_reached = false;
  };

  bool HasNode(gtsam::Key key) const;
  gtsam::Values Solve(int max_iterations,
                      const gtsam::FactorIndices& remove_indices,
                      Isam2UpdateStats& update_stats);
  gtsam::FactorIndices MarkLoopOutliers(const gtsam::Values& estimates);

  // LM keeps the full graph and uses the last solution to initialize the next
  // solve. iSAM2 consumes the pending factors and initial poses on update.
  gtsam::NonlinearFactorGraph factor_graph_;
  gtsam::Values initial_poses_;
  std::unique_ptr<gtsam::ISAM2> isam2_;
  std::size_t first_pending_loop_ = 0;
  std::unordered_set<std::uint64_t> constraint_ids_;
  std::vector<LoopFactor> loop_factors_;
  bool failed_ = false;
};

}  // namespace lightning

#endif  // SRC_CORE_OPTIMIZATION_GTSAM_OPTIMIZER_H_
