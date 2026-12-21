#pragma once

#include <osqp/osqp.h>

#include <Eigen/Sparse>
#include <memory>

/**
 * osqp interface:
 * minimize     0.5 x' P x + q' x
 * subject to   l <= A x <= u
 **/

namespace osqp {

class IOSQP {
 public:
  IOSQP() : UNBOUNDED_VAL(OSQP_INFTY) {
    osqp_set_default_settings(&settings_);
    settings_.verbose = false;
  }

  const double UNBOUNDED_VAL;

  inline c_int setMats(Eigen::SparseMatrix<double> &P,
                       Eigen::VectorXd &q,
                       Eigen::SparseMatrix<double> &A,
                       Eigen::VectorXd &l,
                       Eigen::VectorXd &u,
                       const double &eps_abs = 1e-3,
                       const double &eps_rel = 1e-3) {
    workspace_.reset();

    P = P.triangularView<Eigen::Upper>();
    P.makeCompressed();
    A.makeCompressed();

    OSQPData data{};
    data.n = P.rows();
    data.m = A.rows();

    Eigen::Map<const Eigen::VectorXi> iIdxP(P.innerIndexPtr(), P.nonZeros());
    Eigen::Map<const Eigen::VectorXi> oIdxP(P.outerIndexPtr(), P.cols() + 1);
    Eigen::Matrix<c_int, -1, 1> innerIdxP = iIdxP.cast<c_int>();
    Eigen::Matrix<c_int, -1, 1> outerIdxP = oIdxP.cast<c_int>();

    Eigen::Map<const Eigen::VectorXi> iIdxA(A.innerIndexPtr(), A.nonZeros());
    Eigen::Map<const Eigen::VectorXi> oIdxA(A.outerIndexPtr(), A.cols() + 1);
    Eigen::Matrix<c_int, -1, 1> innerIdxA = iIdxA.cast<c_int>();
    Eigen::Matrix<c_int, -1, 1> outerIdxA = oIdxA.cast<c_int>();

    Eigen::Matrix<c_float, -1, 1> pDqVec = q.cast<c_float>();
    data.q = pDqVec.data();
    Eigen::Matrix<c_float, -1, 1> pDlVec = l.cast<c_float>();
    data.l = pDlVec.data();
    Eigen::Matrix<c_float, -1, 1> pDuVec = u.cast<c_float>();
    data.u = pDuVec.data();

    settings_.eps_abs = eps_abs;
    settings_.eps_rel = eps_rel;
    data.P = csc_matrix(data.n, data.n, P.nonZeros(), P.valuePtr(),
                        innerIdxP.data(), outerIdxP.data());
    data.A = csc_matrix(data.m, data.n, A.nonZeros(), A.valuePtr(),
                        innerIdxA.data(), outerIdxA.data());
    // OSQP can reject data before writing its output pointer. Never pass
    // the previous workspace, and discard partially initialized workspaces.
    OSQPWorkspace* next = nullptr;
    const c_int exitflag = data.A && data.P ? osqp_setup(&next, &data, &settings_)
                                            : OSQP_MEM_ALLOC_ERROR;
    c_free(data.A);
    c_free(data.P);
    workspace_.reset(next);
    if (exitflag != 0) workspace_.reset();
    return exitflag;
  }

  inline c_int solve() const {
    return workspace_ ? osqp_solve(workspace_.get()) : OSQP_WORKSPACE_NOT_INIT_ERROR;
  }

  inline c_int getStatus() const {
    return workspace_ ? workspace_->info->status_val : OSQP_UNSOLVED;
  }

  inline Eigen::VectorXd getPrimalSol() const {
    if (!workspace_) return {};
    return Eigen::Map<const Eigen::VectorXd>(workspace_->solution->x,
                                             workspace_->data->n);
  }

 private:
  std::unique_ptr<OSQPWorkspace, decltype(&osqp_cleanup)> workspace_{nullptr, &osqp_cleanup};
  OSQPSettings settings_{};
};

}  // namespace osqp
