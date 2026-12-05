#include <iostream>
#include <Eigen/SparseLU>
#include <stdexcept>
#include <traj_utils/polynomial_traj.h>

PolynomialTraj PolynomialTraj::minSnapTraj(const Eigen::MatrixXd &Pos, const Eigen::Vector3d &start_vel,
                                           const Eigen::Vector3d &end_vel, const Eigen::Vector3d &start_acc,
                                           const Eigen::Vector3d &end_acc, const Eigen::VectorXd &Time)
{
  int seg_num = Time.size();
  if (seg_num < 2 || Pos.rows() != 3 || Pos.cols() != seg_num + 1 ||
      !Pos.allFinite() || !Time.allFinite() || (Time.array() <= 0.).any())
    throw std::invalid_argument("invalid minimum-jerk reference");
  using Sparse = Eigen::SparseMatrix<double>;
  using Triplet = Eigen::Triplet<double>;
  Eigen::MatrixXd poly_coeff(seg_num, 3 * 6);
  Eigen::VectorXd Px(6 * seg_num), Py(6 * seg_num), Pz(6 * seg_num);

  int num_f, num_p; // number of fixed and free variables
  int num_d;        // number of all segments' derivatives

  const static auto Factorial = [](int x) {
    int fac = 1;
    for (int i = x; i > 0; i--)
      fac = fac * i;
    return fac;
  };

  /* ---------- end point derivative ---------- */
  Eigen::VectorXd Dx = Eigen::VectorXd::Zero(seg_num * 6);
  Eigen::VectorXd Dy = Eigen::VectorXd::Zero(seg_num * 6);
  Eigen::VectorXd Dz = Eigen::VectorXd::Zero(seg_num * 6);

  for (int k = 0; k < seg_num; k++)
  {
    /* position to derivative */
    Dx(k * 6) = Pos(0, k);
    Dx(k * 6 + 1) = Pos(0, k + 1);
    Dy(k * 6) = Pos(1, k);
    Dy(k * 6 + 1) = Pos(1, k + 1);
    Dz(k * 6) = Pos(2, k);
    Dz(k * 6 + 1) = Pos(2, k + 1);

    if (k == 0)
    {
      Dx(k * 6 + 2) = start_vel(0);
      Dy(k * 6 + 2) = start_vel(1);
      Dz(k * 6 + 2) = start_vel(2);

      Dx(k * 6 + 4) = start_acc(0);
      Dy(k * 6 + 4) = start_acc(1);
      Dz(k * 6 + 4) = start_acc(2);
    }
    else if (k == seg_num - 1)
    {
      Dx(k * 6 + 3) = end_vel(0);
      Dy(k * 6 + 3) = end_vel(1);
      Dz(k * 6 + 3) = end_vel(2);

      Dx(k * 6 + 5) = end_acc(0);
      Dy(k * 6 + 5) = end_acc(1);
      Dz(k * 6 + 5) = end_acc(2);
    }
  }

  /* ---------- Mapping Matrix A ---------- */
  Eigen::MatrixXd Ab;
  // A is block diagonal. Invert only its independent 6x6 blocks; keep
  // the original polynomial objective, waypoint and derivative constraints.
  std::vector<Triplet> inverse_blocks;
  inverse_blocks.reserve(seg_num * 36);

  for (int k = 0; k < seg_num; k++)
  {
    Ab = Eigen::MatrixXd::Zero(6, 6);
    for (int i = 0; i < 3; i++)
    {
      Ab(2 * i, i) = Factorial(i);
      for (int j = i; j < 6; j++)
        Ab(2 * i + 1, j) = Factorial(j) / Factorial(j - i) * pow(Time(k), j - i);
    }
    const Eigen::Matrix<double,6,6> inverse = Ab.inverse();
    for (int i=0;i<6;++i) for (int j=0;j<6;++j)
      if (inverse(i,j)!=0.) inverse_blocks.emplace_back(k*6+i,k*6+j,inverse(i,j));
  }

  Sparse Ainv(seg_num*6,seg_num*6);
  Ainv.setFromTriplets(inverse_blocks.begin(),inverse_blocks.end());

  /* ---------- Produce Selection Matrix C' ---------- */
  Sparse Ct, C;

  num_f = 2 * seg_num + 4; // 3 + 3 + (seg_num - 1) * 2 = 2m + 4
  num_p = 2 * seg_num - 2; //(seg_num - 1) * 2 = 2m - 2
  num_d = 6 * seg_num;
  Ct.resize(num_d, num_f + num_p);
  Ct.coeffRef(0, 0) = 1;
  Ct.coeffRef(2, 1) = 1;
  Ct.coeffRef(4, 2) = 1; // stack the start point
  Ct.coeffRef(1, 3) = 1;
  Ct.coeffRef(3, 2 * seg_num + 4) = 1;
  Ct.coeffRef(5, 2 * seg_num + 5) = 1;

  Ct.coeffRef(6 * (seg_num - 1) + 0, 2 * seg_num + 0) = 1;
  Ct.coeffRef(6 * (seg_num - 1) + 1, 2 * seg_num + 1) = 1; // Stack the end point
  Ct.coeffRef(6 * (seg_num - 1) + 2, 4 * seg_num + 0) = 1;
  Ct.coeffRef(6 * (seg_num - 1) + 3, 2 * seg_num + 2) = 1; // Stack the end point
  Ct.coeffRef(6 * (seg_num - 1) + 4, 4 * seg_num + 1) = 1;
  Ct.coeffRef(6 * (seg_num - 1) + 5, 2 * seg_num + 3) = 1; // Stack the end point

  for (int j = 2; j < seg_num; j++)
  {
    Ct.coeffRef(6 * (j - 1) + 0, 2 + 2 * (j - 1) + 0) = 1;
    Ct.coeffRef(6 * (j - 1) + 1, 2 + 2 * (j - 1) + 1) = 1;
    Ct.coeffRef(6 * (j - 1) + 2, 2 * seg_num + 4 + 2 * (j - 2) + 0) = 1;
    Ct.coeffRef(6 * (j - 1) + 3, 2 * seg_num + 4 + 2 * (j - 1) + 0) = 1;
    Ct.coeffRef(6 * (j - 1) + 4, 2 * seg_num + 4 + 2 * (j - 2) + 1) = 1;
    Ct.coeffRef(6 * (j - 1) + 5, 2 * seg_num + 4 + 2 * (j - 1) + 1) = 1;
  }

  C = Ct.transpose();

  Eigen::VectorXd Dx1 = C * Dx;
  Eigen::VectorXd Dy1 = C * Dy;
  Eigen::VectorXd Dz1 = C * Dz;

  /* ---------- minimum snap matrix ---------- */
  Sparse Q(seg_num * 6, seg_num * 6);

  for (int k = 0; k < seg_num; k++)
  {
    for (int i = 3; i < 6; i++)
    {
      for (int j = 3; j < 6; j++)
      {
        Q.coeffRef(k * 6 + i, k * 6 + j) =
            i * (i - 1) * (i - 2) * j * (j - 1) * (j - 2) / (i + j - 5) * pow(Time(k), (i + j - 5));
      }
    }
  }

  // The free waypoint velocity/acceleration Hessian is sparse. Factor it
  // once for all three axes instead of repeatedly inverting dense matrices.
  const Sparse mapping = Ainv * Ct;
  const Sparse R = mapping.transpose() * Q * mapping;
  const Sparse Rpp = R.block(num_f,num_f,num_p,num_p);
  const Sparse Rpf = R.block(num_f,0,num_p,num_f);
  Eigen::MatrixXd fixed(num_f,3);
  fixed << Dx1.head(num_f), Dy1.head(num_f), Dz1.head(num_f);
  Eigen::SparseLU<Sparse> solver;
  solver.compute(Rpp);
  if (solver.info()!=Eigen::Success)
    throw std::runtime_error("minimum-jerk factorization failed");
  const Eigen::MatrixXd free = solver.solve(Eigen::MatrixXd(-Rpf * fixed));
  if (solver.info()!=Eigen::Success || !free.allFinite())
    throw std::runtime_error("minimum-jerk solve failed");
  Dx1.tail(num_p)=free.col(0);Dy1.tail(num_p)=free.col(1);Dz1.tail(num_p)=free.col(2);
  Px = mapping * Dx1;
  Py = mapping * Dy1;
  Pz = mapping * Dz1;
  if (!Px.allFinite() || !Py.allFinite() || !Pz.allFinite())
    throw std::runtime_error("nonfinite minimum-jerk coefficients");

  for (int i = 0; i < seg_num; i++)
  {
    poly_coeff.block(i, 0, 1, 6) = Px.segment(i * 6, 6).transpose();
    poly_coeff.block(i, 6, 1, 6) = Py.segment(i * 6, 6).transpose();
    poly_coeff.block(i, 12, 1, 6) = Pz.segment(i * 6, 6).transpose();
  }

  /* ---------- use polynomials ---------- */
  PolynomialTraj poly_traj;
  for (int i = 0; i < poly_coeff.rows(); ++i)
  {
    vector<double> cx(6), cy(6), cz(6);
    for (int j = 0; j < 6; ++j)
    {
      cx[j] = poly_coeff(i, j), cy[j] = poly_coeff(i, j + 6), cz[j] = poly_coeff(i, j + 12);
    }
    reverse(cx.begin(), cx.end());
    reverse(cy.begin(), cy.end());
    reverse(cz.begin(), cz.end());
    double ts = Time(i);
    poly_traj.addSegment(cx, cy, cz, ts);
  }

  return poly_traj;
}

PolynomialTraj PolynomialTraj::one_segment_traj_gen(const Eigen::Vector3d &start_pt, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                                    const Eigen::Vector3d &end_pt, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc,
                                                    double t)
{
  Eigen::MatrixXd C = Eigen::MatrixXd::Zero(6, 6), Crow(1, 6);
  Eigen::VectorXd Bx(6), By(6), Bz(6);

  C(0, 5) = 1;
  C(1, 4) = 1;
  C(2, 3) = 2;
  Crow << pow(t, 5), pow(t, 4), pow(t, 3), pow(t, 2), t, 1;
  C.row(3) = Crow;
  Crow << 5 * pow(t, 4), 4 * pow(t, 3), 3 * pow(t, 2), 2 * t, 1, 0;
  C.row(4) = Crow;
  Crow << 20 * pow(t, 3), 12 * pow(t, 2), 6 * t, 2, 0, 0;
  C.row(5) = Crow;

  Bx << start_pt(0), start_vel(0), start_acc(0), end_pt(0), end_vel(0), end_acc(0);
  By << start_pt(1), start_vel(1), start_acc(1), end_pt(1), end_vel(1), end_acc(1);
  Bz << start_pt(2), start_vel(2), start_acc(2), end_pt(2), end_vel(2), end_acc(2);

  Eigen::VectorXd Cofx = C.colPivHouseholderQr().solve(Bx);
  Eigen::VectorXd Cofy = C.colPivHouseholderQr().solve(By);
  Eigen::VectorXd Cofz = C.colPivHouseholderQr().solve(Bz);

  vector<double> cx(6), cy(6), cz(6);
  for (int i = 0; i < 6; i++)
  {
    cx[i] = Cofx(i);
    cy[i] = Cofy(i);
    cz[i] = Cofz(i);
  }

  PolynomialTraj poly_traj;
  poly_traj.addSegment(cx, cy, cz, t);

  return poly_traj;
}
