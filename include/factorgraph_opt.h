#pragma once
#include <iostream>
#include <string>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/concepts.h>
#include <gtsam/base/concepts.h>
#include <gtsam/inference/Key.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/Values.h>

#include <gtsam/base/Matrix.h>
#include <gtsam/base/Vector.h>
#include <gtsam/base/Testable.h>
#include <gtsam/base/Lie.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <Eigen/Dense>
using namespace gtsam;
using namespace std;
namespace factorgraph
{
  Matrix6 Adj(gtsam::Pose3 T)
  {
    Matrix3 R = T.rotation().matrix();
    Matrix3 A = skewSymmetric(T.x(), T.y(), T.z()) * R;
    Matrix6 adj;
    adj.block(0, 0, 3, 3) = R;
    adj.block(3, 3, 3, 3) = R;
    adj.block(0, 3, 3, 3) = A;
    adj.block(3, 0, 3, 3) = Matrix3::Zero(3, 3);
    return adj;
  }

  // Define the ternary factor
  class BTW3Factor : public gtsam::NoiseModelFactor3<gtsam::Pose3, gtsam::Pose3, gtsam::Pose3>
  {
  private:
    Pose3 T_;

  public:
    BTW3Factor(gtsam::Key poseKey1, gtsam::Key poseKey2, gtsam::Key poseKey3, const gtsam::Pose3 T, gtsam::SharedNoiseModel model) : gtsam::NoiseModelFactor3<gtsam::Pose3, gtsam::Pose3, gtsam::Pose3>(model, poseKey1, poseKey2, poseKey3), T_(T) {}
    // error function
    gtsam::Vector evaluateError(const gtsam::Pose3 &p1, const gtsam::Pose3 &p2, const gtsam::Pose3 &p3, boost::optional<gtsam::Matrix &> H1 = boost::none, boost::optional<gtsam::Matrix &> H2 = boost::none, boost::optional<gtsam::Matrix &> H3 = boost::none) const
    {
      gtsam::Pose3 error_ = p1.inverse() * p2 * p3.inverse();
      Matrix6 J;
      Vector6 log = Pose3::Logmap(error_);
      Vector3 w{0, 0, 0};
      w << log(0), log(1), log(2);
      Vector3 t{0, 0, 0};
      t << log(3), log(4), log(5);
      J.block(0, 0, 3, 3) = skewSymmetric(log(0), log(1), log(2));
      J.block(0, 3, 3, 3) = skewSymmetric(log(3), log(4), log(5));
      J.block(3, 0, 3, 3) = Matrix3::Zero(3, 3);
      J.block(3, 3, 3, 3) = skewSymmetric(log(0), log(1), log(2));
      J = J * 0.5 + Matrix6::Identity();

      if (H1)
        *H1 = ((-1) * J * Adj((p2 * p3.inverse()).inverse()));
      if (H2)
        *H2 = (J * Adj((p2 * p3.inverse()).inverse()));
      if (H3)
        *H3 = ((-1) * J);
      // return error vector
      return log;
    }
  };

  // =====================================================================
  // 改进模块 3：速度作为显式优化变量所需的目标运动约束因子
  // =====================================================================

  // 位置-速度一致性因子：约束 pose 节点的平移增量等于速度 * dt。
  // 变量: <Pose3 上一帧位姿, Pose3 当前帧位姿, Vector3 当前帧速度>
  // 误差: (t_cur - t_prev) - v_cur * dt  (3x1)
  class ObjPosVelFactor : public gtsam::NoiseModelFactor3<gtsam::Pose3, gtsam::Pose3, gtsam::Vector3>
  {
    double dt_;
  public:
    ObjPosVelFactor(gtsam::Key posePrev, gtsam::Key poseCur, gtsam::Key velCur,
                    double dt, const gtsam::SharedNoiseModel& model)
      : gtsam::NoiseModelFactor3<gtsam::Pose3, gtsam::Pose3, gtsam::Vector3>(
            model, posePrev, poseCur, velCur), dt_(dt) {}

    gtsam::Vector evaluateError(
        const gtsam::Pose3& pp, const gtsam::Pose3& pc, const gtsam::Vector3& v,
        boost::optional<gtsam::Matrix&> H1 = boost::none,
        boost::optional<gtsam::Matrix&> H2 = boost::none,
        boost::optional<gtsam::Matrix&> H3 = boost::none) const
    {
      gtsam::Vector3 dp = pc.translation() - pp.translation();
      gtsam::Vector3 err = dp - dt_ * v;
      // 平移对 Pose3 局部扰动的雅可比为旋转矩阵；小角度近似下取单位阵，
      // 用当前估计的旋转可提高精度。
      if (H1) {
        gtsam::Matrix H = gtsam::Matrix::Zero(3, 6);
        H.block(0, 3, 3, 3) = -pp.rotation().matrix();
        *H1 = H;
      }
      if (H2) {
        gtsam::Matrix H = gtsam::Matrix::Zero(3, 6);
        H.block(0, 3, 3, 3) = pc.rotation().matrix();
        *H2 = H;
      }
      if (H3) {
        *H3 = -dt_ * gtsam::Matrix::Identity(3, 3);
      }
      return err;
    }
  };

  // 速度连续性/运动学先验因子（一元）：v ≈ v_predicted。
  // v_predicted 由上一帧后验速度 + 加速度*dt 外推得到，因此先验值本身
  // 就编码了"恒加速度运动连续性"。
  // 关键：只引用【当前】速度节点一个 key（不跨帧引用上一帧节点），
  // 这样每个速度节点只被自己对象上的因子引用，滑窗删除时配对移除即可，
  // 绝不会出现悬空 key（gtsam::ValuesKeyDoesNotExist）。
  class ObjVelPriorFactor : public gtsam::NoiseModelFactor1<gtsam::Vector3>
  {
    gtsam::Vector3 v_pred_;
  public:
    ObjVelPriorFactor(gtsam::Key velCur, const gtsam::Vector3& v_pred,
                      const gtsam::SharedNoiseModel& model)
      : gtsam::NoiseModelFactor1<gtsam::Vector3>(model, velCur), v_pred_(v_pred) {}

    gtsam::Vector evaluateError(
        const gtsam::Vector3& vc,
        boost::optional<gtsam::Matrix&> H = boost::none) const
    {
      if (H) *H = gtsam::Matrix::Identity(3, 3);
      return vc - v_pred_;
    }
  };

  // 跨帧共享尺寸观测因子：S = [l,w,h] 为同一目标跨帧共享的 Vector3 变量，
  // 每帧检测尺寸作为一元观测连到它。低置信度/大延迟检测通过放大 var 降权。
  class ObjSizeFactor : public gtsam::NoiseModelFactor1<gtsam::Vector3>
  {
    gtsam::Vector3 z_;
  public:
    ObjSizeFactor(gtsam::Key key, const gtsam::Vector3& z,
                  const gtsam::SharedNoiseModel& model)
      : gtsam::NoiseModelFactor1<gtsam::Vector3>(model, key), z_(z) {}

    gtsam::Vector evaluateError(
        const gtsam::Vector3& s,
        boost::optional<gtsam::Matrix&> H = boost::none) const
    {
      if (H) *H = gtsam::Matrix::Identity(3, 3);
      return s - z_;
    }
  };

  class FactorGraph
  {
  public:
    NonlinearFactorGraph gtSAMgraph2;
    Values initialEstimate2;
    Values result;
    gtsam::noiseModel::Gaussian::shared_ptr updatenoise;
    int f_id = 0; // factor id (edge id)
    int key_id = 0; // state id (node id)
    // LM 优化参数（由 YAML 注入）：收敛即停，避免目标多时迭代拉满造成耗时尖峰。
    int lm_max_iter = 30;             // 最大迭代次数上限
    double lm_rel_tol = 1e-6;         // 相对误差收敛容差：误差下降小于此值即停
    void AddBTW2factor(int id1, int id2, Pose3 p, double noiseScore)
    {

      gtsam::Vector Vector6(6);
      Vector6 << noiseScore, noiseScore, noiseScore, noiseScore, noiseScore, noiseScore;
      noiseModel::Diagonal::shared_ptr Noise = noiseModel::Diagonal::Variances(Vector6);
      gtSAMgraph2.add(BetweenFactor<Pose3>(id1, id2, p, Noise));
      f_id++;
    }
    void AddRobustBTW2factor(int id1, int id2, Pose3 p, double robustNoiseScore, double rubostNum)
    {
      gtsam::Vector robustNoiseVector6(6);
      robustNoiseVector6 << robustNoiseScore, robustNoiseScore, robustNoiseScore, robustNoiseScore, robustNoiseScore, robustNoiseScore;
      noiseModel::Base::shared_ptr robustConstraintNoise;
      robustConstraintNoise = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Cauchy::Create(rubostNum), // Cauchy is empirically enough.
                                                                gtsam::noiseModel::Diagonal::Variances(robustNoiseVector6));
      gtSAMgraph2.add(BetweenFactor<Pose3>(id1, id2, p, robustConstraintNoise));
      f_id++;
    }
    // ------------------------------------------------------------------
    // 扩展版 Smooth Motion Factor：原来相邻 pose_change 之间用单位阵，等于
    // 强制"运动增量不变"（不允许加减速/转弯）。这里把 measurement 换成由
    // 上一帧 EKF 的 v/a/yaw_rate 推出的运动学预测相对变换，因此既保留原有
    // 平滑约束结构、不新增重复运动因子，又允许真实加减速与转弯。
    // 复用 GTSAM BetweenFactor<Pose3>（解析雅可比），不手写数值求导。
    // 残差顺序与 Pose3::Logmap 一致：[rx, ry, rz, tx, ty, tz]；
    // 车辆不考虑 roll/pitch，给极大方差；yaw 与平移噪声分别可配。
    void AddRobustKinematicFactor(int idPrevChange, int idCurChange,
                                  const Pose3& predicted_change,
                                  double pos_var, double yaw_var, double rubostNum)
    {
      Vector6 sig;
      sig << 1e6, 1e6, yaw_var, pos_var, pos_var, pos_var;
      auto noise = gtsam::noiseModel::Robust::Create(
          gtsam::noiseModel::mEstimator::Cauchy::Create(rubostNum),
          gtsam::noiseModel::Diagonal::Variances(sig));
      gtSAMgraph2.add(BetweenFactor<Pose3>(idPrevChange, idCurChange,
                                          predicted_change, noise));
      f_id++;
    }
    void AddBTW3factor(int id1, int id2, int id3, double noiseScore)
    {
      gtsam::Pose3 p(gtsam::Rot3::RzRyRx(0.0, 0.0, 0.0), gtsam::Point3(0.0, 0.0, 0.0));
      gtsam::Vector Vector6(6);
      Vector6 << noiseScore, noiseScore, noiseScore, noiseScore, noiseScore, noiseScore;
      noiseModel::Diagonal::shared_ptr Noise = noiseModel::Diagonal::Variances(Vector6);
      gtSAMgraph2.add(BTW3Factor(id1, id2, id3, p, Noise));
      f_id++;
    }
    void AddRobustBTW3factor(int id1, int id2, int id3, double robustNoiseScore, double rubostNum)
    {
      gtsam::Pose3 p(gtsam::Rot3::RzRyRx(0.0, 0.0, 0.0), gtsam::Point3(0.0, 0.0, 0.0));
      gtsam::Vector robustNoiseVector6(6);
      robustNoiseVector6 << robustNoiseScore, robustNoiseScore, robustNoiseScore, robustNoiseScore, robustNoiseScore, robustNoiseScore;
      noiseModel::Base::shared_ptr robustConstraintNoise;
      robustConstraintNoise = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Cauchy::Create(rubostNum),
                                                                gtsam::noiseModel::Diagonal::Variances(robustNoiseVector6));
      gtSAMgraph2.add(BTW3Factor(id1, id2, id3, p, robustConstraintNoise));
      f_id++;
    }

    void AddPriorFactor(int id, Pose3 p, double noiseScore)
    {

      gtsam::Vector Vector6(6);
      Vector6 << noiseScore, noiseScore, noiseScore, noiseScore, noiseScore, noiseScore;
      noiseModel::Diagonal::shared_ptr Noise = noiseModel::Diagonal::Variances(Vector6);
      gtSAMgraph2.add(PriorFactor<Pose3>(id, p, Noise));
      f_id++;
    }

    void AddRobustPriorFactor(int id, Pose3 p, double robustNoiseScore, double rubostNum)
    {

      gtsam::Vector robustNoiseVector6(6);
      robustNoiseVector6 << robustNoiseScore, robustNoiseScore, robustNoiseScore, robustNoiseScore, robustNoiseScore, robustNoiseScore;
      noiseModel::Base::shared_ptr robustConstraintNoise;
      robustConstraintNoise = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Cauchy::Create(rubostNum), 
                                                                gtsam::noiseModel::Diagonal::Variances(robustNoiseVector6));
      gtSAMgraph2.add(PriorFactor<Pose3>(id, p, robustConstraintNoise));
      f_id++;
    }

    void AddMarginalPrior(int id, Pose3 p, gtsam::Marginals marginals)
    {
      updatenoise = gtsam::noiseModel::Gaussian::Covariance(marginals.marginalCovariance(id));
      gtSAMgraph2.add(PriorFactor<Pose3>(id, p, updatenoise));
      f_id++;
    }
    void AddRobustMarginalPrior(int id, Pose3 p, gtsam::Marginals marginals, double rubostNum)
    {
      noiseModel::Base::shared_ptr robustupdateNoise;
      robustupdateNoise = gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Cauchy::Create(rubostNum), 
                                                            gtsam::noiseModel::Gaussian::Covariance(marginals.marginalCovariance(id)));
      gtSAMgraph2.add(PriorFactor<Pose3>(id, p, robustupdateNoise));
      f_id++;
    }
    // 快速版：用固定对角协方差替代 O(n^3) 的精确 Marginals。
    // 被边缘化节点的先验本就是"软"先验(外面还套了 Cauchy 鲁棒核)，
    // 协方差的精确值影响很小；用与 ego 里程计同量级的固定方差即可，
    // 省掉每帧对整个滑窗图做 QR 分解的巨大开销。
    void AddRobustPriorFixedCov(int id, Pose3 p, double cov, double rubostNum)
    {
      gtsam::Vector6 sig;
      sig << cov, cov, cov, cov, cov, cov;
      noiseModel::Base::shared_ptr robustupdateNoise =
          gtsam::noiseModel::Robust::Create(
              gtsam::noiseModel::mEstimator::Cauchy::Create(rubostNum),
              gtsam::noiseModel::Diagonal::Variances(sig));
      gtSAMgraph2.add(PriorFactor<Pose3>(id, p, robustupdateNoise));
      f_id++;
    }
    void setinitialEstimate(int id, Pose3 p)
    {
      initialEstimate2.insert(id, p);
    }
    // ---- 改进模块 3：显式速度变量的初值/结果读写 ----
    void setInitialVelocity(int id, const gtsam::Vector3& v)
    {
      initialEstimate2.insert(id, v);
    }
    bool getVelocity(int id, gtsam::Vector3& v) const
    {
      if (!result.exists(id)) return false;
      v = result.at<gtsam::Vector3>(id);
      return true;
    }
    // ---- 跨帧共享尺寸变量 S=[l,w,h] ----
    void setInitialSize(int id, const gtsam::Vector3& s)
    {
      initialEstimate2.insert(id, s);
    }
    bool getSize(int id, gtsam::Vector3& s) const
    {
      if (!result.exists(id)) return false;
      s = result.at<gtsam::Vector3>(id);
      return true;
    }
    void AddObjSizeFactor(int sizeKey, const gtsam::Vector3& z,
                          double var, double rubostNum)
    {
      gtsam::Vector3 sig(var, var, var);
      auto noise = gtsam::noiseModel::Robust::Create(
          gtsam::noiseModel::mEstimator::Cauchy::Create(rubostNum),
          gtsam::noiseModel::Diagonal::Variances(sig));
      gtSAMgraph2.add(boost::make_shared<ObjSizeFactor>(sizeKey, z, noise));
      f_id++;
    }
    // 位置-速度一致性因子
    void AddObjPosVelFactor(int posePrev, int poseCur, int velCur,
                            double dt, const gtsam::Vector3& vPrior, double noiseScore)
    {
      gtsam::Vector3 sig(noiseScore, noiseScore, noiseScore);
      auto noise = gtsam::noiseModel::Diagonal::Variances(sig);
      gtSAMgraph2.add(boost::make_shared<ObjPosVelFactor>(
          posePrev, poseCur, velCur, dt, noise));
      f_id++;
    }
    // 速度运动学先验（恒加速度连续性，一元，不跨帧）
    void AddVelPriorFactor(int velCur,
                           const gtsam::Vector3& v_pred, double noiseScore)
    {
      gtsam::Vector3 sig(noiseScore, noiseScore, noiseScore);
      auto noise = gtsam::noiseModel::Diagonal::Variances(sig);
      gtSAMgraph2.add(boost::make_shared<ObjVelPriorFactor>(
          velCur, v_pred, noise));
      f_id++;
    }
    void Removefactor(int id)
    {
      gtSAMgraph2.remove(id);
    }
    void Removekey(int id)
    {
      initialEstimate2.erase(id);
    }

    void StartOptimiz(int factor_num)
    {
      // 兜底：剔除引用了已不存在 key 的因子（滑窗删除顺序万一有遗漏时，
      // 防止 LevenbergMarquardtOptimizer 构造时抛 ValuesKeyDoesNotExist）。
      // 只剔除"不安全"的因子，正常因子全部保留。
      NonlinearFactorGraph clean;
      for (size_t i = 0; i < gtSAMgraph2.size(); ++i) {
        if (!gtSAMgraph2.at(i)) continue;  // 已被 remove 的空位
        const Factor& f = *gtSAMgraph2.at(i);
        bool ok = true;
        for (gtsam::Key key : f.keys()) {
          if (!initialEstimate2.exists(key)) { ok = false; break; }
        }
        if (ok) clean.add(gtSAMgraph2.at(i));
      }

      // 迭代上限与收敛容差从 YAML 注入。原先固定 30/70 次跑满，目标多时
      // 每次迭代都要解更大的线性系统，造成 40~80ms 耗时尖峰；加了相对误差
      // 容差后收敛即停，通常几轮就退出，尖峰显著下降而精度几乎不变。
      LevenbergMarquardtParams parameters;
      parameters.maxIterations = lm_max_iter;
      parameters.relativeErrorTol = lm_rel_tol;
      parameters.absoluteErrorTol = 1e-8;
      LevenbergMarquardtOptimizer optimizer(clean, initialEstimate2, parameters);
      Values optimized = optimizer.optimize();
      result = optimized;
      // Reuse the last optimized state as the next iteration's linearization point.
      // Without this, active variables restart from stale pre-optimization guesses.
      initialEstimate2 = optimized;
    }
  };
}
