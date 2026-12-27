#include "rpgo/utils/Logger.h"

#include <gtsam/base/GenericValue.h>
#include <gtsam/base/Lie.h>
#include <gtsam/base/Matrix.h>
#include <gtsam/base/Value.h>
#include <gtsam/base/Vector.h>
#include <gtsam/base/types.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/Values-inl.h>
#include <gtsam/slam/BetweenFactor.h>

#include <fstream>

#include "rpgo/utils/TypeUtils.h"

using gtsam::BetweenFactor;
using gtsam::GenericValue;
using gtsam::Matrix6;
using gtsam::NonlinearFactorGraph;
using gtsam::Point3;
using gtsam::Pose3;
using gtsam::SharedNoiseModel;
using gtsam::Values;

using std::cout;
using std::endl;
using std::fstream;
using std::invalid_argument;

namespace rpgo::detail {

namespace log_impl {

FormattedLog::FormattedLog(log_level_t level, const std::string& msg)
    : level_(level) {
  ss_.reset(new std::stringstream());
  *ss_ << msg;
}

FormattedLog::~FormattedLog() {
  switch (level_) {
    case WARNING:
      std::cout << "\033[1;33m" << ss_->str() << "\033[0m" << std::endl;
      break;
    case INFO:
      std::cout << "\033[32m" << ss_->str() << "\033[0m" << std::endl;
      break;
    default:
      std::cout << ss_->str() << std::endl;
      break;
  }
}

}  // namespace log_impl

void writeG2o(const NonlinearFactorGraph& graph,
              const Values& estimate,
              const std::string& filename) {
  fstream stream(filename.c_str(), fstream::out);

  // save 3D poses
  for (const auto& key_value : estimate) {
    auto p = dynamic_cast<const GenericValue<Pose3>*>(&key_value.value);
    if (!p) continue;
    const Pose3& pose = p->value();
    const Point3 t = pose.translation();
    const auto q = pose.rotation().toQuaternion();
    stream << "VERTEX_SE3:QUAT " << key_value.key << " " << t.x() << " "
           << t.y() << " " << t.z() << " " << q.x() << " " << q.y() << " "
           << q.z() << " " << q.w() << endl;
  }

  // save 3D landmarks
  for (const auto& key_value : estimate) {
    auto p = dynamic_cast<const GenericValue<Point3>*>(&key_value.value);
    if (!p) continue;
    const Point3& point = p->value();
    stream << "VERTEX_TRACKXYZ " << key_value.key << " " << point.x() << " "
           << point.y() << " " << point.z() << endl;
  }

  // save 3D edges
  for (const auto& factor_ : graph) {
    auto factor3D = factor_pointer_cast<BetweenFactor<Pose3>>(factor_);
    if (factor3D) {
      SharedNoiseModel model = factor3D->noiseModel();
      auto gaussianModel =
          factor_pointer_cast<gtsam::noiseModel::Gaussian>(model);
      if (!gaussianModel) {
        model->print("model\n");
        throw invalid_argument("writeG2o: invalid noise model!");
      }
      Matrix6 Info = gaussianModel->R().transpose() * gaussianModel->R();
      const Pose3 pose3D = factor3D->measured();
      const Point3 p = pose3D.translation();
      const auto q = pose3D.rotation().toQuaternion();
      stream << "EDGE_SE3:QUAT " << factor3D->key1() << " " << factor3D->key2()
             << " " << p.x() << " " << p.y() << " " << p.z() << " " << q.x()
             << " " << q.y() << " " << q.z() << " " << q.w();

      Matrix6 InfoG2o = Eigen::MatrixXd::Identity(6, 6);
      InfoG2o.block<3, 3>(0, 0) = Info.block<3, 3>(3, 3);  // cov translation
      InfoG2o.block<3, 3>(3, 3) = Info.block<3, 3>(0, 0);  // cov rotation
      InfoG2o.block<3, 3>(0, 3) = Info.block<3, 3>(0, 3);  // off diagonal
      InfoG2o.block<3, 3>(3, 0) = Info.block<3, 3>(3, 0);  // off diagonal

      for (size_t i = 0; i < 6; i++) {
        for (size_t j = i; j < 6; j++) {
          stream << " " << InfoG2o(i, j);
        }
      }
      stream << endl;
    }
  }
  stream.close();
}
}  // namespace rpgo::detail
