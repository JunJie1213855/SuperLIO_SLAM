#include "OfflineSession.hpp"
#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>
#include <algorithm>
#include <mutex>
#include <stdexcept>

namespace py = pybind11;

namespace {
class PythonSession {
public:
  py::array_t<double> run(const std::map<std::string, std::string> &options,
                          bool save_map, bool incremental, const py::function &log,
                          const py::function &cancel) {
    std::vector<double> poses;
    {
      py::gil_scoped_release release;
      auto lock = lockSession();
      poses = session_.run(options, save_map, incremental, [&](const std::string &line) {
        py::gil_scoped_acquire acquire;
        log(line);
      }, [&] {
        py::gil_scoped_acquire acquire;
        return cancel().cast<bool>();
      });
    }
    py::array_t<double> result({static_cast<py::ssize_t>(poses.size() / 12),
                                py::ssize_t{3}, py::ssize_t{4}});
    std::copy(poses.begin(), poses.end(), result.mutable_data());
    return result;
  }

  void commit(const std::string &result) {
    auto lock = lockSession();
    session_.commit(result);
  }

  void discard() {
    auto lock = lockSession();
    session_.discard();
  }

private:
  std::unique_lock<std::mutex> lockSession() {
    std::unique_lock lock(mutex_, std::try_to_lock);
    if (!lock) throw std::runtime_error("Offline RPGO Session is busy");
    return lock;
  }

  std::mutex mutex_;
  rpgo::OfflineSession session_;
};
} // namespace

PYBIND11_MODULE(_rpgo_offline, module) {
  module.def("capabilities", &rpgo::offlineCapabilities);
  py::class_<PythonSession>(module, "OfflineSession")
      .def(py::init<>())
      .def("run", &PythonSession::run)
      .def("commit", &PythonSession::commit)
      .def("discard", &PythonSession::discard);
}
