#pragma once
#include <string>
#include <vector>

#include "lio/LioConfig.h"
#include "lio/LioFrontend.h"

namespace LI2Sup {
/**
 * @brief 必须显式检查的地图 I/O 结果，携带拥有存储的错误说明。
 *
 * @par 核心 API / 数据
 * - success/operator bool() 表示操作是否成功；error 保存错误文本。
 * - 类型级 nodiscard 防止调用方忽略保存失败。
 *
 * @par 职责与约定
 * 按值返回，error 不借用异常对象或临时字符串；关闭记录和空会话可成功且不写文件。
 *
 * @par 使用示例
 * @code{.cpp}
 * if (auto result = recorder.finish(); !result) {
 *   const std::string& message = result.error;
 * }
 * @endcode
 */
struct [[nodiscard("Check map I/O results")]] SaveResult {
  bool success = true;
  std::string error;
  explicit operator bool() const {
    return success;
  }
};

/**
 * @brief 按会话累计并保存前端点云，管理分片写入与最终地图合并。
 *
 * @par 核心 API / 数据
 * - record()：将帧末 IMU 系点云按 NavState 变换后累计，按间隔写分片。
 * - finish()：刷新尾部、合并本会话分片、写最终地图；重复成功调用保持幂等。
 * - SaveResult：将文件系统和 PCL I/O 错误交给调用方检查。
 *
 * @par 职责与约定
 * 单线程同步 I/O；关闭记录时调用直接成功返回。
 * 正间隔写入 PCD/run_* 会话子目录，负间隔保留内存累计模式。
 * 最终文件经同目录临时文件重命名写入；合并列表仅包含本对象产生的分片。
 * finish() 成功后会话结束，后续 record() 返回错误；失败结果的 error 拥有字符串存储。
 *
 * @par 使用示例
 * @code{.cpp}
 * LI2Sup::MapRecorder recorder(config.recorder);
 * if (auto saved = recorder.record(frontend.frame(), state); !saved) { } // 处理错误
 * if (auto saved = recorder.finish(); !saved) { } // 处理错误
 * @endcode
 */
class MapRecorder {
 public:
  explicit MapRecorder(MapRecorderConfig config);
  SaveResult record(const FrameData& frame, const NavState& state);
  SaveResult finish();

 private:
  void flush();
  void writeFinal(const BASIC::CloudPtr& cloud, bool filter);
  const MapRecorderConfig config_;
  BASIC::CloudPtr pending_ = std::make_shared<BASIC::PointCloudType>();
  std::filesystem::path fragments_directory_;
  std::vector<std::filesystem::path> fragments_;
  std::size_t pending_scans_ = 0;
  bool finished_ = false;
};
}  // namespace LI2Sup
