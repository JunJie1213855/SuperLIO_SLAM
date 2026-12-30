#pragma once
#include <string>
#include <vector>

#include "lio/LioConfig.h"
#include "lio/LioFrontend.h"

namespace weg_lio {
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
 * weg_lio::MapRecorder recorder(config.recorder);
 * if (auto saved = recorder.record(frontend.frame(), state); !saved) { } // 处理错误
 * if (auto saved = recorder.finish(); !saved) { } // 处理错误
 * @endcode
 */
class MapRecorder {
 public:
  // ==================== 核心 API ====================
  /*! 以地图保存配置建立记录器。
   * @param config 输出目录/文件名、点云选择、体素尺度和分片间隔
   * @throws std::invalid_argument 已启用保存但 save_interval 为 0 时抛出
   */
  explicit MapRecorder(MapRecorderConfig config);
  /*! 将当前帧点云按给定导航位姿变换到参考系，追加到待写缓冲并按间隔写分片。
   * @param frame 当前帧；filter=false 使用完整去畸变点云，true 使用 mapping 点云
   * @param state 当前参考系中的导航状态，提供位姿变换
   * @return 保存操作结果；关闭记录时返回成功，失败时 error 拥有错误说明
   * @note finish() 成功后继续 record() 会返回失败结果。
   */
  SaveResult record(const FrameData& frame, const NavState& state);
  /*! 刷新缓冲、合并本会话分片并写出最终 PCD 地图。
   * @return 保存结果；已经成功结束时保持幂等，失败时可在修复后重试
   * @note 负 save_interval 使用内存累计并始终对最终地图做体素滤波。
   */
  SaveResult finish();

 private:
  // ==================== 核心 API ====================
  /*! 把 pending_ 强制写为一个新分片并清空待写缓冲。 */
  void flush();
  /*! 按需体素滤波后，通过同目录临时文件写入最终 PCD 并原子重命名。 */
  void writeFinal(const BASIC::CloudPtr& cloud, bool filter);
 private:
  // ==================== 核心成员 ====================
  // 构造时保存的记录配置
  const MapRecorderConfig config_;
  // 尚未写入分片或最终地图的参考系点云缓冲
  BASIC::CloudPtr pending_ = std::make_shared<BASIC::PointCloudType>();
  // 本次保存会话独有的 PCD/run_* 分片子目录，首次 flush() 时创建
  std::filesystem::path fragments_directory_;
  // 本次会话已写出的分片路径列表，finish() 只合并这些文件
  std::vector<std::filesystem::path> fragments_;
  // pending_ 中累计的已入图扫描数，用于触发 save_interval
  std::size_t pending_scans_ = 0;
  // 最终地图是否已经成功写出；成功后阻止继续记录
  bool finished_ = false;
};
}  // namespace weg_lio
