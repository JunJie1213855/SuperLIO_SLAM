
#ifndef OctVoxMap_HPP_
#define OctVoxMap_HPP_

#include <Eigen/Core>
#include <cstring>
#include <execution>
#include <iostream>
#include <list>
#include <memory>
#include <queue>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include "HKNN_list60_gem.h"
#include "tsl/robin_map.h"

namespace weg_lio {

/**
 * @brief 维护最多五个近邻的固定容量候选集合。
 *
 * @par 核心 API / 数据
 * - reset() 清空候选；try_insert() 用更近点替换最远项。
 * - points_/dist2_/count 保存候选；max_dist2() 提供最远距离平方。
 *
 * @par 职责与约定
 * points_ 是无序候选而非距离排序结果，最近点需显式比较 dist2_。
 * 当前展开的最远项更新实现要求 K=5；每个并行查询任务持有自己的实例。
 *
 * @par 使用示例
 * @code{.cpp}
 * weg_lio::KNNHeap<5, BASIC::V3> nearest;
 * nearest.try_insert(distance_squared, candidate);
 * const auto count = nearest.count;
 * @endcode
 */
template <int K, typename Point>
class KNNHeap {
 public:
  // ==================== 核心 API ====================
  /*! 构造空的近邻候选堆并清空距离数组。 */
  KNNHeap() : count(0), worst_(0), max_dist2_(0.0f) { memset(dist2_, 0, sizeof(dist2_)); }

  /*! 清空候选计数、最远项索引及距离缓存。 */
  void reset() {
    count = 0;
    worst_ = 0;
    max_dist2_ = 0.0f;
    memset(dist2_, 0, sizeof(dist2_));
  }

 public:
  // ==================== 核心成员 ====================
  // 已插入的有效候选数，范围为 [0, K]
  uint8_t count;
  // 当前最远候选在 points_/dist2_ 中的下标，堆满后维护
  uint8_t worst_;
  // 当前最远候选的距离平方；空堆时为 0
  float max_dist2_;
  // 各候选到查询点的距离平方，与 points_ 同下标且不保证有序
  float dist2_[K];
  // 各候选点在当前参考系中的坐标，与 dist2_ 同下标
  std::array<Point, K> points_;

 public:
  // ==================== 核心 API ====================
  /*! 尝试插入一个候选点；未满时直接插入，已满时仅替换更远的当前最远项。
   * @param dist2 候选点到查询点的距离平方
   * @param pt 候选点坐标
   * @note 已满时的最远项展开更新实现要求 K=5。
   */
  inline void try_insert(float dist2, const Point& pt) {
    const bool not_full = (count < K);
    const bool should_insert = not_full || (dist2 < max_dist2_);

    if (should_insert) {
      const uint8_t insert_idx = not_full ? count : worst_;

      dist2_[insert_idx] = dist2;
      points_[insert_idx] = pt;

      if (not_full) {
        count++;
        if (dist2 > max_dist2_) {
          max_dist2_ = dist2;
          worst_ = insert_idx;
        }
      } else {
        update_worst_unrolled();
      }
    }
  }

 private:
  // ==================== 内部 API ====================
  /*! 扫描 K=5 个候选，重新确定最远项下标及其距离平方。 */
  inline void update_worst_unrolled() {
    float d0 = dist2_[0], d1 = dist2_[1], d2 = dist2_[2], d3 = dist2_[3], d4 = dist2_[4];

    uint8_t idx01 = d0 > d1 ? 0 : 1;
    float max01 = d0 > d1 ? d0 : d1;

    uint8_t idx23 = d2 > d3 ? 2 : 3;
    float max23 = d2 > d3 ? d2 : d3;

    uint8_t idx0123 = max01 > max23 ? idx01 : idx23;
    float max0123 = max01 > max23 ? max01 : max23;

    worst_ = max0123 > d4 ? idx0123 : 4;
    max_dist2_ = max0123 > d4 ? max0123 : d4;
  }

 public:
  /*! 返回当前最远候选的距离平方。 */
  inline float max_dist2() const { return max_dist2_; }
};

/// @brief 八叉树体素地图中的单个体素，内部采用大体素，然后 8 个子体素，深度只有 1，不可以再分裂了
/// @tparam Point
/**
 * @brief 一个根体素内固定八个子体素的几何点汇聚单元。
 *
 * @par 核心 API / 数据
 * - AddPoint()：向指定子体素融合点，受数量和距离门限约束。
 * - getPoint()：读取已初始化子体素的均值点。
 *
 * @par 职责与约定
 * local_idx 由地图索引计算，必须位于 [0,7]；对象仅保存几何与计数。
 * 融合次数上限和距离门限定义于本类，地图插入线程负责写入同步。
 *
 * @par 使用示例
 * @code{.cpp}
 * weg_lio::OctVox<BASIC::V3> voxel(point, 0);
 * BASIC::V3 mean;
 * const bool present = voxel.getPoint(0, mean);
 * @endcode
 */
template <typename Point>
class OctVox {
 public:
  // ==================== 核心 API ====================
  /*! 用第一个点初始化指定子体素，其余七个子体素保持未初始化。
   * @param pt 第一个点的坐标
   * @param local_idx 子体素局部编号，范围 [0, 7]
   */
  OctVox(const Point& pt, uint8_t local_idx) {
    // 初始化，设置初始化掩膜
    counts_.fill(UNINIT_MASK);

    // 记录初始化点的局部索引和计数
    points_[local_idx] = pt;
    counts_[local_idx] = 1;
  }

  /*! 释放体素几何存储；无动态成员。 */
  ~OctVox() {}

  /*! 向指定子体素融合一个点，并更新在线均值。
   * @param pt 当前参考系中的新点
   * @param local_idx 子体素局部编号，范围 [0, 7]
   * @note 已满 20 点，或新点距当前均值超过 0.1 m 时忽略该点。
   */
  void AddPoint(const Point& pt, uint8_t local_idx) {
    uint8_t& count = counts_[local_idx];
    Point& stored_point = points_[local_idx];

    // 体素为空，存入第一个点
    if (count == UNINIT_MASK) {
      stored_point = pt;
      count = 1;
      return;
    }

    // 大于 20 个点
    if (count >= MAX_POINTS_PER_SUBVOXEL)
      return;
    // 距离阈值大于 0.1 m 拒绝融合
    if ((pt - stored_point).squaredNorm() > DISTANCE_THRESHOLD_SQ)
      return;
    // 记录新的均值和计数
    stored_point = (stored_point * count + pt) / (count + 1);
    ++count;
  }

  /*! 读取指定子体素的均值点。
   * @param local_idx 子体素局部编号，范围 [0, 7]
   * @param pt 输出子体素的当前均值点
   * @return 该子体素已初始化时返回 true；未初始化时不修改 pt 并返回 false
   */
  bool getPoint(const uint8_t local_idx, Point& pt) const {
    // 如果只是掩膜，则未找到
    if (counts_[local_idx] == UNINIT_MASK)
      return false;
    // 反之则返回对应索引的点
    pt = points_[local_idx];
    return true;
  }

 public:
  // ==================== 核心常量与成员 ====================
  // 子体素未初始化时的计数值
  static constexpr uint8_t UNINIT_MASK = 0x00;
  // 单个子体素参与均值融合的最大点数
  static constexpr uint8_t MAX_POINTS_PER_SUBVOXEL = 20;
  // 新点与当前均值的最大允许距离平方，对应 0.1 m
  static constexpr double DISTANCE_THRESHOLD_SQ = 0.1 * 0.1;

  // 八个子体素的点数量计数，0 表示未初始化
  std::array<uint8_t, 8> counts_;

  // 八个子体素当前保存的均值点
  std::array<Point, 8> points_;
};

/**
 * @brief 以哈希根体素和八子体素组织的有界几何地图。
 *
 * @par 核心 API / 数据
 * - Options/SetOptions() 设置根体素分辨率和容量。
 * - insert() 插入参考系中的点；getTopK() 为点到面观测查询近邻。
 * - getMap()/resetMap()/clear() 导出、替换和清空几何内容。
 * - reset_max_group()/decrease_max_group() 管理本次观测的候选搜索范围。
 *
 * @par 职责与约定
 * 所有点及查询必须处于同一参考系；写入、清空和查询阶段由上层隔离。
 * 并行近邻查询期间保持地图内容和搜索范围稳定；Ptr 可共享地图所有权。
 * 复制地图内容使用 getMap()/insert()，类内部哈希表保存链表迭代器。
 * 文件保存通过 MapRecorder 完成，地图对象专注几何存储与搜索。
 *
 * @par 使用示例
 * @code{.cpp}
 * using Map = weg_lio::LocalVoxelMap;
 * Map map(Map::Options{.5f, 1000000});
 * map.insert(world_points);
 * weg_lio::KNNHeap<5, BASIC::V3> neighbors;
 * map.getTopK(query, neighbors);
 * @endcode
 */
template <typename Point, typename Scalar>
class OctVoxMap {
 public:
  using Ptr = std::shared_ptr<OctVoxMap>;
  using KEY = Eigen::Vector3i;
  using Points = std::vector<Point, Eigen::aligned_allocator<Point>>;
  using KNNHeapType = KNNHeap<5, Point>;
  using OctVoxType = OctVox<Point>;

  // 体素参数，包括分辨率和预留容量
  /**
   * @brief OctVoxMap 根体素尺度与容量构造参数。
   *
   * @par 核心 API / 数据
   * resolution 是米制边长；capacity 是根体素数量限制，二者应为正。
   * 构造地图时传入，前端配置校验由 LioConfig 完成。
   *
   * @par 职责与约定
   * 地图建立后更改分辨率需同时重建内容，避免原有索引与新尺度不一致。
   *
   * @par 使用示例
   * @code{.cpp}
   * weg_lio::LocalVoxelMap map({.5f, 2000000});
   * @endcode
   */
  struct Options {
    float resolution = 0.5;
    std::size_t capacity = 1000000;

    Options(float __resolution, std::size_t __capacity) {
      resolution = __resolution;
      capacity = __capacity;
    }
  };

  // ==================== 核心 API ====================
  // 初始化
  /*! 构造默认分辨率和容量的地图，并预计算近邻分组搜索表。 */
  OctVoxMap() {
    // 记录近邻点云搜索点的七十点
    flat_search_ptrs_.reserve(flat_search_order_offsets.size());
    for (std::size_t i = 0; i < flat_search_order_offsets.size(); i++) {
      uint16_t start = flat_search_order_offsets[i];
      flat_search_ptrs_.push_back(const_cast<uint8_t*>(flat_search_order.data() + start));
    }
    group_idx_max_ = flat_search_order_offsets.size() - 1;
  }

  /*! 释放根体素链表及哈希索引。 */
  ~OctVoxMap() {
    grids_.clear();
    data_.clear();
  }

  /*! 以指定根体素尺度和容量构造地图。
   * @param options 根体素边长（米）与根体素容量上限
   */
  OctVoxMap(Options options) {
    SetOptions(options);
    std::cout << " ---> OctVoxMap init. Resolution: " << resolution_ << " Capacity: " << capacity_
              << std::endl;
    flat_search_ptrs_.reserve(flat_search_order_offsets.size());
    for (std::size_t i = 0; i < flat_search_order_offsets.size(); i++) {
      uint16_t start = flat_search_order_offsets[i];
      flat_search_ptrs_.push_back(const_cast<uint8_t*>(flat_search_order.data() + start));
    }
    group_idx_max_ = flat_search_order_offsets.size() - 1;
  }

  /*! 设置根体素与子体素分辨率及容量；分辨率应在清空或重建地图时修改。 */
  void SetOptions(const Options& options) {
    resolution_ = options.resolution;
    capacity_ = options.capacity;
    inv_resolution_ = 1.0 / resolution_;
    sub_resolution_ = resolution_ / 2.0;
    sub_inv_resolution_ = 1.0 / sub_resolution_;
  }

  /*! 将一组参考系点插入地图，并按容量淘汰最久未访问的根体素。
   * @param cloud_world 待插入点云；必须与后续查询处于同一参考系
   * @note 点按 resolution/2 的八个子体素聚合；每个子体素最多融合 20 点，
   *       距当前均值超过 0.1 m 的点不会融合。
   */
  void insert(const Points& cloud_world);
  /*! 向标准输出打印当前根体素数量和容量。 */
  void printInfo() const;
  /*! 导出所有已初始化子体素的均值点为扁平 x,y,z 数组。
   * @param output 输出向量，调用时会被清空并写入 3 的倍数个 float
   */
  void getMap(std::vector<float>&) const;
  /*! 用扁平 x,y,z 数组重建地图内容，并在随后若干次插入中暂缓写入。
   * @param input 新地图点坐标；为空时直接返回、不改动地图
   */
  void resetMap(const std::vector<float>&);
  /*! 清空几何内容和哈希索引，但保留配置与搜索表。 */
  void clear();

  /*! 查询给定点最接近的至多五个已初始化子体素点。
   * @param point 当前参考系中的查询点
   * @param top_K 候选堆；调用前应 reset() 或为新对象，结果直接写入该堆
   * @note 按预计算 HKNN 邻域分组搜索，候选堆已满且距离满足下界时提前终止。
   */
  void getTopK(const Point& point, KNNHeapType& top_K) const;

  /*! 使用 19 个相邻根体素穷举近邻，作为 getTopK() 的另一查询路径。
   * @param point 当前参考系中的查询点
   * @param top_K 候选堆；调用前应 reset() 或为新对象
   * @note 与 getTopK() 互为不同的邻域搜索策略，无 HKNN 分组早停。
   */
  void getTopK_VN(const Point& point, KNNHeapType& top_K) const;

  /*! 恢复完整的 HKNN 近邻分组搜索范围，供每轮观测查询前调用。 */
  void reset_max_group() { group_idx_max_ = flat_search_order_offsets.size() - 1; }

  /*! 缩小 HKNN 分组搜索范围，最小保留前五组。 */
  void decrease_max_group() {
    if (group_idx_max_ > 4)
      group_idx_max_--;
  }

  // size_t getMemoryUsageBytes() const {
  //   size_t bytes = 0;
  //   bytes += sizeof(*this);
  //   bytes += data_.size() * (sizeof(KEY) + sizeof(OctVoxType)
  //                           + sizeof(void*) * 2); // list node pointers
  //   bytes += grids_.size() * (sizeof(KEY) + sizeof(DATA_ITER)
  //                             + sizeof(size_t)); // hash & pair overhead
  //   bytes += grids_.bucket_count() * sizeof(void*); // bucket array
  //   bytes += flat_search_ptrs_.capacity() * sizeof(uint8_t*);
  //   return bytes;
  // }

 private:
  // ==================== 核心成员 ====================
  // 根体素边长（米），每个根体素划分为 2x2x2 个子体素
  float resolution_ = 0.5;
  // 根体素边长的倒数，用于整数索引换算
  float inv_resolution_ = 1.0;
  // 子体素边长，等于根体素边长的一半
  float sub_resolution_ = 0.25;
  // 子体素边长的倒数，用于取整得到子体素索引
  float sub_inv_resolution_ = 4.0;
  // 根体素数量上限，超出后淘汰链表尾部最久未访问的项
  std::size_t capacity_ = 1000000;

  // resetMap() 后暂缓 insert() 的冷却标志
  bool reset_map_ = false;
  // 冷却期间还需跳过的 insert() 次数
  int reset_map_count_ = 0;

  // getTopK_VN() 使用的三维 19 邻域根体素整数偏移
  const KEY nearby_grids_[19] = {KEY(0, 0, 0),  KEY(-1, -1, 0), KEY(-1, 0, 0), KEY(-1, 1, 0),
                                 KEY(0, -1, 0), KEY(0, 1, 0),   KEY(1, -1, 0), KEY(1, 0, 0),
                                 KEY(1, 1, 0),  KEY(0, 0, -1),  KEY(1, 0, -1), KEY(-1, 0, -1),
                                 KEY(0, 1, -1), KEY(0, -1, -1), KEY(0, 0, 1),  KEY(1, 0, 1),
                                 KEY(-1, 0, 1), KEY(0, 1, 1),   KEY(0, -1, 1)};

  /// HashShiftMix 哈希索引
  /**
   * @brief 地图内部三维整数根体素索引的哈希函数。
   *
   * @par 核心 API / 数据
   * operator()(KEY) 将 x/y/z 合成为哈希值，实际键身份仍由完整 KEY 比较。
   *
   * @par 职责与约定
   * 供 grids_ 内部使用；索引计算与几何分辨率由 OctVoxMap 负责。
   *
   * @par 使用示例
   * @code{.cpp}
   * const std::size_t bucket = HASH_VEC{}(KEY(1, 2, 3));
   * @endcode
   */
  struct HASH_VEC {
    std::size_t operator()(const KEY& v) const {
      size_t h = static_cast<size_t>(v[0]);
      h ^= v[1] * 0x9e3779b9 + (h << 6) + (h >> 2);
      h ^= v[2] * 0x85ebca6b + (h << 6) + (h >> 2);
      return h;
    }
  };

  using DATA_LIST = std::list<std::pair<KEY, OctVoxType>>;
  using DATA_ITER = typename DATA_LIST::iterator;

  // 根体素链表，新插入或更新的项移到 front，back 为淘汰候选
  DATA_LIST data_;
  // 根体素整数键到 data_ 节点的哈希索引（比 std::unordered_map 缓存亲和性更好）
  tsl::robin_map<KEY, DATA_ITER, HASH_VEC> grids_;

  // 扁平化预计算的分组搜索表，保存 HKNN 搜索顺序中各分组的起止指针
  std::vector<uint8_t*> flat_search_ptrs_;
  // 当前允许搜索的最大 HKNN 分组索引，供提前终止
  int group_idx_max_;
};

template <typename Point, typename Scalar>
void OctVoxMap<Point, Scalar>::insert(const Points& cloud_world) {
  // 是否重置地图
  if (reset_map_) {
    reset_map_count_--;
    if (reset_map_count_ > 0) {
      std::cout << "OctVoxMap::insert skip: reset_map_count_ = " << reset_map_count_ << std::endl;
      return;
    }
    reset_map_ = false;
  }

  // 将新增的世界地图点插入
  for (auto& pt : cloud_world) {
    // 键值 = [pt / resolution]
    KEY fine_key = (pt * sub_inv_resolution_).array().floor().template cast<int>();
    // 大体素坐标
    KEY key;
    key[0] = fine_key[0] >> 1;
    key[1] = fine_key[1] >> 1;
    key[2] = fine_key[2] >> 1;

    // 子体素坐标
    uint8_t dx = fine_key[0] & 1;
    uint8_t dy = fine_key[1] & 1;
    uint8_t dz = fine_key[2] & 1;
    uint8_t local_idx = (dz << 2) | (dy << 1) | dx;

    auto iter = grids_.find(key);

    // LRU 插入逻辑，找到就更新，没找到就创建
    if (iter == grids_.end())  // 如果没有对应的体素，就在哈希表 grids_ 和链表 data_ 中添加先添加
    {
      data_.emplace_front(std::piecewise_construct, std::forward_as_tuple(key),
                          std::forward_as_tuple(pt, local_idx));
      grids_.insert(std::make_pair(key, data_.begin()));

      if (data_.size() >= capacity_)  // 没有容量了，删除尾部不常用的缓存数据，再进行插入
      {
        grids_.erase(data_.back().first);
        data_.pop_back();
      }
    } else  // 如果存在对应的体素，就添加对应的数据，并且将其移动到链表头部
    {
      iter->second->second.AddPoint(pt, local_idx);
      data_.splice(data_.begin(), data_, iter->second);
    }
  }
}

template <typename Point, typename Scalar>
void OctVoxMap<Point, Scalar>::getTopK(const Point& point, KNNHeapType& top_K) const {
  // 体素键值
  const KEY fine_key = (point * sub_inv_resolution_).array().floor().template cast<int>();
  // 大体素键值
  KEY key;
  key[0] = fine_key[0] >> 1;
  key[1] = fine_key[1] >> 1;
  key[2] = fine_key[2] >> 1;

  // 小体素键值
  const int dx = fine_key[0] & 1;
  const int dy = fine_key[1] & 1;
  const int dz = fine_key[2] & 1;
  const int local_idx = (dz << 2) | (dy << 1) | dx;

  // 对称轴
  const KEY mirror_axis = KEY(1 - (dx << 1), 1 - (dy << 1), 1 - (dz << 1));

  const int pre_voxel_ptr_size = 8;
  OctVoxType* top_voxels_2_search[pre_voxel_ptr_size];
  std::fill_n(top_voxels_2_search, pre_voxel_ptr_size, nullptr);

  for (uint8_t i = 0; i < pre_voxel_ptr_size; ++i) {
    KEY delta_key = mirror_axis.cwiseProduct(HKNN_neighbor_voxel[i]);
    KEY n_key = key + delta_key;
    if (auto iter = grids_.find(n_key); iter != grids_.end()) {
      top_voxels_2_search[i] = &iter->second->second;
    }
  }

  Point __sub_point;

  for (int group_idx = 0; group_idx < group_idx_max_; ++group_idx) {
    const uint8_t* group_it = flat_search_ptrs_[group_idx];
    const uint8_t* group_end = flat_search_ptrs_[group_idx + 1];

    while (group_it < group_end) {
      const uint8_t neighbor_idx = *group_it++;
      uint8_t data_size = *group_it++;

      if (neighbor_idx < pre_voxel_ptr_size) {
        OctVoxType* voxel_ptr = top_voxels_2_search[neighbor_idx];
        if (voxel_ptr) {
          while (data_size--) {
            uint8_t _local_idx = (*group_it++) ^ local_idx;
            if (voxel_ptr->getPoint(_local_idx, __sub_point)) {
              const float dist2 = (__sub_point - point).squaredNorm();
              top_K.try_insert(dist2, __sub_point);
            }
          }
        } else
          group_it += data_size;
        continue;
      }

      KEY delta_key = mirror_axis.cwiseProduct(HKNN_neighbor_voxel[neighbor_idx]);
      const KEY n_key = key + delta_key;

      if (auto iter = grids_.find(n_key); iter != grids_.end()) {
        OctVoxType* voxel_ptr = &iter->second->second;
        while (data_size--) {
          const uint8_t _local_idx = (*group_it++) ^ local_idx;
          if (voxel_ptr->getPoint(_local_idx, __sub_point)) {
            float dist2 = (__sub_point - point).squaredNorm();
            top_K.try_insert(dist2, __sub_point);
          }
        }
      } else
        group_it += data_size;
    }

    if (top_K.count == 5)
      if (top_K.max_dist2_ < orders_min_dis2[group_idx]) {
        break;
      }
  }
}

template <typename Point, typename Scalar>
void OctVoxMap<Point, Scalar>::getTopK_VN(const Point& point, KNNHeapType& top_K) const {
  KEY key = (point * inv_resolution_).array().floor().template cast<int>();

  std::vector<OctVoxType*> voxels_2_search;
  voxels_2_search.reserve(19);
  for (std::size_t i = 0; i < 19; ++i) {
    KEY n_key = key + nearby_grids_[i];
    if (auto iter = grids_.find(n_key); iter != grids_.end()) {
      voxels_2_search.emplace_back(&iter->second->second);
    }
  }

  Point pt;
  for (auto& voxel : voxels_2_search) {
    for (uint8_t _i = 0; _i < 8; ++_i) {
      if (!voxel->getPoint(_i, pt))
        continue;
      float dist2 = (pt - point).squaredNorm();
      top_K.try_insert(dist2, pt);
    }
  }
}

template <typename Point, typename Scalar>
void OctVoxMap<Point, Scalar>::getMap(std::vector<float>& output) const {
  size_t total_points = data_.size() * 8;
  // 预留空间
  output.clear();
  output.reserve(total_points * 3);

  Point point;
  float pcl_point[3];

  // 遍历 data 数据
  for (const auto& voxel_pair : data_) {
    const OctVoxType& voxel = voxel_pair.second;
    for (uint8_t i = 0; i < 8; ++i) {
      if (!voxel.getPoint(i, point))
        continue;
      // 插入数据
      pcl_point[0] = static_cast<float>(point.x());
      pcl_point[1] = static_cast<float>(point.y());
      pcl_point[2] = static_cast<float>(point.z());
      output.push_back(pcl_point[0]);
      output.push_back(pcl_point[1]);
      output.push_back(pcl_point[2]);
    }
  }
}

// 重置地图
template <typename Point, typename Scalar>
void OctVoxMap<Point, Scalar>::resetMap(const std::vector<float>& input) {
  if (input.empty())
    return;

  clear();
  size_t num_points = input.size() / 3;

  Points cloud_world;
  cloud_world.reserve(num_points);

  for (size_t i = 0; i < num_points; ++i) {
    Point point(input[i * 3], input[i * 3 + 1], input[i * 3 + 2]);
    cloud_world.push_back(point);
  }

  insert(cloud_world);

  reset_map_ = true;
  reset_map_count_ = 10;
}

// 清除相关数据
template <typename Point, typename Scalar>
void OctVoxMap<Point, Scalar>::clear() {
  grids_.clear();
  data_.clear();
}

template <typename Point, typename Scalar>
void OctVoxMap<Point, Scalar>::printInfo() const {
  std::cout << " ---> OctVoxMap info. Size: " << data_.size() << " Capacity: " << capacity_
            << std::endl;
}

}  // namespace weg_lio

#endif
