/**
 * Fast-Planner 中的 A* 路径搜索模块
 *
 * 主要内容：
 *
 * 1. Node
 *      A* 搜索节点
 *
 * 2. NodeComparator0
 *      OPEN 集优先队列比较器
 *
 * 3. matrix_hash0
 *      Eigen 向量的哈希函数
 *
 * 4. NodeHashTable0
 *      根据离散空间索引快速查询节点
 *
 * 5. Astar
 *      A* 路径搜索器
 */


#ifndef _ASTAR_H
#define _ASTAR_H


/* ============================================================
 * 1. 头文件
 * ============================================================ */

// Eigen 数学库
//
// 用于：
// Vector3i
// Vector4i
// Vector3d
#include <Eigen/Eigen>


// C++ 输入输出
#include <iostream>


// 有序 map
#include <map>


// ROS 日志
#include <ros/console.h>

// ROS 基础接口
#include <ros/ros.h>


// 字符串
#include <string>


// C++ 哈希表
#include <unordered_map>


// Fast-Planner EDT 环境
//
// EDT：Euclidean Distance Transform
//
// 可以查询：
// 某一个空间位置距离最近障碍物有多远
#include "plan_env/edt_environment.h"


// Boost 哈希相关工具
#include <boost/functional/hash.hpp>


// C++ 优先队列
//
// A* 中的 OPEN SET 使用 priority_queue 实现
#include <queue>


namespace fast_planner {


/* ============================================================
 * 2. A* 节点状态
 * ============================================================ */

/**
 * 节点已经进入 CLOSED SET。
 *
 * 含义：
 *
 * 这个节点已经被正式扩展完成。
 */
#define IN_CLOSE_SET 'a'


/**
 * 节点已经进入 OPEN SET。
 *
 * 含义：
 *
 * 节点已经被发现，
 * 但还没有正式扩展。
 */
#define IN_OPEN_SET 'b'


/**
 * 节点还没有被搜索到。
 */
#define NOT_EXPAND 'c'


/**
 * 本意应该是定义一个非常大的数。
 *
 * 但是：
 *
 *     1 >> 30
 *
 * 实际上结果是 0。
 *
 * 因为是“右移”。
 *
 * 如果本意是：
 *
 *     2^30
 *
 * 应写成：
 *
 *     1 << 30
 *
 * 所以这里很可能是原代码中的笔误。
 */
#define inf 1 >> 30



/* ============================================================
 * 3. A* 搜索节点 Node
 * ============================================================ */

/**
 * @brief A* 中的一个搜索节点
 *
 * 一个 Node 代表：
 *
 *     地图中的一个离散栅格状态
 *
 * Node 中同时保存：
 *
 * 1. 栅格索引
 * 2. 实际空间位置
 * 3. g 代价
 * 4. f 代价
 * 5. 父节点
 * 6. 节点状态
 * 7. 动态搜索时间
 */
class Node {

public:

  /* ----------------------------------------------------------
   * 空间信息
   * ---------------------------------------------------------- */

  /**
   * @brief 节点离散栅格索引
   *
   * 例如：
   *
   *     index = (23, 45, 10)
   *
   * 表示这个节点位于地图中的：
   *
   *     第 23 个 x 栅格
   *     第 45 个 y 栅格
   *     第 10 个 z 栅格
   *
   * 它主要用于：
   *
   *     搜索管理
   *     哈希查找
   *     判断节点是否访问过
   */
  Eigen::Vector3i index;


  /**
   * @brief 节点实际连续空间位置
   *
   * 例如：
   *
   *     position =
   *     (2.35, 4.72, 1.0)
   *
   * 单位通常是 m。
   *
   * 和 index 的区别：
   *
   * position：
   *     连续世界坐标
   *
   * index：
   *     离散地图索引
   */
  Eigen::Vector3d position;



  /* ----------------------------------------------------------
   * A* 代价
   * ---------------------------------------------------------- */

  /**
   * @brief g_score
   *
   * 表示：
   *
   *     从起点走到当前节点
   *     已经产生的实际累计代价
   *
   * A* 中：
   *
   *     f(n) = g(n) + h(n)
   */
  double g_score;


  /**
   * @brief f_score
   *
   * 当前节点的综合评价代价。
   *
   * Fast-Planner 中一般类似：
   *
   *     f =
   *     g +
   *     lambda_heu * h
   *
   * OPEN SET 会根据 f_score
   * 决定哪个节点优先搜索。
   */
  double f_score;



  /* ----------------------------------------------------------
   * 路径回溯
   * ---------------------------------------------------------- */

  /**
   * @brief 父节点指针
   *
   * 表示：
   *
   *     当前节点是从哪个节点扩展出来的
   *
   * 例如：
   *
   * Start
   *   ↓
   *   A
   *   ↓
   *   B
   *   ↓
   * Goal
   *
   * 那么：
   *
   * Goal.parent = B
   * B.parent    = A
   * A.parent    = Start
   *
   * 最终找到终点之后，
   * 就可以不断：
   *
   *     node = node->parent
   *
   * 回溯出完整路径。
   */
  Node* parent;



  /* ----------------------------------------------------------
   * A* 节点状态
   * ---------------------------------------------------------- */

  /**
   * @brief 当前节点属于哪种搜索状态
   *
   * 三种可能：
   *
   * NOT_EXPAND
   *
   *     尚未发现
   *
   * IN_OPEN_SET
   *
   *     已发现，
   *     但尚未正式扩展
   *
   * IN_CLOSE_SET
   *
   *     已经扩展完成
   */
  char node_state;



  /* ----------------------------------------------------------
   * 动态搜索相关信息
   * ---------------------------------------------------------- */

  /**
   * @brief 实际连续时间
   *
   * 只在 dynamic search 中使用。
   *
   * 例如：
   *
   *     time = 2.6 s
   */
  double time;


  /**
   * @brief 离散时间索引
   *
   * 类似空间：
   *
   * position -> index
   *
   * 时间也进行：
   *
   * time -> time_idx
   *
   * 例如：
   *
   * time_resolution = 0.5 s
   *
   * time = 2.6 s
   *
   * 可能：
   *
   * time_idx = 5
   */
  int time_idx;



  /* ----------------------------------------------------------
   * 构造函数
   * ---------------------------------------------------------- */

  Node() {

    // 新节点默认没有父节点
    parent = NULL;

    // 新节点默认还没有参加搜索
    node_state = NOT_EXPAND;
  }


  /**
   * Node 本身没有通过 new
   * 创建额外资源，
   * 所以析构函数为空。
   */
  ~Node(){};
};


/**
 * NodePtr：
 *
 * Node* 的别名。
 *
 * 所以后面：
 *
 *     NodePtr node;
 *
 * 等价于：
 *
 *     Node* node;
 */
typedef Node* NodePtr;

// Keep each heap key immutable. Relaxation pushes a new entry for the
// same pool node, and pop discards outdated scores and closed nodes.
class GridOpenSet {
  struct Entry {
    double score;
    NodePtr node;
    bool operator<(const Entry& other) const { return score > other.score; }
  };
  std::priority_queue<Entry> entries_;

 public:
  void push(NodePtr node) { entries_.push({node->f_score, node}); }
  void clear() { entries_ = {}; }
  NodePtr pop() {
    while (!entries_.empty()) {
      const auto entry = entries_.top();
      entries_.pop();
      if (entry.node->node_state == IN_OPEN_SET && entry.score == entry.node->f_score)
        return entry.node;
    }
    return nullptr;
  }
};



/* ============================================================
 * 4. OPEN SET 比较器
 * ============================================================ */

/**
 * @brief priority_queue 节点比较器
 *
 * OPEN SET 中需要决定：
 *
 *     哪一个节点最先被取出来？
 *
 * A* 应该优先取：
 *
 *     f_score 最小
 *
 * 的节点。
 */
class NodeComparator0 {

public:

  bool operator()(
      NodePtr node1,
      NodePtr node2) {

    /**
     * 注意：
     *
     * std::priority_queue
     * 默认是“大顶堆”。
     *
     * 这里写：
     *
     * node1->f_score
     * >
     * node2->f_score
     *
     * 会让：
     *
     * f_score 更小的节点
     *
     * 排在 priority_queue 顶部。
     */
    return
        node1->f_score
        >
        node2->f_score;
  }
};



/* ============================================================
 * 5. Eigen 向量哈希函数
 * ============================================================ */

/**
 * @brief 为 Eigen 向量计算 hash
 *
 * 为什么需要？
 *
 * std::unordered_map 默认知道怎么 hash：
 *
 *     int
 *     string
 *     ...
 *
 * 但是它不知道如何 hash：
 *
 *     Eigen::Vector3i
 *
 * 所以必须自己写一个 hash 函数。
 */
template <typename T>
struct matrix_hash0 :
    std::unary_function<T, size_t> {


  /**
   * 当 unordered_map 需要计算：
   *
   *     Eigen::Vector3i
   *
   * 对应 hash 时，
   *
   * 就会调用这个 operator()。
   */
  std::size_t operator()(
      T const& matrix) const {


    // hash 初始值
    size_t seed = 0;


    /**
     * 遍历 Eigen 向量中的每个元素。
     *
     * 例如：
     *
     * Vector3i:
     *
     *     (10,20,5)
     *
     * 那么依次处理：
     *
     *     10
     *     20
     *     5
     */
    for (size_t i = 0;
         i < matrix.size();
         ++i) {


      // 取出第 i 个元素
      auto elem =
          *(matrix.data() + i);


      /**
       * std::hash：
       *
       * 先计算单个元素的 hash。
       *
       * 后面：
       *
       * 0x9e3779b9
       *
       * 以及：
       *
       * seed << 6
       * seed >> 2
       *
       * 是一种常见的 hash combine 方法，
       * 用于把多个数字组合成一个 hash。
       */
      seed ^=
          std::hash<
              typename T::Scalar>()(
                  elem)

          +

          0x9e3779b9

          +

          (seed << 6)

          +

          (seed >> 2);
    }


    // 返回最终 hash
    return seed;
  }
};



/* ============================================================
 * 6. 节点哈希表
 * ============================================================ */

/**
 * @brief A* 节点查询表
 *
 * 主要作用：
 *
 *     根据栅格 index
 *     快速找到对应 Node
 *
 * 可以理解成：
 *
 *     Visited / Discovered Table
 *
 * 支持两种模式：
 *
 * 静态：
 *
 *     (x,y,z)
 *
 * 动态：
 *
 *     (x,y,z,time)
 */
class NodeHashTable0 {

private:

  /* ----------------------------------------------------------
   * 3D 空间节点
   * ---------------------------------------------------------- */

  /**
   * key：
   *
   *     Eigen::Vector3i
   *
   * 即：
   *
   *     (ix,iy,iz)
   *
   * value：
   *
   *     NodePtr
   */
  std::unordered_map<
      Eigen::Vector3i,
      NodePtr,
      matrix_hash0<Eigen::Vector3i>>
      data_3d_;



  /* ----------------------------------------------------------
   * 4D 时空节点
   * ---------------------------------------------------------- */

  /**
   * 动态规划时：
   *
   *     同一个位置
   *
   * 在不同时间：
   *
   *     可能认为是不同状态。
   *
   * 所以使用：
   *
   *     (ix,iy,iz,time_idx)
   *
   * 作为 key。
   */
  std::unordered_map<
      Eigen::Vector4i,
      NodePtr,
      matrix_hash0<Eigen::Vector4i>>
      data_4d_;



public:

  /**
   * 构造函数
   *
   * unordered_map 会自动初始化。
   */
  NodeHashTable0() {
  }


  /**
   * 析构函数
   *
   * Node 内存并不归这个 hash table 管理，
   * 所以这里不 delete Node。
   */
  ~NodeHashTable0() {
  }



  /* ----------------------------------------------------------
   * 静态节点插入
   * ---------------------------------------------------------- */

  /**
   * @brief 插入一个普通空间节点
   *
   * key：
   *
   *     (ix,iy,iz)
   *
   * value：
   *
   *     Node*
   */
  void insert(
      Eigen::Vector3i idx,
      NodePtr node) {


    data_3d_.insert(
        make_pair(
            idx,
            node));
  }



  /* ----------------------------------------------------------
   * 动态节点插入
   * ---------------------------------------------------------- */

  /**
   * @brief 插入时空节点
   *
   * 输入：
   *
   *     idx
   *     =
   *     (ix,iy,iz)
   *
   * 和：
   *
   *     time_idx
   *
   * 最终组合：
   *
   *     (ix,iy,iz,time_idx)
   */
  void insert(
      Eigen::Vector3i idx,
      int time_idx,
      NodePtr node) {


    data_4d_.insert(
        make_pair(

            Eigen::Vector4i(
                idx(0),
                idx(1),
                idx(2),
                time_idx),

            node));
  }



  /* ----------------------------------------------------------
   * 静态节点查询
   * ---------------------------------------------------------- */

  /**
   * @brief 根据三维空间索引查询节点
   */
  NodePtr find(
      Eigen::Vector3i idx) {


    // 在 hash table 中搜索
    auto iter =
        data_3d_.find(idx);


    /**
     * 如果：
     *
     * iter == end()
     *
     * 说明没有找到。
     *
     * 返回 NULL。
     *
     * 否则：
     *
     * 返回对应 NodePtr。
     */
    return
        iter == data_3d_.end()
            ?
            NULL
            :
            iter->second;
  }



  /* ----------------------------------------------------------
   * 动态节点查询
   * ---------------------------------------------------------- */

  /**
   * @brief 根据空间 + 时间索引查询节点
   */
  NodePtr find(
      Eigen::Vector3i idx,
      int time_idx) {


    /**
     * 将：
     *
     * (ix,iy,iz)
     *
     * 与：
     *
     * time_idx
     *
     * 组成：
     *
     * (ix,iy,iz,time_idx)
     */
    auto iter =
        data_4d_.find(

            Eigen::Vector4i(
                idx(0),
                idx(1),
                idx(2),
                time_idx));


    // 没找到返回 NULL
    // 找到返回对应 Node*
    return
        iter == data_4d_.end()
            ?
            NULL
            :
            iter->second;
  }



  /* ----------------------------------------------------------
   * 清空节点索引
   * ---------------------------------------------------------- */

  /**
   * @brief 清空所有 hash table
   *
   * 在下一次 A* 搜索之前调用。
   */
  void clear() {

    data_3d_.clear();

    data_4d_.clear();
  }
};



/* ============================================================
 * 7. Astar 搜索器
 * ============================================================ */

/**
 * @brief Fast-Planner 中的 A* 搜索类
 */
class Astar {

private:


  /* ==========================================================
   * 7.1 搜索核心数据结构
   * ========================================================== */

  /* ---------- main data structure ---------- */


  /**
   * @brief 节点池
   *
   * A* 运行之前预先：
   *
   *     连续分配 allocate_num_ 个 Node
   *
   * 搜索过程中不再频繁 new。
   */
  vector<Node> path_node_pool_;


  /**
   * @brief 当前已经从节点池使用了多少节点
   */
  int use_node_num_ = 0;


  /**
   * @brief 搜索循环执行次数
   */
  int iter_num_ = 0;



  /**
   * @brief 已发现节点查询表
   *
   * 可以根据：
   *
   *     index
   *
   * 快速找到以前已经生成过的 Node。
   */
  NodeHashTable0 expanded_nodes_;



  /**
   * @brief A* OPEN SET
   *
   * 保存：
   *
   *     已经发现
   *     但没有正式扩展
   *
   * 的节点。
   *
   * GridOpenSet 保证：
   *
   *     f_score 最小
   *
   * 的节点优先出队。
   */
  GridOpenSet open_set_;



  /**
   * @brief 最终搜索路径
   *
   * 找到终点之后，
   * 通过 parent 反向回溯，
   * 最终存入 path_nodes_。
   */
  std::vector<NodePtr>
      path_nodes_;



  /* ==========================================================
   * 7.2 地图环境与搜索状态
   * ========================================================== */

  /* ---------- record data ---------- */


  /**
   * @brief EDT 地图环境
   *
   * 用于查询：
   *
   *     节点到障碍物的距离
   *
   * 从而完成碰撞检测。
   */
  EDTEnvironment::Ptr
      edt_environment_;


  /**
   * @brief 是否已经找到路径
   */
  bool has_path_ = false;



  /* ==========================================================
   * 7.3 A* 搜索参数
   * ========================================================== */

  /* ---------- parameter ---------- */

  /* ---------- search ---------- */


  /**
   * @brief heuristic 权重
   *
   * 例如：
   *
   *     f =
   *     g +
   *     lambda_heu_ * h
   */
  double lambda_heu_;


  /**
   * @brief 与障碍物保持的安全距离
   */
  double margin_;


  /**
   * @brief 节点池最大节点数量
   */
  int allocate_num_ = 0;


  /**
   * @brief heuristic tie breaker
   *
   * 用来打破大量节点 f_score 相同的情况。
   */
  double tie_breaker_;



  /* ==========================================================
   * 7.4 地图参数
   * ========================================================== */

  /* ---------- map ---------- */


  /**
   * @brief 地图空间分辨率
   *
   * 单位通常：
   *
   *     m / cell
   */
  double resolution_;


  /**
   * @brief 地图分辨率倒数
   *
   *     1 / resolution_
   */
  double inv_resolution_;


  /**
   * @brief 动态搜索时间分辨率
   */
  double time_resolution_;


  /**
   * @brief 时间分辨率倒数
   */
  double inv_time_resolution_;


  /**
   * @brief 地图原点与地图尺寸
   */
  Eigen::Vector3d
      origin_,
      map_size_3d_;


  /**
   * @brief 动态搜索时间原点
   */
  double time_origin_;



  /* ==========================================================
   * 7.5 辅助函数
   * ========================================================== */

  /* ---------- helper ---------- */


  /**
   * @brief 连续世界坐标 -> 离散栅格索引
   *
   * 类似：
   *
   * index =
   * floor(
   *   (position-origin)
   *   / resolution
   * )
   */
  Eigen::Vector3i
  posToIndex(
      Eigen::Vector3d pt);


  /**
   * @brief 连续时间 -> 离散时间索引
   */
  int timeToIndex(
      double time);


  /**
   * @brief 根据 parent 从终点回溯路径
   */
  void retrievePath(
      NodePtr end_node);



  /* ==========================================================
   * 7.6 启发式函数
   * ========================================================== */

  /* ---------- heuristic function ---------- */


  /**
   * 对角距离 heuristic
   */
  double getDiagHeu(
      Eigen::Vector3d x1,
      Eigen::Vector3d x2);


  /**
   * Manhattan heuristic
   */
  double getManhHeu(
      Eigen::Vector3d x1,
      Eigen::Vector3d x2);


  /**
   * Euclidean heuristic
   */
  double getEuclHeu(
      Eigen::Vector3d x1,
      Eigen::Vector3d x2);



public:


  /* ==========================================================
   * 8. 构造 / 析构
   * ========================================================== */


  Astar() = default;
  Astar(const Astar&) = delete;
  Astar& operator=(const Astar&) = delete;



  /* ==========================================================
   * 9. 搜索返回状态
   * ========================================================== */


  enum {

    /**
     * 已经找到终点
     */
    REACH_END = 1,


    /**
     * 没有找到路径
     */
    NO_PATH = 2
  };



  /* ==========================================================
   * 10. 对外 API
   * ========================================================== */

  /* ---------- main API ---------- */


  /**
   * @brief 从 ROS 参数服务器读取参数
   */
  void setParam(
      ros::NodeHandle& nh);


  /**
   * @brief 初始化
   *
   * 通常包括：
   *
   *     获取地图
   *     建立节点池
   *     初始化分辨率
   */
  void init();


  /**
   * @brief 清除上一轮搜索信息
   */
  void reset();


  /**
   * @brief A* 搜索核心函数
   *
   * @param start_pt
   *        起点
   *
   * @param end_pt
   *        终点
   *
   * @param dynamic
   *        是否考虑时间维度
   *
   * @param time_start
   *        动态搜索的非负起始时间，默认值 -1 表示从相对时间 0 开始
   */
  int search(
      Eigen::Vector3d start_pt,
      Eigen::Vector3d end_pt,
      bool dynamic = false,
      double time_start = -1.0);


  /**
   * @brief 设置 EDT 环境
   */
  void setEnvironment(
      const EDTEnvironment::Ptr& env);


  /**
   * @brief 获取最终路径
   */
  std::vector<Eigen::Vector3d>
  getPath();


  /**
   * @brief 获取搜索过程中访问过的节点
   */
  std::vector<NodePtr>
  getVisitedNodes();



  /**
   * @brief Astar 智能指针类型
   *
   * 使用：
   *
   *     Astar::Ptr astar;
   *
   * 相当于：
   *
   *     shared_ptr<Astar>
   */
  typedef shared_ptr<Astar> Ptr;
};


}  // namespace fast_planner

#endif
