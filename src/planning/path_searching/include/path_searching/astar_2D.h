/**
 * @brief Fast-Planner 中的二维 A* 搜索器头文件
 *
 * 该文件主要定义：
 *
 * 1. Astar2D 类
 * 2. OPEN 集
 * 3. 已扩展节点表
 * 4. 节点池
 * 5. 启发式函数
 * 6. 地图环境接口
 * 7. A* 搜索接口
 *
 * 注意：
 * 这里只是 .h 头文件，因此主要是变量和函数声明。
 * 真正的 A* 搜索实现通常位于对应的 astar2d.cpp 中。
 */

#ifndef _ASTAR_H_2D
#define _ASTAR_H_2D

/* ==================== Eigen ==================== */

// Eigen 数学库
// 用于 Vector3d、Vector3i 等向量类型
#include <Eigen/Eigen>

/* ==================== C++ 标准库 ==================== */

#include <iostream>

// 有序映射
#include <map>

// 字符串
#include <string>

// 哈希表
#include <unordered_map>

// 优先队列
// A* 的 OPEN 集一般使用 priority_queue
#include <queue>

/* ==================== ROS ==================== */

#include <ros/console.h>
#include <ros/ros.h>

/* ==================== Boost ==================== */

// Boost 的哈希函数工具
#include <boost/functional/hash.hpp>

/* ==================== Fast-Planner ==================== */

// EDT 环境
//
// EDT：Euclidean Distance Transform
//
// 主要用于查询：
// 当前点到最近障碍物的距离
//
// A* 中可以利用这个环境进行：
// 1. 碰撞检测
// 2. 安全距离判断
#include "plan_env/edt_environment.h"

// 引入 Fast-Planner 中已有的 A* 基础数据结构
//
// 例如可能包含：
// NodePtr
// NodeComparator0
// NodeHashTable0
// 等
#include <path_searching/astar.h>


namespace fast_planner {

/*
 * 下面三个状态原本可能在旧版本代码中使用：
 *
 * REACH_HORIZON：
 *      到达规划视野/搜索边界
 *
 * REACH_END：
 *      找到终点
 *
 * NO_PATH：
 *      搜索失败
 */

// #define REACH_HORIZON 1
// #define REACH_END 2
// #define NO_PATH 3


/* ============================================================
 * 节点搜索状态
 * ============================================================ */

/**
 * 节点已经进入 CLOSED SET
 *
 * 表示：
 *
 * 这个节点已经被正式扩展过了。
 */
#define IN_CLOSE_SET 'a'


/**
 * 节点已经进入 OPEN SET
 *
 * 表示：
 *
 * 这个节点已经被发现，
 * 但是还没有真正展开。
 */
#define IN_OPEN_SET 'b'


/**
 * 节点尚未被扩展
 */
#define NOT_EXPAND 'c'


/*
 * 本意看起来应该是定义一个“无穷大”
 *
 * 但是这里：
 *
 *     1 >> 30
 *
 * 实际结果为 0！
 *
 * 很可能原作者本意是：
 *
 *     1 << 30
 *
 * 即：
 *
 *     1073741824
 *
 * 这一点后面会详细解释。
 */
#define inf 1 >> 30



/**
 * @brief 二维 A* 搜索类
 *
 * Astar2D 负责在地图中从：
 *
 *      start_pt
 *
 * 搜索到：
 *
 *      end_pt
 *
 * 搜索过程中使用：
 *
 *      OPEN SET
 *      CLOSED SET
 *      g(n)
 *      h(n)
 *      f(n)=g(n)+h(n)
 */
class Astar2D {

private:

  /* ==========================================================
   * 1. A* 搜索主要数据结构
   * ========================================================== */

  /* ---------- main data structure ---------- */


  /**
   * @brief 节点内存池
   *
   * vector 中提前分配大量 Node。
   *
   * 搜索过程中不频繁执行：
   *
   *      new Node
   *
   * 而是直接：
   *
   *      path_node_pool_[use_node_num_]
   *
   * 取一个已经分配好的节点。
   *
   * 这样能够：
   *
   * 1. 减少动态内存分配
   * 2. 提高搜索速度
   * 3. 减少内存碎片
   */
  vector<NodePtr> path_node_pool_;


  /**
   * @brief 已经使用的节点数量
   *
   * 例如：
   *
   * allocate_num_ = 100000
   *
   * 当前：
   *
   * use_node_num_ = 3500
   *
   * 表示节点池已经使用了 3500 个节点。
   */
  int use_node_num_;


  /**
   * @brief A* 主循环执行次数
   *
   * 通常每从 OPEN SET 中弹出一个节点，
   * iter_num_ 就可能增加一次。
   *
   * 可以用于统计搜索效率。
   */
  int iter_num_;


  /**
   * @brief 已经发现/扩展过的节点哈希表
   *
   * expanded_nodes_ 通常根据：
   *
   *      grid index
   *
   * 来快速找到对应 Node。
   *
   * 例如：
   *
   *      index = (20, 35)
   *
   * 可以快速判断：
   *
   *      这个栅格以前有没有被搜索过？
   *
   * NodeHashTable0 的具体结构需要查看 astar.h。
   */
  NodeHashTable0 expanded_nodes_;


  /**
   * @brief A* 的 OPEN SET
   *
   * OPEN SET：
   *
   *      已经发现
   *      但还没有正式扩展
   *
   * 的节点集合。
   *
   * A* 每次通常从其中取出：
   *
   *      f = g + h
   *
   * 最优的节点。
   *
   * priority_queue 默认是“大顶堆”，
   * 但这里通过 NodeComparator0 控制节点排序方式。
   *
   * 是否是 f 最小优先，
   * 需要查看 NodeComparator0 的定义。
   */
  std::priority_queue<
      NodePtr,
      std::vector<NodePtr>,
      NodeComparator0>
      open_set_;


  /**
   * @brief 最终找到的路径节点
   *
   * A* 搜索找到终点以后，
   * 一般通过：
   *
   * end_node
   *    ↓ parent
   * node
   *    ↓ parent
   * node
   *    ↓
   * start
   *
   * 反向回溯。
   *
   * 然后保存到 path_nodes_。
   */
  std::vector<NodePtr> path_nodes_;



  /* ==========================================================
   * 2. 环境与搜索结果
   * ========================================================== */

  /* ---------- record data ---------- */


  /**
   * @brief EDT 地图环境
   *
   * EDT：
   *
   * Euclidean Distance Transform
   *
   * 可以查询：
   *
   *      当前位置距离最近障碍物多远
   *
   * 在路径搜索中通常用于：
   *
   *      碰撞检测
   *      安全距离判断
   */
  EDTEnvironment::Ptr edt_environment_;


  /**
   * @brief 当前是否已经找到路径
   *
   * false：
   *      尚未找到路径
   *
   * true：
   *      已经搜索成功
   */
  bool has_path_ = false;



  /* ==========================================================
   * 3. A* 参数
   * ========================================================== */

  /* ---------- parameter ---------- */

  /* ---------- search ---------- */


  /**
   * @brief 启发式函数权重
   *
   * 标准 A*：
   *
   *      f(n) = g(n) + h(n)
   *
   * 加权 A* 可能写为：
   *
   *      f(n) = g(n) + lambda_heu_ * h(n)
   *
   * lambda_heu_ 越大：
   *
   *      搜索越倾向于目标
   *      搜索速度可能更快
   *
   * 但过大可能牺牲最优性。
   *
   * 具体公式仍需要查看 .cpp。
   */
  double lambda_heu_;


  /**
   * @brief 障碍物安全距离
   *
   * 可以理解为：
   *
   *      机器人至少距离障碍物 margin_ 米
   *
   * 如果：
   *
   *      distance_to_obstacle < margin_
   *
   * 那么该节点可能被认为不可行。
   */
  double margin_;


  /**
   * @brief 节点池最大预分配数量
   *
   * 例如：
   *
   *      allocate_num_ = 100000
   *
   * 那么 init() 可能提前创建：
   *
   *      100000 个 Node
   *
   * 放入 path_node_pool_。
   */
  int allocate_num_;


  /**
   * @brief A* tie breaker
   *
   * 当两个节点：
   *
   *      f1 ≈ f2
   *
   * 时，
   *
   * 通过一个很小的系数打破平局，
   * 避免大量节点拥有完全相同的优先级。
   *
   * 常用于稍微增强启发式作用。
   */
  double tie_breaker_;



  /* ==========================================================
   * 4. 地图参数
   * ========================================================== */

  /* ---------- map ---------- */


  /**
   * @brief 地图栅格分辨率
   *
   * 单位通常是：
   *
   *      m/cell
   *
   * 例如：
   *
   *      resolution_ = 0.1
   *
   * 表示：
   *
   *      一个栅格 = 0.1 m
   */
  double resolution_;


  /**
   * @brief 地图分辨率倒数
   *
   *      inv_resolution_ = 1 / resolution_
   *
   * 例如：
   *
   *      resolution_ = 0.1
   *
   * 那么：
   *
   *      inv_resolution_ = 10
   *
   * 可以把除法：
   *
   *      x / resolution
   *
   * 转换为：
   *
   *      x * inv_resolution
   *
   * 提高频繁索引计算的效率。
   */
  double inv_resolution_;


  /**
   * @brief 时间维度离散分辨率
   *
   * 用于 dynamic search 时的时间离散。
   *
   * 例如：
   *
   *      time_resolution_ = 0.1 s
   */
  double time_resolution_;


  /**
   * @brief 时间分辨率倒数
   *
   *      inv_time_resolution_
   *      =
   *      1 / time_resolution_
   */
  double inv_time_resolution_;


  /**
   * @brief 地图原点
   *
   * 世界坐标：
   *
   *      p_world
   *
   * 转换成地图索引前，
   * 通常先：
   *
   *      p_world - origin_
   */
  Eigen::Vector3d origin_;


  /**
   * @brief 地图实际尺寸
   *
   * 例如：
   *
   *      x_size
   *      y_size
   *      z_size
   *
   * 虽然这个类叫 Astar2D，
   * 但 Fast-Planner 许多基础数据结构统一使用 Vector3d。
   *
   * 是否真正使用 z，需要结合 .cpp 查看。
   */
  Eigen::Vector3d map_size_3d_;


  /**
   * @brief 动态搜索的时间原点
   *
   * 将连续时间转换成离散 time index 时使用。
   */
  double time_origin_;



  /* ==========================================================
   * 5. 辅助函数
   * ========================================================== */

  /* ---------- helper ---------- */


  /**
   * @brief 世界坐标转换为栅格索引
   *
   * 输入：
   *
   *      pt = (x,y,z)
   *
   * 输出：
   *
   *      index = (ix,iy,iz)
   *
   * 一般形式类似：
   *
   *      index =
   *      floor(
   *          (pt - origin_) / resolution_
   *      )
   *
   * 例如：
   *
   * origin = (0,0)
   * resolution = 0.1
   * pt = (2.35, 1.27)
   *
   * 得到：
   *
   * ix = 23
   * iy = 12
   */
  Eigen::Vector3i posToIndex(
      const Eigen::Vector3d& pt);


  /**
   * @brief 将连续时间转换成离散时间索引
   *
   * 类似位置离散化：
   *
   *      time_index
   *      =
   *      floor(
   *        (time-time_origin_)
   *        / time_resolution_
   *      )
   */
  int timeToIndex(double time);


  /**
   * @brief 从终点回溯得到完整路径
   *
   * end_node
   *     ↓
   * parent
   *     ↓
   * parent
   *     ↓
   * start
   *
   * 然后将结果保存到：
   *
   *      path_nodes_
   */
  void retrievePath(NodePtr end_node);



  /* ==========================================================
   * 6. 启发式函数
   * ========================================================== */

  /* ---------- heuristic function ---------- */


  /**
   * @brief 对角距离启发式
   *
   * Diagonal heuristic
   *
   * 常用于允许：
   *
   *      上
   *      下
   *      左
   *      右
   *      斜向
   *
   * 移动的栅格搜索。
   */
  double getDiagHeu(
      const Eigen::Vector3d& x1,
      const Eigen::Vector3d& x2);


  /**
   * @brief Manhattan Distance
   *
   * 曼哈顿距离：
   *
   *      h =
   *      |x1-x2|
   *      +
   *      |y1-y2|
   *
   * 如果是 3D：
   *
   *      +
   *      |z1-z2|
   */
  double getManhHeu(
      const Eigen::Vector3d& x1,
      const Eigen::Vector3d& x2);


  /**
   * @brief Euclidean Distance
   *
   * 欧氏距离：
   *
   *      h =
   *      sqrt(
   *          dx²
   *        + dy²
   *      )
   *
   * 如果使用 z：
   *
   *      sqrt(
   *          dx²
   *        + dy²
   *        + dz²
   *      )
   */
  double getEuclHeu(
      const Eigen::Vector3d& x1,
      const Eigen::Vector3d& x2);



public:

  /* ==========================================================
   * 7. 构造与析构
   * ========================================================== */


  /**
   * @brief 构造函数
   *
   * 当前为空。
   */
  Astar2D(){};


  /**
   * @brief 析构函数
   *
   * 一般负责释放节点池中的内存。
   *
   * 具体实现需要查看 .cpp。
   */
  ~Astar2D();



  /* ==========================================================
   * 8. 搜索返回状态
   * ========================================================== */

  enum {
    /**
     * 搜索成功，到达终点
     */
    REACH_END = 1,

    /**
     * 搜索失败，没有找到路径
     */
    NO_PATH = 2
  };



  /* ==========================================================
   * 9. 对外 API
   * ========================================================== */

  /* ---------- main API ---------- */


  /**
   * @brief 从 ROS 参数服务器读取参数
   *
   * 例如可能读取：
   *
   *      resolution
   *      lambda_heu
   *      allocate_num
   *      margin
   *
   * 等参数。
   */
  void setParam(ros::NodeHandle& nh);


  /**
   * @brief 初始化 A*
   *
   * 通常可能进行：
   *
   * 1. 初始化地图尺寸
   * 2. 创建节点池
   * 3. 初始化参数
   */
  void init();


  /**
   * @brief 重置搜索器
   *
   * 一次搜索结束后，
   * 下一次 search() 前可能需要：
   *
   *      清空 OPEN SET
   *      清空 expanded_nodes_
   *      清空 path_nodes_
   *      use_node_num_ = 0
   *      iter_num_ = 0
   *      has_path_ = false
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
   * @param margin
   *        与障碍物的安全距离
   *
   * @param dynamic
   *        是否进行动态环境搜索
   *
   * @param time_start
   *        搜索起始时间
   *
   * @return
   *
   *      REACH_END
   *      搜索成功
   *
   *      NO_PATH
   *      搜索失败
   */
  int search(
      const Eigen::Vector3d& start_pt,
      const Eigen::Vector3d& end_pt,
      double margin,
      bool dynamic = false,
      double time_start = -1.0);


  /**
   * @brief 设置 EDT 地图环境
   */
  void setEnvironment(
      const EDTEnvironment::Ptr& env);


  /**
   * @brief 获取最终路径
   *
   * 返回：
   *
   *      start
   *       ↓
   *      p1
   *       ↓
   *      p2
   *       ↓
   *      ...
   *       ↓
   *      goal
   */
  std::vector<Eigen::Vector3d> getPath();


  /**
   * @brief 获取搜索过程中访问过的节点
   *
   * 常用于：
   *
   *      RViz 可视化搜索过程
   *
   * 例如显示：
   *
   *      所有 A* 搜索扩展节点
   */
  std::vector<NodePtr> getVisitedNodes();


  /**
   * @brief Astar2D 智能指针类型
   *
   * 以后可以：
   *
   *      Astar2D::Ptr astar;
   *
   * 等价于：
   *
   *      shared_ptr<Astar2D>
   */
  typedef shared_ptr<Astar2D> Ptr;
};


}  // namespace fast_planner

#endif