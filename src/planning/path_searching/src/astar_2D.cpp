#include <path_searching/astar_2D.h>
#include <sstream>

using namespace std;
using namespace Eigen;

namespace fast_planner {

/**
 * @brief Astar2D 析构函数
 *
 * path_node_pool_ 中的节点在 init() 中通过 new Node 创建，
 * 因此析构时需要逐个 delete，防止内存泄漏。
 */
Astar2D::~Astar2D() {

  // 遍历预先分配的所有节点
  for (int i = 0; i < allocate_num_; ++i) {

    // 释放 Node 内存
    delete path_node_pool_[i];
  }
}


// TODO: 把 z 限制住
// 当前虽然类名为 Astar2D，很多数据结构依然使用 Vector3d。
// 后面的邻居扩展中 dz 固定为 0，因此实际上进行的是二维搜索。


/**
 * @brief A* 搜索主函数
 *
 * @param start_pt   起点坐标
 * @param end_pt     终点坐标
 * @param margin     与障碍物保持的最小安全距离
 * @param dynamic    是否使用时间维度进行动态搜索
 * @param time_start 动态搜索的起始时间
 *
 * @return REACH_END 搜索成功
 * @return NO_PATH   搜索失败
 */
int Astar2D::search(
    const Eigen::Vector3d& start_pt,
    const Eigen::Vector3d& end_pt,
    double margin,
    bool dynamic,
    double time_start) {

  /* ==========================================================
   * 1. 初始化起点
   * ========================================================== */

  // 保存当前搜索所使用的障碍物安全距离
  if (path_node_pool_.empty() || (dynamic && !(time_resolution_ > 0.))) return NO_PATH;
  margin_ = margin;

  // 从预先申请好的节点池中取第一个节点，作为起点节点
  NodePtr cur_node = path_node_pool_[0];

  // 起点没有父节点
  cur_node->parent = NULL;

  // 保存起点的连续世界坐标
  cur_node->position = start_pt;

  // 将连续世界坐标转换成离散栅格索引
  cur_node->index = posToIndex(start_pt);

  // 起点到自身的实际代价为 0
  cur_node->g_score = 0.0;


  // 终点的离散栅格索引
  Eigen::Vector3i end_index;


  // 将终点世界坐标转换为地图栅格索引
  end_index = posToIndex(end_pt);


  /**
   * 起点的 f_score。
   *
   * A*：
   *
   *     f(n) = g(n) + h(n)
   *
   * 因为起点：
   *
   *     g(start) = 0
   *
   * 所以：
   *
   *     f(start) = lambda_heu_ * h(start)
   *
   * getDiagHeu() 为对角距离启发式函数。
   */
  cur_node->f_score =
      lambda_heu_ *
      getDiagHeu(cur_node->position, end_pt);


  // 起点已经被发现，因此标记为 OPEN 状态
  cur_node->node_state = IN_OPEN_SET;


  // 将起点放入 OPEN 优先队列
  open_set_.push(cur_node);

  // 节点池已经使用了 1 个节点
  use_node_num_ += 1;



  /* ==========================================================
   * 2. 动态 / 静态搜索初始化
   * ========================================================== */

  if (dynamic) {

    // 动态搜索的时间原点
    time_origin_ = time_start;

    // 起点对应的实际时间
    cur_node->time = time_start;

    // 将连续时间离散为 time index
    cur_node->time_idx =
        timeToIndex(time_start);

    /**
     * 动态搜索：
     *
     * 一个节点由
     *
     *     position index + time index
     *
     * 共同确定。
     */
    expanded_nodes_.insert(
        cur_node->index,
        cur_node->time_idx,
        cur_node);

  } else {

    /**
     * 静态搜索：
     *
     * 节点只通过空间栅格索引确定。
     */
    expanded_nodes_.insert(
        cur_node->index,
        cur_node);
  }


  // 最终到达目标附近时保存终止节点
  NodePtr terminate_node = NULL;



  /* ==========================================================
   * 3. A* 主搜索循环
   * ========================================================== */

  while (!open_set_.empty()) {

    /* --------------------------------------------------------
     * 3.1 从 OPEN SET 中取得当前最优节点
     * -------------------------------------------------------- */

    /**
     * open_set_ 是 priority_queue。
     *
     * NodeComparator0 控制优先级，
     * 正常情况下 top() 返回 f_score 最优的节点。
     */
    cur_node = open_set_.top();


    /* --------------------------------------------------------
     * 3.2 判断是否已经到达终点
     * -------------------------------------------------------- */

    /**
     * 并不是要求当前栅格与终点栅格完全相同，
     * 而是允许三个索引方向误差 <= 1。
     *
     * 对于当前二维搜索：
     *
     * x、y 必须到达目标附近一个栅格以内；
     * z 同样进行了判断。
     */
    bool reach_end =
        abs(cur_node->index(0) - end_index(0)) <= 1 &&
        abs(cur_node->index(1) - end_index(1)) <= 1 &&
        abs(cur_node->index(2) - end_index(2)) <= 1;


    // 如果已经到达终点附近
    if (reach_end) {

      // 保存当前节点作为终止节点
      terminate_node = cur_node;

      /**
       * 从终点沿 parent 一直回溯，
       * 得到：
       *
       * Goal -> ... -> Start
       *
       * 然后反转，得到：
       *
       * Start -> ... -> Goal
       */
      retrievePath(terminate_node);

      // 标记已经找到路径
      has_path_ = true;

      // 搜索成功
      return REACH_END;
    }



    /* --------------------------------------------------------
     * 3.3 当前节点从 OPEN SET 移到 CLOSE SET
     * -------------------------------------------------------- */

    // 从 OPEN 优先队列中删除当前最优节点
    open_set_.pop();

    // 标记当前节点已经正式扩展过
    cur_node->node_state = IN_CLOSE_SET;

    // 搜索迭代次数 +1
    iter_num_ += 1;



    /* --------------------------------------------------------
     * 3.4 准备进行邻居扩展
     * -------------------------------------------------------- */

    // 当前节点的连续空间位置
    Eigen::Vector3d cur_pos =
        cur_node->position;

    // 待生成的新邻居位置
    Eigen::Vector3d pro_pos;

    // 每条边用时 1 秒。查询和插入共用相对起点的离散时间索引。
    const double pro_t = dynamic ? cur_node->time + 1.0 : 0.0;
    const int pro_t_id = dynamic ? timeToIndex(pro_t) : 0;

    // 当前节点到邻居节点的位移
    Eigen::Vector3d d_pos;



    /* ========================================================
     * 4. 邻居节点扩展
     * ======================================================== */

    /**
     * dx 取：
     *
     *     -resolution_
     *      0
     *     +resolution_
     *
     * dy 同样如此。
     *
     * dz 固定为 0。
     *
     * 因此理论组合：
     *
     * 3 × 3 = 9
     *
     * 去掉：
     *
     * dx = 0
     * dy = 0
     *
     * 当前节点本身以后，
     *
     * 最终得到二维 8 邻域。
     */
    for (double dx = -resolution_;
         dx <= resolution_ + 1e-3;
         dx += resolution_)

      for (double dy = -resolution_;
           dy <= resolution_ + 1e-3;
           dy += resolution_)

        // dz 固定为 0，说明不允许上下移动
        for (double dz = 0.0;
             dz <= 0.0 + 1e-3;
             dz += resolution_) {


          // 生成当前扩展方向
          d_pos << dx, dy, dz;


          /**
           * 当：
           *
           * dx = 0
           * dy = 0
           * dz = 0
           *
           * 时实际上还是当前位置，
           * 没必要扩展，因此跳过。
           */
          if (d_pos.norm() < 1e-3)
            continue;


          /**
           * 计算候选邻居位置：
           *
           * new_position
           * =
           * current_position
           * +
           * displacement
           */
          pro_pos = cur_pos + d_pos;



          /* --------------------------------------------------
           * 4.1 判断邻居是否在地图范围内
           * -------------------------------------------------- */

          /**
           * 当前只判断 x、y。
           *
           * z 判断已经被注释掉。
           */
          if (pro_pos(0) <= origin_(0) ||
              pro_pos(0) >= map_size_3d_(0) ||

              pro_pos(1) <= origin_(1) ||
              pro_pos(1) >= map_size_3d_(1)

              // z 方向边界判断被关闭
              // || pro_pos(2) <= origin_(2)
              // || pro_pos(2) >= map_size_3d_(2)

          ) {

            // 候选节点超出地图范围
            continue;
          }



          /* --------------------------------------------------
           * 4.2 查询邻居是否已经被扩展
           * -------------------------------------------------- */

          // 将候选位置转换为离散栅格索引
          Eigen::Vector3i pro_id =
              posToIndex(pro_pos);


          /**
           * 动态搜索：
           *
           *     使用 空间索引 + 时间索引 查询
           *
           * 静态搜索：
           *
           *     只通过空间索引查询
           */
          NodePtr pro_node =
              dynamic
                  ? expanded_nodes_.find(
                        pro_id,
                        pro_t_id)
                  : expanded_nodes_.find(
                        pro_id);



          /**
           * 如果候选节点已经进入 CLOSE SET：
           *
           * 表示以前已经被正式扩展，
           * 本次直接跳过。
           */
          if (pro_node != NULL &&
              pro_node->node_state ==
                  IN_CLOSE_SET) {

            continue;
          }



          /* --------------------------------------------------
           * 4.3 障碍物碰撞 / 安全距离检查
           * -------------------------------------------------- */

          /**
           * evaluateCoarseEDT()：
           *
           * 查询 pro_pos 到最近障碍物的欧氏距离。
           */
          double dist =
              edt_environment_
                  ->evaluateCoarseEDT(
                      pro_pos,
                      -1.0,
                      1);


          /**
           * 如果：
           *
           *     距离障碍物 <= margin_
           *
           * 说明：
           *
           * 1. 位于障碍物中
           * 或
           * 2. 距离障碍物太近
           *
           * 因此认为不可通行。
           */
          if (dist <= margin_) {
            continue;
          }



          /* ==================================================
           * 5. 计算 A* 代价
           * ================================================== */

          double tmp_g_score;
          double tmp_f_score;


          /**
           * g_score：
           *
           *     当前已经走过的实际代价
           *
           * 当前代码使用的是：
           *
           *     d_pos.squaredNorm()
           *
           * 即：
           *
           *     dx² + dy² + dz²
           *
           * 注意：
           *
           * 这里不是 d_pos.norm()。
           */
          tmp_g_score =
              d_pos.squaredNorm() +
              cur_node->g_score;


          /**
           * A* 总评价函数：
           *
           *     f = g + lambda * h
           *
           * h 使用 diagonal heuristic。
           */
          tmp_f_score =
              tmp_g_score +
              lambda_heu_ *
                  getDiagHeu(
                      pro_pos,
                      end_pt);



          /* ==================================================
           * 6. 情况一：第一次发现这个邻居
           * ================================================== */

          if (pro_node == NULL) {

            /**
             * 从预先申请的节点池中
             * 取一个还没有使用的 Node。
             */
            if (use_node_num_ >= allocate_num_) return NO_PATH;
            pro_node =
                path_node_pool_[
                    use_node_num_];


            // 保存离散栅格索引
            pro_node->index = pro_id;

            // 保存连续位置
            pro_node->position = pro_pos;

            // 保存总代价
            pro_node->f_score =
                tmp_f_score;

            // 保存起点到这里的实际代价
            pro_node->g_score =
                tmp_g_score;

            /**
             * 关键：
             *
             * 当前新节点是从 cur_node 扩展来的。
             *
             * 因此：
             *
             *     pro_node.parent = cur_node
             *
             * 最后就可以沿 parent 回溯路径。
             */
            pro_node->parent =
                cur_node;

            // 第一次发现，因此加入 OPEN SET
            pro_node->node_state =
                IN_OPEN_SET;



            /* -----------------------------------------------
             * 动态搜索时间更新
             * ----------------------------------------------- */

            if (dynamic) {

              pro_node->time = pro_t;
              pro_node->time_idx = pro_t_id;
            }



            // 新节点加入 OPEN 优先队列
            open_set_.push(pro_node);



            /* -----------------------------------------------
             * 将节点加入 expanded_nodes_ 哈希表
             * ----------------------------------------------- */

            if (dynamic) {

              expanded_nodes_.insert(
                  pro_id,
                  pro_t_id,
                  pro_node);

            } else {

              // 静态搜索，只保存空间栅格索引
              expanded_nodes_.insert(
                  pro_id,
                  pro_node);
            }



            // 节点池已使用数量 +1
            use_node_num_ += 1;


          }



          /* ==================================================
           * 7. 情况二：节点已经在 OPEN SET
           * ================================================== */

          else if (
              pro_node->node_state ==
              IN_OPEN_SET) {


            /**
             * 如果新路径的 g_score 更小，
             *
             * 说明：
             *
             * 新找到了一条到达该节点的更优路径。
             */
            if (tmp_g_score <
                pro_node->g_score) {


              // 更新该节点的连续位置
              pro_node->position =
                  pro_pos;

              // 更新新的 f
              pro_node->f_score =
                  tmp_f_score;

              // 更新新的 g
              pro_node->g_score =
                  tmp_g_score;

              /**
               * 更新父节点：
               *
               * 说明新的最优路径现在通过 cur_node
               * 到达 pro_node。
               */
              pro_node->parent =
                  cur_node;


              // 动态搜索情况下更新时间
              if (dynamic) pro_node->time = pro_t;

              /**
               * ⚠ 注意：
               *
               * 这里修改了 pro_node->f_score，
               * 但没有重新执行：
               *
               *     open_set_.push(pro_node)
               *
               * std::priority_queue 不会因为
               * 指针对象内部 f_score 修改而自动重排。
               *
               * 这是一个值得检查的地方。
               */
            }
          }



          /* ==================================================
           * 8. 理论上不应该出现的状态
           * ================================================== */

          else {

            cout
                << "error type in searching: "
                << pro_node->node_state
                << endl;
          }

        }  // dz

  }  // while OPEN


  /* ==========================================================
   * 9. OPEN SET 已空，说明没有找到路径
   * ========================================================== */

  cout
      << "open set empty, no path!"
      << endl;

  cout
      << "use node num: "
      << use_node_num_
      << endl;

  cout
      << "iter num: "
      << iter_num_
      << endl;

  return NO_PATH;
}



/**
 * @brief 从 ROS 参数服务器读取 Astar2D 参数
 */
void Astar2D::setParam(
    ros::NodeHandle& nh) {


  /**
   * A* 搜索地图分辨率。
   *
   * 默认：
   *
   *     0.1 m
   */
  nh.param(
      "search_2D/resolution_astar",
      resolution_,
      0.1);


  /**
   * 时间离散分辨率。
   *
   * 动态搜索使用。
   *
   * 默认：
   *
   *     0.8 s
   */
  nh.param(
      "search_2D/time_resolution",
      time_resolution_,
      0.8);


  /**
   * 启发式函数权重。
   *
   * f =
   * g + lambda_heu_ * h
   *
   * 默认：
   *
   * lambda = 1.2
   */
  nh.param(
      "astar_2D/lambda_heu",
      lambda_heu_,
      1.2);


  /**
   * 与障碍物之间的最小安全距离。
   *
   * 默认：
   *
   * 0.3 m
   */
  nh.param(
      "astar_2D/margin",
      margin_,
      0.3);


  /**
   * 节点池最大节点数量。
   *
   * 默认：
   *
   * 1000
   */
  nh.param(
      "astar_2D/allocate_num",
      allocate_num_,
      1000);


  /**
   * A* tie breaker。
   *
   *     1.0001
   *
   * 稍微增大 heuristic，
   * 用于打破大量相同 f_score 的情况。
   */
  tie_breaker_ =
      1.0 + 1.0 / 10000;


  cout
      << "margin:"
      << margin_
      << endl;
}



/**
 * @brief 根据 parent 指针从终点回溯路径
 */
void Astar2D::retrievePath(
    NodePtr end_node) {

  // 首先从终点开始
  NodePtr cur_node =
      end_node;


  // 先把终点加入路径
  path_nodes_.push_back(
      cur_node);


  /**
   * 一直沿着：
   *
   *     node->parent
   *
   * 向起点回溯。
   */
  while (
      cur_node->parent != NULL) {

    // 移动到父节点
    cur_node =
        cur_node->parent;

    // 将父节点加入路径
    path_nodes_.push_back(
        cur_node);
  }


  /**
   * 当前顺序为：
   *
   *     Goal
   *      ↓
   *     ...
   *      ↓
   *     Start
   *
   * 因此反转。
   */
  reverse(
      path_nodes_.begin(),
      path_nodes_.end());
}



/**
 * @brief 获取最终路径中的位置坐标
 */
std::vector<Eigen::Vector3d>
Astar2D::getPath() {

  // 最终输出的 Vector3d 路径
  vector<Eigen::Vector3d> path;


  // 将 NodePtr 转成位置坐标
  for (size_t i = 0;
       i < path_nodes_.size();
       ++i) {

    path.push_back(
        path_nodes_[i]
            ->position);
  }


  // 返回：
  //
  // Start -> ... -> Goal
  return path;
}



/**
 * @brief 对角距离启发式函数
 *
 * 原函数本来支持 3D。
 *
 * 当前 Astar2D 中 dz 固定为 0，
 * 因此最终会自然退化成二维 8 邻域的 diagonal heuristic。
 */
double Astar2D::getDiagHeu(
    const Eigen::Vector3d& x1,
    const Eigen::Vector3d& x2) {


  // 二维 8 邻域只在 x、y 方向移动，地图高度不参与代价计算。
  const double dx = fabs(x1(0) - x2(0));
  const double dy = fabs(x1(1) - x2(1));
  const double h = sqrt(2.0) * min(dx, dy) + abs(dx - dy);

  /**
   * 稍微放大 heuristic，
   * 用于 tie breaking。
   */
  return tie_breaker_ * h;
}



/**
 * @brief 曼哈顿距离启发式
 */
double Astar2D::getManhHeu(
    const Eigen::Vector3d& x1,
    const Eigen::Vector3d& x2) {

  // 三个方向的绝对距离
  double dx =
      fabs(x1(0) - x2(0));

  double dy =
      fabs(x1(1) - x2(1));

  double dz =
      fabs(x1(2) - x2(2));


  /**
   * Manhattan Distance：
   *
   *     h = dx + dy + dz
   *
   * 二维时：
   *
   *     h = dx + dy
   */
  return
      tie_breaker_ *
      (dx + dy + dz);
}



/**
 * @brief 欧氏距离启发式
 */
double Astar2D::getEuclHeu(
    const Eigen::Vector3d& x1,
    const Eigen::Vector3d& x2) {


  /**
   * norm()：
   *
   * sqrt(
   *   dx² +
   *   dy² +
   *   dz²
   * )
   */
  return
      tie_breaker_ *
      (x2 - x1).norm();
}



/**
 * @brief 初始化 Astar2D
 */
void Astar2D::init() {

  /* ==========================================================
   * 1. 初始化地图参数
   * ========================================================== */


  /**
   * 保存地图分辨率倒数。
   *
   * 原本：
   *
   *     x / resolution
   *
   * 可以改为：
   *
   *     x * inv_resolution
   */
  this->inv_resolution_ =
      1.0 / resolution_;


  // 时间分辨率倒数
  inv_time_resolution_ =
      1.0 /
      time_resolution_;


  /**
   * 从 EDT 地图环境获取：
   *
   *     origin_
   *
   * 和：
   *
   *     map_size_3d_
   */
  edt_environment_->
      getMapRegion(
          origin_,
          map_size_3d_);



  /* ==========================================================
   * 2. 提前申请 A* 节点池
   * ========================================================== */

  /**
   * vector 中预留：
   *
   * allocate_num_
   *
   * 个 NodePtr。
   */
  path_node_pool_
      .resize(
          allocate_num_);


  /**
   * 一次性创建所有 Node。
   *
   * 后面 search() 中不频繁 new，
   * 而直接从 node pool 中获取。
   */
  for (int i = 0;
       i < allocate_num_;
       ++i) {

    path_node_pool_[i] =
        new Node;
  }


  // 当前尚未使用节点
  use_node_num_ = 0;

  // 搜索循环次数清零
  iter_num_ = 0;
}



/**
 * @brief 设置 EDT 地图环境
 */
void Astar2D::setEnvironment(
    const EDTEnvironment::Ptr& env) {

  this->edt_environment_ =
      env;
}



/**
 * @brief 重置 A* 搜索器
 *
 * 在进行下一次 search() 前，
 * 清理上一次搜索留下的数据。
 */
void Astar2D::reset() {

  // 清空已经搜索过的节点哈希表
  expanded_nodes_.clear();

  // 清空最终路径
  path_nodes_.clear();



  /**
   * std::priority_queue 没有 clear()。
   *
   * 所以创建一个空队列，
   * 再 swap，
   * 达到清空 OPEN SET 的目的。
   */
  std::priority_queue<
      NodePtr,
      std::vector<NodePtr>,
      NodeComparator0>
      empty_queue;


  open_set_.swap(
      empty_queue);



  /**
   * 只重置本轮搜索真正使用过的节点。
   */
  for (int i = 0;
       i < use_node_num_;
       ++i) {

    NodePtr node =
        path_node_pool_[i];


    // 删除上一轮搜索的父节点关系
    node->parent = NULL;

    // 恢复为尚未扩展状态
    node->node_state =
        NOT_EXPAND;
  }


  // 节点使用计数重新归零
  use_node_num_ = 0;

  // 迭代次数重新归零
  iter_num_ = 0;
}



/**
 * @brief 获取本次 A* 搜索访问过的节点
 *
 * 常用于 RViz 显示搜索树/搜索区域。
 */
std::vector<NodePtr>
Astar2D::getVisitedNodes() {

  vector<NodePtr> visited;


  visited.assign(path_node_pool_.begin(), path_node_pool_.begin() + use_node_num_);
  return visited;
}



/**
 * @brief 将连续世界坐标转换成离散栅格索引
 */
Eigen::Vector3i
Astar2D::posToIndex(
    const Eigen::Vector3d& pt) {


  /**
   * 数学形式：
   *
   * index =
   * floor(
   *   (position - origin)
   *   / resolution
   * )
   *
   * 因为：
   *
   * inv_resolution
   * =
   * 1 / resolution
   *
   * 所以代码写成乘法。
   */
  Vector3i idx =
      ((pt - origin_) *
       inv_resolution_)
          .array()
          .floor()
          .cast<int>();


  return idx;
}



/**
 * @brief 将连续时间转换成离散时间索引
 */
int Astar2D::timeToIndex(
    double time) {


  /**
   * 数学形式：
   *
   * time_index =
   *
   * floor(
   *   (time - time_origin)
   *   / time_resolution
   * )
   */
  int idx =
      floor(
          (time - time_origin_) *
          inv_time_resolution_);


  return idx;
}

}  // namespace fast_planner