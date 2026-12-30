> 本文介绍混合 A* 的通用原理。项目中的全局选路使用 EGVG 图搜索，默认研究模式的局部规划使用 `TimedSearch`，旧版 TGH 的 B 样条分支使用包含速度状态和加速度输入的 `KinodynamicAstar2D`。各分支的启动参数见[运行模式与数据](../README.md#运行模式与数据)。

# 1. 混合 A* 到底是在解决什么问题？

假设现在有一辆汽车：

```text
起点 S ----------------------> 终点 G
```

地图里面有障碍物：

```text
########################
# S                    #
#        ######        #
#        ######        #
#                 G    #
########################
```

我们的目标是找到一条：

- 不撞障碍物；
- 能到达终点；
- 距离尽量短；
- 转弯不能太急；
- 汽车真的能够沿着它行驶；

的路径。

普通 A* 很擅长解决“从一个格子走到另一个格子”的问题。

但是汽车和一个点不一样。

汽车存在一个非常重要的问题：

> 汽车不能横着走。

例如汽车当前朝右：

```text
        ↑
        │ × 不能直接横移
        │
   CAR ------>
```

它只能通过“向前走 + 转方向”的方式逐渐移动。

所以车辆状态不能只表示成：

```math
(x,y)
```

而至少应该表示：

```math
(x,y,\theta)
```

其中：

```math
x,y
```

表示车辆位置，

```math
\theta
```

表示车辆朝向。

这就是混合 A* 与普通 A* 最核心的区别。

---

# 2. 先理解普通 A*

假设有二维栅格地图：

```text
+---+---+---+---+
|   |   |   | G |
+---+---+---+---+
|   |###|###|   |
+---+---+---+---+
| S |   |   |   |
+---+---+---+---+
```

普通 A* 把每一个格子看成一个节点：

```math
n=(x,y)
```

然后从当前节点扩展邻居：

```text
      ↑
   ←  O  →
      ↓
```

如果允许八邻域：

```text
↖ ↑ ↗
← O →
↙ ↓ ↘
```

A* 为每个节点计算：

```math
f(n)=g(n)+h(n)
```

其中：

```math
g(n)
```

表示：

> 从起点走到当前节点已经花费多少代价。

而：

```math
h(n)
```

表示：

> 从当前节点到终点预计还需要多少代价。

例如：

```math
h=
\sqrt{(x-x_g)^2+(y-y_g)^2}
```

于是 A* 每次选择：

```math
f=g+h
```

最小的节点继续搜索。

---

# 3. 为什么普通 A* 不适合汽车？

普通 A* 的路径可能是：

```text
→ → → ↑ ↑ ← ←
```

从点机器人的角度没有问题。

但是对于汽车：

```text
───────┐
       │
       │
```

这个 90° 转弯是不可能瞬间完成的。

汽车受到：

```math
\dot{x}=v\cos\theta
```

```math
\dot{y}=v\sin\theta
```

```math
\dot{\theta}
=
\frac{v}{L}\tan\delta
```

约束。

这里：

```text
v      车辆速度
L      轴距
δ      前轮转角
θ      车辆航向角
```

也就是说：

> 车辆下一时刻的位置由当前朝向和转向角共同决定。

所以不能简单使用：

```text
上下左右
```

扩展节点。

这就是 Hybrid A* 出现的原因。

---

# 4. 为什么叫“Hybrid A*”？

Hybrid 的中文意思是：

> 混合。

它混合了两种思想：

```text
离散搜索
+
连续运动
```

普通 A*：

```text
节点：
(x,y)

移动：
格子 → 格子
```

Hybrid A*：

```text
搜索索引：
(x_grid,y_grid,θ_grid)

真实车辆状态：
(x,y,θ)

状态扩展：
通过车辆运动学连续积分
```

所以它有一个非常重要的特点：

> 搜索空间是离散的，但车辆状态本身是连续的。

这就是“Hybrid”的含义。

---

# 5. Hybrid A* 的状态是什么？

Hybrid A* 的节点通常定义为：

```math
n=
(x,y,\theta)
```

有些实现还会增加：

```math
n=
(x,y,\theta,direction)
```

其中：

```text
direction = forward
```

或者：

```text
direction = reverse
```

表示当前车辆是在：

```text
前进
```

还是：

```text
倒车
```

例如：

```text
Node
│
├── x
├── y
├── yaw
├── g_cost
├── h_cost
├── parent
├── steering
└── direction
```

其中：

```text
parent
```

非常重要。

因为最终找到终点之后，就是通过：

```text
goal
 ↓
parent
 ↓
parent
 ↓
parent
 ↓
start
```

反向恢复整条路径。

---

# 6. Hybrid A* 最关键的一步：节点扩展

这是整个算法最值得理解的地方。

普通 A*：

```text
当前节点

     ↑
  ←  O  →
     ↓
```

Hybrid A* 不这么扩展。

假设车辆当前：

```text
      →
      O
```

允许三个方向盘角度：

```text
左转
直行
右转
```

那么可能产生：

```text
           /
          /
--------->
          \
           \
```

也就是说：

```text
current state
     │
     ├── steering = -δmax
     ├── steering = 0
     └── steering = +δmax
```

如果还允许倒车，就可能是：

```text
6 种 motion primitive

前进左转
前进直行
前进右转

倒车左转
倒车直行
倒车右转
```

这些通常叫：

```text
Motion Primitives
```

即：

> 运动基元。

---

# 7. 一个运动基元是怎么计算出来的？

假设当前状态：

```math
(x_k,y_k,\theta_k)
```

车辆速度：

```math
v
```

方向盘转角：

```math
\delta
```

使用自行车模型：

```math
\dot{x}=v\cos\theta
```

```math
\dot{y}=v\sin\theta
```

```math
\dot{\theta}
=
\frac{v}{L}\tan\delta
```

经过一个小时间：

```math
\Delta t
```

得到：

```math
x_{k+1}
=
x_k+
v\cos\theta_k\Delta t
```

```math
y_{k+1}
=
y_k+
v\sin\theta_k\Delta t
```

```math
\theta_{k+1}
=
\theta_k+
\frac{v}{L}
\tan\delta
\Delta t
```

因此：

```text
当前节点
   ↓
选择方向盘角度
   ↓
运动学积分
   ↓
产生新节点
```

例如：

```text
(x=10,y=10,θ=0°)
```

选择：

```text
δ=20°
```

车辆行驶：

```text
1 m
```

就会产生一个新的：

```text
(x',y',θ')
```

而不是简单变成：

```text
(x+1,y)
```

这就是 Hybrid A* 的核心。

---

# 8. 为什么一定要有 θ？

来看一个非常关键的例子。

假设：

```text
位置完全相同：

(x,y)=(10,10)
```

但是：

```text
状态 A：
θ = 0°

状态 B：
θ = 90°
```

看起来两个节点位置相同。

但是对于汽车而言，它们完全不是同一个状态。

因为：

```text
A：

----->

B：

↑
↑
↑
```

未来能够到达的位置完全不同。

因此普通 A*：

```math
Visited(x,y)
```

不够。

Hybrid A* 通常需要：

```math
Visited(x,y,\theta)
```

---

# 9. θ 是连续的，怎么存 Visited？

这是 Hybrid A* 中非常重要的“混合”。

真实角度：

```math
\theta
```

可能是：

```text
13.27°
13.28°
13.29°
...
```

不可能每一个角度都保存。

所以需要角度离散化。

例如：

```text
360° 分成 72 份
```

那么每个角度格：

```math
\Delta\theta
=
\frac{360^\circ}{72}
=
5^\circ
```

角度索引：

```math
i_\theta
=
\left\lfloor
\frac{\theta}{\Delta\theta}
\right\rfloor
```

于是：

```text
θ = 21°
```

和：

```text
θ = 23°
```

可能属于同一个方向 bin。

最终 visited 可以理解为：

```cpp
visited[x_index][y_index][theta_index]
```

这就是 Hybrid A* 判断：

> “这个状态以前是否访问过？”

的基本方法。

---

# 10. OPEN 是什么？

这是学习 A* 时最容易困惑的概念之一。

OPEN 可以简单理解为：

> 已经发现，但是还没有正式处理的候选节点。

例如：

```text
      A
     /
S---B---C
     \
      D
```

从 S 扩展得到：

```text
A
B
C
D
```

这些节点暂时全部进入：

```text
OPEN
```

然后比较：

```math
f=g+h
```

假设：

```text
A f=20
B f=15
C f=30
D f=12
```

那么下一次选择：

```text
D
```

因此 OPEN 通常使用：

```cpp
priority_queue
```

优先队列。

逻辑：

```text
OPEN
│
├── node f=12
├── node f=15
├── node f=20
└── node f=30

取出最小 f
```

所以可以把 OPEN 理解成：

> “待办候选路径列表”。

---

# 11. CLOSED 又是什么？

CLOSED 表示：

> 已经正式扩展过的状态。

过程是：

```text
OPEN
 ↓
取出 f 最小节点
 ↓
检查
 ↓
扩展
 ↓
加入 CLOSED
```

例如：

```text
S → A → B
```

当 B 已经被展开：

```text
B ∈ CLOSED
```

通常不希望再次反复扩展。

否则容易：

```text
A → B → A → B → A
```

造成死循环。

因此整个搜索结构可以理解为：

```text
OPEN
候选节点

CLOSED
处理完成节点
```

---

# 12. Hybrid A* 中如何判断节点是否访问过？

一般不是直接：

```cpp
if (x == old_x && y == old_y)
```

而是先进行离散化：

```math
i_x=
\lfloor x/resolution \rfloor
```

```math
i_y=
\lfloor y/resolution \rfloor
```

```math
i_\theta=
\lfloor\theta/\Delta\theta\rfloor
```

然后构造：

```text
index = (ix,iy,itheta)
```

判断：

```cpp
if(closed[ix][iy][itheta])
```

这就是 Hybrid A* 中最常见的节点访问判断。

但是这里有一个需要特别理解的细节：

```text
真实 Node：

x = 10.235
y = 4.817
θ = 23.41°

Visited 索引：

ix = 20
iy = 9
iθ = 4
```

也就是说：

> 连续状态用于运动，离散状态用于搜索管理。

这句话几乎可以概括 Hybrid A* 的“Hybrid”。

---

# 13. Hybrid A* 的代价函数

和 A* 一样：

```math
f(n)=g(n)+h(n)
```

但是 Hybrid A* 的：

```math
g(n)
```

通常更复杂。

最基础是路径长度：

```math
g_{new}
=
g_{current}
+
\Delta s
```

但是车辆规划通常还要加入：

```math
g_{new}
=
g_{current}
+
J_{motion}
```

例如：

```math
J_{motion}
=
w_lL
+
w_rC_{reverse}
+
w_sC_{steer}
+
w_cC_{change}
```

其中：

```text
L
路径长度

C_reverse
倒车惩罚

C_steer
大转角惩罚

C_change
方向盘变化惩罚
```

一个典型思想是：

```math
J=
L
+
\lambda_rN_{reverse}
+
\lambda_s|\delta|
+
\lambda_c|\delta_k-\delta_{k-1}|
```

为什么需要这样？

因为如果只最短：

```text
前进
倒车
前进
倒车
前进
```

可能距离并不长。

但车辆实际执行非常差。

所以通常增加：

```text
换挡惩罚
```

例如：

```text
Forward → Reverse
```

增加一个比较大的：

```math
C_{switch}
```

这样就会鼓励车辆：

```text
尽量连续前进
```

而不是频繁：

```text
D-R-D-R-D-R
```

---

# 14. h(n) 是什么？

这是 Hybrid A* 性能的核心之一。

最简单：

```math
h=
\sqrt{
(x-x_g)^2+
(y-y_g)^2
}
```

但是这个启发式没有考虑：

```text
障碍物
```

也没有考虑：

```text
车辆最小转弯半径
```

所以 Hybrid A* 通常组合多个 heuristic。

一个经典结构是：

```math
h=
\max(
h_{nonholonomic},
h_{obstacle}
)
```

其中：

```text
h_nonholonomic
```

考虑车辆转向约束。

```text
h_obstacle
```

考虑地图障碍物。

---

# 15. Nonholonomic heuristic 是什么？

Nonholonomic：

> 非完整约束。

对于汽车，最重要的非完整约束就是：

> 不能横向直接运动。

假设目标就在汽车左边：

```text
G

↑

CAR ---->
```

欧氏距离可能只有：

```text
2 m
```

但是汽车不能直接：

```text
↑
```

它必须：

```text
先转弯
再调整方向
再进入目标
```

真实路径可能：

```text
8 m
```

所以：

```math
h_{Euclidean}=2
```

显然低估得很严重。

因此 Hybrid A* 经常使用：

```text
Dubins Path
```

或者：

```text
Reeds-Shepp Path
```

估计车辆到目标的距离。

区别是：

```text
Dubins：
只允许前进

Reeds-Shepp：
允许前进 + 倒车
```

对于停车场景，通常：

```text
Reeds-Shepp
```

更合适。

---

# 16. Obstacle heuristic 是什么？

假设：

```text
S       ########       G
        ########
```

欧氏距离：

```text
S ---------------- G
```

看起来很短。

但实际上中间有障碍物：

```text
          ↑
       绕过去
```

所以可以提前从 Goal 做一次二维 A* 或 Dijkstra：

```text
Goal
 ↓
计算到所有栅格的最短无碰撞距离
```

得到：

```text
distance_map[x][y]
```

然后：

```math
h_{obstacle}
=
distance\_map(x,y)
```

这样 Hybrid A* 就知道：

> 前面虽然离目标很近，但隔着墙，不应该一直往墙那里搜索。

这会极大提升搜索效率。

---

# 17. Hybrid A* 的完整工作流程

整个 Hybrid A* 可以看成：

```text
开始
  ↓
初始化 Start Node
  ↓
放入 OPEN
  ↓
OPEN 是否为空？
  ↓
取 f 最小节点
  ↓
是否到达目标？
  ↓ No
是否已经 CLOSED？
  ↓ No
加入 CLOSED
  ↓
生成运动基元
  ↓
运动学积分
  ↓
碰撞检测
  ↓
计算 g
  ↓
计算 h
  ↓
计算 f=g+h
  ↓
放入 OPEN
  ↓
继续
```

直到：

```text
找到 Goal
```

然后：

```text
Goal
 ↓ parent
Node N
 ↓ parent
Node N-1
 ↓
...
 ↓
Start
```

反向回溯得到路径。

---

---

# 19. propagate() 在干什么？

这是 Hybrid A* 和普通 A* 最大的区别。

普通 A*：

```cpp
next.x = current.x + dx;
next.y = current.y + dy;
```

Hybrid A*：

```cpp
for (int i = 0; i < N; ++i)
{
    x += v * cos(yaw) * dt;
    y += v * sin(yaw) * dt;

    yaw +=
        v / wheel_base *
        tan(steering) *
        dt;
}
```

也就是：

```text
运动学模拟
```

例如：

```text
当前位置
    ↓

O---->
```

选择左转：

```text
step1     /
step2    /
step3   /
       O
```

最终整个小轨迹：

```text
      *
     *
    *
   *
  O
```

都属于一次节点扩展。

---

# 20. 为什么不能只检测终点是否碰撞？

假设运动基元：

```text
A ---------------- B
```

B 没撞：

```text
A       ###       B
```

但是中间穿过障碍物。

如果只检查：

```text
collision(B)
```

程序会认为：

```text
安全
```

实际上路径已经：

```text
穿墙
```

所以正确做法是：

```text
A
 ↓
sample1
 ↓
sample2
 ↓
sample3
 ↓
B
```

每一个采样点都做碰撞检测。

---

# 21. 汽车碰撞检测为什么不能只检测中心点？

这是车辆规划中非常重要的一点。

假设：

```text
        障碍物
           #
           #
CAR========#
```

车辆中心：

```text
O
```

没有碰撞。

但车头已经撞到障碍物。

所以车辆应该建模成：

```text
+----------------+
|                |
|       O        |
|                |
+----------------+
```

而不是一个点：

```text
O
```

常见方法有：

```text
矩形碰撞模型
圆形近似
多圆模型
footprint 栅格检测
```

例如用三个圆近似车辆：

```text
  O-----O-----O
```

计算比完整矩形更快。

---

# 22. 终点判断不能只看 x、y

对于汽车，目标通常是：

```math
Goal=
(x_g,y_g,\theta_g)
```

所以不能只判断：

```math
distance < 0.5
```

还应该判断方向：

```math
|x-x_g|<\epsilon_x
```

```math
|y-y_g|<\epsilon_y
```

```math
|\theta-\theta_g|
<
\epsilon_\theta
```

例如停车：

```text
目标车位：

|       |
|   ↑   |
|   ↑   |
|_______|
```

如果车辆到达相同位置但：

```text
→
```

显然还没有完成停车。

---

# 23. Analytic Expansion 是什么？

这是 Hybrid A* 中一个很经典的优化。

普通搜索可能：

```text
Start

o
 \
  o
   \
    o
     \
      o
       \
        o
         \
          Goal
```

越接近 Goal，还需要慢慢搜索。

Hybrid A* 可以在距离 Goal 较近时尝试：

```text
当前节点
    ↓
Reeds-Shepp
    ↓
Goal
```

如果这条：

```text
Reeds-Shepp 曲线
```

没有碰撞，就直接连接终点。

叫：

```text
Analytic Expansion
```

或者：

```text
Shot
```

例如：

```text
搜索路径：

S → → → O
          \
           \ Reeds-Shepp
            \
             G
```

这样可以显著减少终点附近的搜索。

---

# 24. 一个真正完整的 Hybrid A* 通常包括什么？

可以把它理解为以下几个核心模块：

| 模块 | 作用 |
|---|---|
| State | 保存 `(x,y,θ)` |
| Motion Primitive | 左转、直行、右转、前进、倒车 |
| Vehicle Model | 根据运动学产生新节点 |
| Open List | 保存候选节点 |
| Closed Set | 保存已经搜索的状态 |
| Cost `g` | 已经付出的实际代价 |
| Heuristic `h` | 预计到终点的代价 |
| Collision Check | 判断车辆是否撞障碍物 |
| Analytic Expansion | Reeds-Shepp/Dubins 快速连接终点 |
| Parent Pointer | 最终恢复路径 |

如果你去看 Nav2 Smac Hybrid-A* 或 Autoware 里的实现，虽然代码会复杂很多，但骨架基本就是这些。

---

# 25. 用一个停车场例子理解

假设：

```text
#########################
#                       #
# S →                   #
#          ####         #
#          ####      G↑ #
#                    |  #
#########################
```

起点：

```math
S=(2,3,0^\circ)
```

终点：

```math
G=(20,3,90^\circ)
```

首先：

```text
OPEN = {Start}
```

从 Start 生成：

```text
前进左转
前进直行
前进右转
倒车左转
倒车直行
倒车右转
```

得到：

```text
       A
      /
S----B
      \
       C

以及后方 D/E/F
```

计算：

```math
f_A=g_A+h_A
```

```math
f_B=g_B+h_B
```

```math
f_C=g_C+h_C
```

假设：

```text
A = 25
B = 22
C = 30
```

那么：

```text
B
```

优先扩展。

下一轮：

```text
OPEN:

A 25
C 30
B1 21
B2 23
B3 28
```

于是继续：

```text
B1
```

不断重复。

最终搜索得到：

```text
S
 \
  \
   ---------
            \
             \
              G
```

---

# 26. Hybrid A* 为什么可能很慢？

普通二维 A*：

```math
(x,y)
```

如果地图：

```text
1000 × 1000
```

最多大约：

```math
10^6
```

个状态。

Hybrid A*：

```math
(x,y,\theta)
```

假设：

```text
θ = 72 个方向
```

理论状态：

```math
1000\times1000\times72
```

即：

```math
72,000,000
```

所以 Hybrid A* 比普通 A* 搜索空间大很多。

因此：

```text
heuristic
motion primitive
analytic expansion
resolution
angle bins
```

都非常重要。

---

# 27. resolution 越小越好吗？

不是。

假设地图分辨率：

```text
0.05 m
```

那么：

```text
100m × 100m
```

对应：

```text
2000 × 2000
```

栅格。

如果再乘：

```text
72 angle bins
```

状态数量非常大。

如果使用：

```text
0.2 m
```

搜索速度会快很多。

所以存在一个经典折中：

```text
分辨率太小
→ 精度高
→ 搜索慢

分辨率太大
→ 搜索快
→ 路径粗糙
```

---

# 28. angle bin 太多会怎样？

例如：

```text
θ bins = 360
```

意味着：

```text
1°一个状态
```

搜索非常细。

但是状态空间巨大。

如果：

```text
θ bins = 8
```

意味着：

```text
45°一个状态
```

搜索很快，但：

```text
姿态表达太粗
```

容易丢掉好路径。

工程上常见：

```text
48
72
90
```

等数量级，但具体必须根据：

```text
车辆尺寸
转弯半径
地图分辨率
运动 primitive
```

共同调整。

---

# 29. Motion Primitive 的数量也很重要

最简单：

```text
δ = -δmax
δ = 0
δ = +δmax
```

只有三个。

更加平滑的设计可能：

```text
-δmax
-0.5δmax
0
+0.5δmax
+δmax
```

如果前进+倒车：

```text
5 × 2 = 10
```

种扩展。

更多 primitive：

```text
优点：
路径选择丰富

缺点：
每个节点扩展更多
搜索变慢
```

所以依然是折中。

---

# 30. 为什么 Hybrid A* 得到的路径有时候还是不够平滑？

因为 Hybrid A* 本质上还是：

```text
搜索算法
```

虽然用了运动学模型，但是最终路径仍然由一个个 primitive 拼起来：

```text
____/
    \____
         \__
```

方向盘可能：

```text
δ1
δ1
δ1
δ2
δ2
δ3
```

突然跳变。

实际车辆希望：

```text
steering
   /\
  /  \
 /    \
```

平滑变化。

因此工程上经常是：

```text
Hybrid A*
     ↓
得到可行路径
     ↓
Path Smoothing
     ↓
Trajectory Optimization
```

例如：

```text
Hybrid A*
+
B-spline
```

或者：

```text
Hybrid A*
+
Elastic Band
```

或者：

```text
Hybrid A*
+
Optimization
```

这和你现在研究 TGH Planner 的思路其实有一些相似：搜索负责找到“能走的拓扑/粗路径”，优化器再负责生成更适合车辆执行的轨迹。

---

# 31. Hybrid A* 与 A* 的本质区别

可以用这张表记住：

| A* | Hybrid A* |
|---|---|
| `(x,y)` | `(x,y,θ)` |
| 点机器人 | 车辆 |
| 上下左右移动 | 运动学积分 |
| 不考虑朝向 | 考虑航向角 |
| 可以瞬间转向 | 满足最小转弯半径 |
| 节点完全离散 | 搜索离散、状态连续 |
| 碰撞检测较简单 | 需要车辆 footprint |
| 常用欧氏距离 heuristic | Dubins/Reeds-Shepp + obstacle heuristic |

最重要的一句话是：

```text
A* 搜的是“格子怎么走”。

Hybrid A* 搜的是“车怎么开”。
```

---

# 32. Hybrid A* 中最容易混淆的三个“空间”

初学者特别容易把这三者混在一起。

真实连续空间：

```math
(x,y,\theta)
=
(1.237,\ 4.528,\ 17.36^\circ)
```

搜索索引空间：

```text
(ix,iy,iθ)
=
(6,22,3)
```

地图空间：

```text
Occupancy Grid

0   可通行
100 障碍
```

Hybrid A* 实际上不断在三者之间转换：

```text
连续车辆状态
       ↓
离散搜索索引
       ↓
查询地图障碍物
       ↓
车辆运动学
       ↓
新的连续状态
```

理解这一点之后，看 Hybrid A* 源码会容易很多。

---

# 33. 最核心的数据结构

以后你看 C++ 源码时，可以重点寻找这种 Node：

```cpp
struct Node
{
    double x;
    double y;
    double yaw;

    double g;
    double h;
    double f;

    double steer;

    bool forward;

    Node* parent;
};
```

以及：

```cpp
std::priority_queue<Node*> open_list;
```

以及：

```cpp
closed[x][y][theta];
```

再寻找：

```cpp
getNeighbor()
```

或者：

```cpp
expandNode()
```

或者：

```cpp
nextNode()
```

里面通常就是：

```text
motion primitive
+
vehicle model
```

最后寻找：

```cpp
collisionCheck()
```

以及：

```cpp
heuristic()
```

基本就能把整个 Hybrid A* 源码串起来。

---

# 34. 从源码角度，建议你按这个顺序阅读

第一次看 Hybrid A* 项目时，不建议直接从 `main()` 一行行往下看。更适合新手的阅读路线是：

1. 先找 `Node`，搞懂一个节点保存什么；再找 `open_list` 和 `closed_set`，理解节点如何被管理；然后找 `search()` 主循环，看节点怎样被取出和判断；之后找 `getNeighbors()` 或 `expand()`，看左转、直行、右转怎么产生；接着看 `collisionCheck()`；最后再研究 `heuristic()`、Reeds-Shepp、Dubins 和路径平滑。

这样读起来会比一开始钻进数学细节容易很多。

---

# 35. 你现在最需要真正理解的一个循环

其实 Hybrid A* 不管写成几千行代码，最核心永远是：

```cpp
while (!open.empty())
{
    current = getBestNode();

    if (goalReached(current))
        break;

    if (visited(current))
        continue;

    markVisited(current);

    for (motion : motions)
    {
        next = vehicleModel(current, motion);

        if (collision(next))
            continue;

        next.g = calculateG();
        next.h = calculateH();
        next.parent = current;

        open.push(next);
    }
}
```

可以把它翻译成人话：

```text
从所有候选状态里，
找一个目前看起来最值得搜索的车辆状态；

如果到目标了，结束；

如果以前搜过了，跳过；

否则尝试：
左转、
直行、
右转、
倒车……

模拟车辆开一小段之后在哪里；

撞墙就不要；

没撞墙就计算这个方案好不好；

把它留给以后继续搜索。
```

这就是 Hybrid A*。

---

# 36. 用一句生活化比喻理解

可以把 Hybrid A* 想象成你在一个很窄的停车场倒车入库。

你脑子里不断尝试：

```text
“方向盘左打一圈往前一点怎么样？”

“不行，会撞墙。”

“那右打一圈倒一点呢？”

“可以。”

“再回正往前？”

“好像离车位更近。”

“继续。”
```

其中：

```text
OPEN
```

就是：

> 你脑子里所有“接下来可以试试”的方案。

```text
CLOSED
```

就是：

> 已经尝试过、不需要重复想的状态。

```text
g
```

就是：

> 到这里已经开了多少路、倒了多少次、转了多少方向盘。

```text
h
```

就是：

> 从这里看起来离车位还有多难。

```text
f=g+h
```

就是：

> 综合判断哪个方案最值得优先尝试。

```text
motion primitive
```

就是：

> 左打、右打、回正、前进、倒车。

```text
vehicle model
```

就是：

> 根据方向盘和轴距计算车真正会开到哪里。

```text
collision check
```

就是：

> 这个动作会不会蹭车、撞墙。

这基本就是 Hybrid A* 全部思想的直观版本。

---

# 37. 最后给你一张整体知识框架

```text
                     Hybrid A*
                         │
        ┌────────────────┴────────────────┐
        │                                 │
      搜索                                车辆
        │                                 │
   A* framework                    Kinematic Model
        │                                 │
   ┌────┴────┐                    ┌───────┴───────┐
   │         │                    │               │
 OPEN      CLOSED              x,y,yaw       Steering
   │                              │               │
 f=g+h                        Motion Primitive    │
   │                              │               │
   ├── g cost                     └──── propagate ┘
   │
   └── heuristic
       │
       ├── Euclidean
       ├── 2D A*
       ├── Dubins
       └── Reeds-Shepp

                         │
                         ↓
                  Collision Check
                         │
                         ↓
                   Goal Reached?
                         │
                         ↓
                  Parent Backtrack
                         │
                         ↓
                     Final Path
                         │
                         ↓
                   Path Smoothing
```

如果你刚开始学习 Hybrid A*，现阶段最重要的不是马上研究复杂的 Reeds-Shepp 公式，而是先彻底弄懂这一条主线：

```text
(x,y,θ)
   ↓
离散化
   ↓
OPEN 取出最优节点
   ↓
左/直/右 × 前进/倒车
   ↓
自行车运动学
   ↓
生成新的 (x,y,θ)
   ↓
碰撞检测
   ↓
计算 g+h
   ↓
加入 OPEN
   ↓
不断重复
   ↓
到达 Goal
```

                      Astar::search()
                            │
                            ▼
                         Start
                            │
                            ▼
                      posToIndex()
                            │
                            ▼
                   Eigen::Vector3i
                            │
                            ▼
                      创建 Node
                            │
              ┌─────────────┴─────────────┐
              │                           │
              ▼                           ▼
          open_set_                expanded_nodes_
              │                           │
         按 f 排序                 index快速查询
              │                           │
              └─────────────┬─────────────┘
                            ▼
                    取最优 cur_node
                            │
                            ▼
                       26邻域扩展
                            │
              ┌─────────────┼─────────────┐
              ▼             ▼             ▼
            越界？       CLOSE？        碰撞？
              │             │             │
              └─────────────┼─────────────┘
                            ▼
                        合法节点
                            │
                            ▼
                      g_new 计算
                            │
                            ▼
                      heuristic
                            │
                            ▼
                    f = g + lambda*h
                            │
                            ▼
                        OPEN SET
                            │
                            ▼
                           ...
                            │
                            ▼
                          Goal
                            │
                            ▼
                       parent回溯
                            │
                            ▼
                       path_nodes_


                       当前状态

x = [p, v]
      │
      ▼
选择加速度 u
      │
      ▼
选择作用时间 τ
      │
      ▼

p_new = p + vτ + 1/2 uτ²
v_new = v + uτ

      │
      ▼
得到新状态
      │
      ▼

time_new
=
time_current + τ

      │
      ▼
计算：

g_new
=
g_old
+
(||u||² + w_time)τ

      │
      ▼
计算 heuristic
以及最优 time_to_goal
      │
      ▼
加入 OPEN


NOT_EXPAND
    ↓
节点还没有被搜索到

IN_OPEN_SET
    ↓
节点已经被发现，但还没有正式展开

IN_CLOSE_SET
    ↓
节点已经被取出来并完成扩展
