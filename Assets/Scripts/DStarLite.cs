using System;
using System.Collections.Generic;
using System.Linq;
using UnityEngine;

/// <summary>
/// 浮点数扩展方法集
/// D* Lite 算法对数值精度极其敏感，直接使用 == 比较浮点数会导致优先队列逻辑崩溃
/// </summary>
public static class NumberExtensions
{
    /// <summary>
    /// 安全的浮点数近似相等比较
    /// 处理了 Infinity、NaN 和 MaxValue 等边界情况，避免 Mathf.Approximately 在这些特殊值上的未定义行为
    /// </summary>
    public static bool Approx(this float f1, float f2) 
    {
        // 特殊值必须精确匹配，不能做 epsilon 近似
        if (float.IsInfinity(f1) || float.IsInfinity(f2) || float.IsNaN(f1) || float.IsNaN(f2))
            return f1 == f2;
        if (f1 == float.MaxValue || f2 == float.MaxValue)
            return f1 == f2;
            
        // 常规浮点数使用 Unity 内置的 epsilon 比较
        return Mathf.Approximately(f1, f2);
    }
}

namespace Pathfinding
{
    /// <summary>
    /// D* Lite 图节点
    /// 泛型 T 允许绑定任意业务数据（如 GridCell、Waypoint 等）
    /// </summary>
    public class Node<T>
    {
        /// <summary>绑定的业务数据</summary>
        public T Data { get; set; }
        
        /// <summary>
        /// 边代价函数：Cost(from, to) 返回从 from 到 to 的移动代价
        /// 使用委托而非固定字段，支持运行时动态修改地形代价（D* Lite 的核心场景）
        /// </summary>
        public Func<Node<T>, Node<T>, float> Cost { get; set; }
        
        /// <summary>
        /// 启发式函数：Heuristic(a, b) 估算 a 到 b 的距离
        /// 通常为欧几里得距离或曼哈顿距离，必须满足一致性（admissible + consistent）
        /// </summary>
        public Func<Node<T>, Node<T>, float> Heuristic { get; }
        
        /// <summary>
        /// G 值：当前已知的从该节点到目标点的实际最短路径代价
        /// 在 D* Lite 中，G 是"已确认"的最优值
        /// </summary>
        public float G { get; set; }
        
        /// <summary>
        /// RHS 值（Right-Hand Side）：基于后继节点 G 值计算出的"一步前瞻"估计代价
        /// RHS = min over all successors s' of (Cost(node, s') + G(s'))
        /// 当 G != RHS 时，节点处于"不一致"状态，需要被处理
        /// </summary>
        public float RHS { get; set; }
        
        /// <summary>
        /// 一致性检查：G ≈ RHS 表示节点已收敛，无需进一步处理
        /// 这是 D* Lite 终止条件和优先队列管理的核心判据
        /// </summary>
        public bool GEqualRHS => G.Approx(RHS);

        /// <summary>邻居节点列表（无向图中同时充当 Predecessors 和 Successors）</summary>
        public List<Node<T>> Neighbors { get; set; } = new();

        public Node(T data, Func<Node<T>, Node<T>, float> cost, Func<Node<T>, Node<T>, float> heuristic)
        {
            Data = data;
            Cost = cost;
            Heuristic = heuristic;
            // 初始化为无穷大，表示尚未被搜索触及
            G = float.MaxValue;
            RHS = float.MaxValue;
        }
    }

    /// <summary>
    /// D* Lite 优先级键（Key）
    /// 双关键字排序：先按 k1 升序，k1 相等时按 k2 升序
    /// k1 = min(G, RHS) + Heuristic(node, start) + km
    /// k2 = min(G, RHS)
    /// 
    /// 这种设计确保：
    /// 1. 启发式引导搜索方向（k1 含 h 值）
    /// 2. 同启发式层级内优先处理代价更小的节点（k2）
    /// 3. km 补偿因起点移动导致的启发式偏移
    /// </summary>
    public readonly struct Key
    {
        private readonly float k1;
        private readonly float k2;

        public Key(float k1, float k2)
        {
            this.k1 = k1;
            this.k2 = k2;
        }
        
        // 字典序比较：k1 优先，k1 近似相等时比较 k2
        public static bool operator <(Key a, Key b) => a.k1 < b.k1 || (a.k1.Approx(b.k1) && a.k2 < b.k2);
        public static bool operator >(Key a, Key b) => a.k1 > b.k1 || (a.k1.Approx(b.k1) && a.k2 > b.k2);
        public static bool operator ==(Key a, Key b) => a.k1.Approx(b.k1) && a.k2.Approx(b.k2);
        public static bool operator !=(Key a, Key b) => !(a == b);

        // 必须重写 Equals/GetHashCode 以配合 Dictionary 和 SortedSet 使用
        public override bool Equals(object obj) => obj is Key key && this == key;
        public override int GetHashCode() => HashCode.Combine(k1, k2);
        public override string ToString() => $"({k1}, {k2})";
    }
    
    /// <summary>
    /// D* Lite 算法核心实现
    /// 
    /// 算法特点：
    /// - 反向搜索：从 goal → start，使得起点移动时无需重算
    /// - 增量更新：地图变化时仅传播受影响节点的 RHS 变更
    /// - 双值机制：G（已确认最优）与 RHS（待确认估计）分离，通过不一致性驱动修复
    /// </summary>
    public class DStarLite<T>
    {
        private readonly Node<T> startNode;
        private readonly Node<T> goalNode;
        private readonly List<Node<T>> allNodes;
        
        /// <summary>
        /// 启发式修正因子（Key Modifier）
        /// 当起点移动时，所有节点的启发式值 h(node, start) 都会改变
        /// 与其重新计算所有 Key，不如累加 km 来补偿旧 Key 的偏差
        /// 这是 D* Lite 相比 LPA* 的关键优化
        /// </summary>
        private float km;

        /// <summary>
        /// 优先队列比较器
        /// 注意：SortedSet 要求比较器在元素"相等"时返回 0，且不允许重复元素
        /// 因此我们将 (Key, Node) 作为元组存入，Node 保证唯一性
        /// </summary>
        private class KeyNodeComparer : IComparer<(Key, Node<T>)>
        {
            public int Compare((Key, Node<T>) x, (Key, Node<T>) y)
            {
                return x.Item1 < y.Item1 ? -1 : x.Item1 > y.Item1 ? 1 : 0;
            }
        }
        
        /// <summary>开放集合：存储所有不一致（G ≠ RHS）的待处理节点，按 Key 排序</summary>
        private readonly SortedSet<(Key, Node<T>)> openSet = new(new KeyNodeComparer());
        
        /// <summary>
        /// 反向查找表：Node → 其在 openSet 中的当前 Key
        /// SortedSet 不支持按 Key 快速更新，需要此字典辅助实现 O(log n) 的 Remove + Re-add
        /// </summary>
        private readonly Dictionary<Node<T>, Key> lookups = new();

        public DStarLite(Node<T> start, Node<T> goal, List<Node<T>> allNodes)
        {
            startNode = start;
            goalNode = goal;
            this.allNodes = allNodes;
        }

        /// <summary>安全阀：防止无限循环（死锁或数值异常时触发）</summary>
        private const int k_maxCycles = 1000;

        /// <summary>检查浮点值是否为有效有限数</summary>
        private bool IsValid(float value) => !float.IsInfinity(value) && !float.IsNaN(value);

        /// <summary>
        /// 外部调用入口：当地图代价发生变化时，通知算法重新计算
        /// 
        /// 典型流程：
        /// 1. 修改某条边的 Cost 函数返回值
        /// 2. 调用 RecalculateNode(受影响的节点)
        /// 3. 算法自动传播变更并修复最短路径
        /// </summary>
        public void RecalculateNode(Node<T> node)
        {
            // 累加启发式修正量：用起点到当前节点的启发式距离作为 km 增量
            // 这补偿了因起点位置变化（或等效变化）导致的 Key 偏移
            float heuristicVal = startNode.Heuristic(startNode, node);
            if (IsValid(heuristicVal))
            {
                km += heuristicVal;
            }

            // 收集所有与 node 相连的节点（前驱 + 后继去重）
            // 因为 node 的代价变化会影响所有相邻节点的 RHS 值
            var allConnectedNodes = Successors(node).Concat(Predecessors(node)).Distinct();

            foreach (var s in allConnectedNodes)
            {
                if (s != startNode)
                {
                    float costVal = s.Cost(s, node);
                    if (!IsValid(costVal)) continue;
            
                    // 尝试通过 node 改善 s 的 RHS 值
                    // RHS(s) = min(RHS(s), Cost(s→node) + G(node))
                    float costPlusG = (node.G >= float.MaxValue) ? float.MaxValue : costVal + node.G;
                    s.RHS = Mathf.Min(s.RHS, costPlusG);
                }
                // 将受影响的邻居加入/更新优先队列
                UpdateVertex(s);
            }
    
            // node 自身也可能需要更新
            UpdateVertex(node);
            // 执行增量修复，直到路径重新收敛
            ComputeShortestPath();
        }
        
        /// <summary>
        /// D* Lite 核心主循环
        /// 持续处理优先队列中最小 Key 的不一致节点，直到：
        /// 1. 队列为空，或
        /// 2. 队首 Key ≥ CalculateKey(start) 且 start.G == start.RHS
        ///    （即起点已收敛，且没有比当前路径更优的待探索节点）
        /// </summary>
        public void ComputeShortestPath()
        {
            int maxSteps = k_maxCycles;
            
            while (openSet.Count > 0 && (openSet.Min.Item1 < CalculateKey(startNode) || startNode.RHS > startNode.G))
            {
                if (maxSteps-- <= 0)
                {
                    Debug.LogWarning("[D*Lite] ComputeShortestPath exceeded max cycles, possible infinite loop or unreachable goal.");
                    break;
                }

                // 弹出最小 Key 节点
                var smallest = openSet.Min;
                openSet.Remove(smallest);
                lookups.Remove(smallest.Item2);
                var node = smallest.Item2;

                // 【情况1】弹出的 Key 已过时（节点在队列中被更新过但旧条目未清除）
                // 重新计算并放回队列
                if (smallest.Item1 < CalculateKey(node))
                {
                    var newKey = CalculateKey(node);
                    openSet.Add((newKey, node));
                    lookups[node] = newKey;
                }
                // 【情况2】Over-consistent 节点（G > RHS）
                // 发现了更优路径，将 G 更新为 RHS，并向后继传播改善
                else if (node.G > node.RHS)
                {
                    node.G = node.RHS;
                    foreach (var s in Predecessors(node))
                    {
                        if (s != goalNode)
                        {
                            float costVal = s.Cost(s, node);
                            if (!IsValid(costVal)) continue;
    
                            float costPlusG = (node.G >= float.MaxValue) ? float.MaxValue : costVal + node.G;
                            s.RHS = Mathf.Min(s.RHS, costPlusG);
                        }
                        UpdateVertex(s);
                    }
                }
                // 【情况3】Under-consistent 节点（G < RHS）
                // 之前认为的最优路径已失效（边代价增大），需要将 G 重置并重新计算 RHS
                else
                {
                    var gold = node.G; // 保存旧的 G 值用于判断哪些邻居依赖了它
                    node.G = float.MaxValue;
                    
                    // 遍历前驱和自身，检查它们的 RHS 是否依赖于旧的 G 值
                    foreach (var s in Predecessors(node).Concat(new[] { node }))
                    {
                        float costPlusGold = (gold >= float.MaxValue) ? float.MaxValue : s.Cost(s, node) + gold;
                        
                        // 如果 s.RHS 恰好等于经过 node 的旧路径代价，说明 s 的最优路径经过了 node
                        // 现在这条路径失效了，需要重新计算 s.RHS
                        if (s.RHS.Approx(costPlusGold))
                        {
                            if (s != goalNode)
                            {
                                s.RHS = float.MaxValue;
                            }

                            // 重新从所有后继中取最小值来重建 RHS
                            foreach (var sPrime in Successors(s))
                            {
                                float costVal = s.Cost(s, sPrime);
                                if (!IsValid(costVal)) continue;
        
                                float costPlusG = (sPrime.G >= float.MaxValue) ? float.MaxValue : costVal + sPrime.G;
                                s.RHS = Mathf.Min(s.RHS, costPlusG);
                            }
                        }
                        UpdateVertex(s);
                    }
                }
            }

            // 确保起点 G 值同步（某些边界情况下循环退出时 start 可能仍不一致）
            startNode.G = startNode.RHS;
        }

        /// <summary>前驱节点（反向搜索中 = 正向的后继）</summary>
        private IEnumerable<Node<T>> Predecessors(Node<T> node) => node.Neighbors;
        
        /// <summary>后继节点（反向搜索中 = 正向的前驱）</summary>
        private IEnumerable<Node<T>> Successors(Node<T> node) => node.Neighbors;
        
        /// <summary>
        /// 顶点更新：维护 openSet 的一致性
        /// 
        /// 规则：
        /// - G ≠ RHS 且不在队列中 → 加入（新发现的不一致节点）
        /// - G = RHS 且在队列中 → 移除（已收敛，无需处理）
        /// - G ≠ RHS 且已在队列中 → 更新 Key（代价变化导致优先级改变）
        /// - G = RHS 且不在队列中 → 无操作
        /// </summary>
        private void UpdateVertex(Node<T> node)
        {
            // 防御性处理：若 G 或 RHS 为无效值，强制归一化为 MaxValue
            if (float.IsInfinity(node.G) || float.IsInfinity(node.RHS))
            {
                node.G = float.MaxValue;
                node.RHS = float.MaxValue;
            }

            var key = CalculateKey(node);
            if (!node.GEqualRHS && !lookups.ContainsKey(node))
            {
                // 新不一致节点：入队
                openSet.Add((key, node));
                lookups[node] = key;
            }
            else if (node.GEqualRHS && lookups.ContainsKey(node))
            {
                // 已收敛节点：出队
                openSet.Remove((lookups[node], node));
                lookups.Remove(node);
            }
            else if (lookups.ContainsKey(node))
            {
                // Key 变更：先删后加（SortedSet 不支持原地更新）
                openSet.Remove((lookups[node], node));
                openSet.Add((key, node));
                lookups[node] = key;
            }
        }

        /// <summary>
        /// 计算节点的优先队列 Key
        /// k1 = min(G, RHS) + h(node, start) + km  ← 带启发式的综合优先级
        /// k2 = min(G, RHS)                         ← 同层内的代价优先级
        /// </summary>
        private Key CalculateKey(Node<T> node)
        {
            return new Key(Mathf.Min(node.G, node.RHS) + node.Heuristic(node, startNode) + km,
                Mathf.Min(node.G, node.RHS));
        }
        
        /// <summary>
        /// 算法初始化
        /// 必须在首次搜索前调用；地图重置后也可重新调用
        /// </summary>
        public void Initialize()
        {
            openSet.Clear();
            lookups.Clear();
            km = 0;

            // 所有节点初始化为未访问状态
            foreach (var node in allNodes)
            {
                node.G = float.MaxValue;
                node.RHS = float.MaxValue;
            }

            // 目标点 RHS = 0（到达目标的代价为零），作为搜索的种子
            goalNode.RHS = 0;
            var key = CalculateKey(goalNode);
            openSet.Add((key, goalNode));
            lookups[goalNode] = key;
        }
        
        /// <summary>
        /// 提取从 start 到 goal 的最短路径
        /// 沿 G 值梯度下降：每一步选择满足 G(current) ≈ Cost(current→next) + G(next) 的后继
        /// </summary>
        public List<Node<T>> GetPath()
        {
            var path = new List<Node<T>>();

            // 起点不可达
            if (startNode.G >= float.MaxValue) 
            {
                return path;
            }

            var current = startNode;
            path.Add(current);

            while (current != goalNode)
            {
                Node<T> next = null;
    
                // 【精确匹配】寻找满足最优子结构性质的后继
                // G(current) == Cost(current→next) + G(next) 意味着 next 在最短路径上
                foreach (var sPrime in Successors(current))
                {
                    if (sPrime.G < float.MaxValue)
                    {
                        float cost = current.Cost(current, sPrime);
                        if (IsValid(cost) && current.G.Approx(cost + sPrime.G))
                        {
                            next = sPrime;
                            break;
                        }
                    }
                }

                // 【降级回退】精确匹配失败时（通常由浮点误差或临时不一致导致）
                // 选择 G 值最小的可达邻居作为兜底
                if (next == null)
                {
                    next = current.Neighbors
                        .Where(n => n.G < float.MaxValue)
                        .OrderBy(n => n.G)
                        .FirstOrDefault();
                }

                // 无路可走或陷入自环
                if (next == null || next == current) break;
    
                // 防环保护：路径长度不应超过总节点数
                if (path.Count > allNodes.Count) 
                {
                    Debug.LogWarning("[D*Lite] Path extraction exceeded node count, possible cycle detected.");
                    break;
                }
    
                path.Add(next);
                current = next;
            }
            
            return path;
        }
    }
}