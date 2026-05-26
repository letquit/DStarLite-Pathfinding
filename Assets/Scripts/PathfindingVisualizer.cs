using System;
using System.Collections.Generic;
using System.Linq;
using Pathfinding;
using UnityEngine;
using UnityEngine.InputSystem;

/// <summary>
/// D* Lite 寻路可视化器
/// 职责：构建图拓扑 → 驱动 D* Lite 计算 → 渲染图边与路径
/// ⚠️ 注意：这是演示级代码，侧重于可读性和直观性，非生产级性能优化版本
/// </summary>
public class PathfindingVisualizer : MonoBehaviour
{
    [Header("References")]
    public WaypointManager waypointManager;   // 外部路点管理器（提供动态路点数据）
    public Transform startTransform;          // 起点 Transform
    public Transform goalTransform;           // 终点 Transform

    [Header("Graph Settings")]
    public int waypointCount = 10;            // 随机生成的路点数量
    public float waypointRange = 10f;         // 路点生成范围半径

    [Header("Line Settings")]
    public LineRenderer graphLineRenderer;    // 图边线预制体/模板
    public LineRenderer pathLineRenderer;     // 路径线渲染器
    public float pathHeightOffset = 0.5f;     // 路径线Y轴偏移（避免与地面/边线重叠）

    // --- 运行时状态 ---
    private Node<Vector3> startNode;
    private Node<Vector3> goalNode;
    private readonly List<Node<Vector3>> allNodes = new();
    private DStarLite<Vector3> dStarLite;
    
    // 缓存所有动态创建的边线对象，用于清理
    private readonly List<LineRenderer> edgeLines = new();

    // 【代价函数】欧氏距离作为边权（无向图，a→b == b→a）
    private readonly Func<Node<Vector3>, Node<Vector3>, float> cost = 
        (a, b) => Vector3.Distance(a.Data, b.Data);
    
    // 【启发式函数】同样使用欧氏距离（对 D* Lite 反向搜索而言，h(s) = dist(s, start)）
    private readonly Func<Node<Vector3>, Node<Vector3>, float> heuristic = 
        (a, b) => Vector3.Distance(a.Data, b.Data);

    private void Start()
    {
        if (waypointManager != null)
        {
            // 订阅图变更事件：路点重新生成时自动触发重算
            waypointManager.OnGraphChanged += CalculateGraph;
            // 首次生成路点
            waypointManager.GenerateRandomWaypoints(waypointCount, waypointRange);
        }
    }

    private void Update()
    {
        // 【交互】按 R 键手动触发图重建（用于演示 D* Lite 的动态重规划能力）
        if (Keyboard.current != null && Keyboard.current.rKey.wasPressedThisFrame)
        {
            waypointManager?.GenerateRandomWaypoints(waypointCount, waypointRange);
        }
    }

    /// <summary>
    /// 【核心流程】构建图 → 初始化 D* Lite → 计算路径 → 渲染
    /// 每次路点变化时完整重建（演示用途；生产环境应增量更新）
    /// </summary>
    private void CalculateGraph()
    {
        // 1️⃣ 创建起止节点
        startNode = new Node<Vector3>(startTransform.position, cost, heuristic);
        goalNode = new Node<Vector3>(goalTransform.position, cost, heuristic);
        
        // 绑定可视化组件（如果存在）
        startTransform.GetComponent<NodeVisualizer>()?.Setup(startNode);
        goalTransform.GetComponent<NodeVisualizer>()?.Setup(goalNode);

        // 2️⃣ 收集所有节点
        allNodes.Clear();
        allNodes.Add(startNode);
        allNodes.Add(goalNode);

        foreach (var waypoint in waypointManager.waypoints)
        {
            var node = new Node<Vector3>(waypoint.transform.position, cost, heuristic);
            waypoint.GetComponent<NodeVisualizer>()?.Setup(node);
            allNodes.Add(node);
        }

        // 3️⃣ 构建邻接关系（KNN 近邻连接）
        // 先清空旧邻居，防止重复添加
        foreach (var node in allNodes)
            node.Neighbors.Clear();

        // 每个节点连接最近的3个节点，并强制双向连接（无向图）
        foreach (var node in allNodes)
        {
            var nearestNodes = allNodes
                .OrderBy(n => Vector3.Distance(n.Data, node.Data))
                .Where(n => n != node)
                .Take(3); // K=3 近邻

            foreach (var neighbor in nearestNodes)
            {
                // 双向添加确保无向图对称性
                if (!node.Neighbors.Contains(neighbor))
                    node.Neighbors.Add(neighbor);
                if (!neighbor.Neighbors.Contains(node))
                    neighbor.Neighbors.Add(node);
            }
        }

        // 4️⃣ 初始化并运行 D* Lite
        dStarLite = new DStarLite<Vector3>(startNode, goalNode, allNodes);
        dStarLite.Initialize();
        dStarLite.ComputeShortestPath();

        // 5️⃣ 渲染结果
        DrawGraphLines();
        DrawPathLines();
    }

    /// <summary>
    /// 绘制图的边（灰色连线表示可达邻接关系）
    /// 使用 HashSet 去重避免同一条边被画两次
    /// </summary>
    private void DrawGraphLines()
    {
        // 清理旧的边线
        foreach (var line in edgeLines)
        {
            if (line != null) Destroy(line.gameObject);
        }
        edgeLines.Clear();

        var drawnEdges = new HashSet<string>();

        foreach (var node in allNodes)
        {
            foreach (var neighbor in node.Neighbors)
            {
                string edgeKey = GetEdgeKey(node, neighbor);
                // Add 返回 true 表示该 key 之前不存在 → 未画过
                if (drawnEdges.Add(edgeKey))
                {
                    var newLine = Instantiate(graphLineRenderer, transform);
                    newLine.positionCount = 2;
                    newLine.SetPosition(0, node.Data);
                    newLine.SetPosition(1, neighbor.Data);
                    edgeLines.Add(newLine);
                }
            }
        }
    }

    /// <summary>
    /// 绘制最短路径（高亮线条）
    /// Y轴偏移使路径浮于边线之上，视觉上更清晰
    /// </summary>
    private void DrawPathLines()
    {
        var path = dStarLite.GetPath();
        if (path.Count == 0)
        {
            pathLineRenderer.positionCount = 0;
            return;
        }

        var pathPoints = path
            .Select(n => n.Data + Vector3.up * pathHeightOffset)
            .ToArray();
            
        pathLineRenderer.positionCount = pathPoints.Length;
        pathLineRenderer.SetPositions(pathPoints);
    }

    /// <summary>
    /// 生成无向边的唯一标识符
    /// 通过排序哈希值确保 (A,B) 和 (B,A) 产生相同的 key
    /// </summary>
    private string GetEdgeKey(Node<Vector3> a, Node<Vector3> b)
    {
        int h1 = a.Data.GetHashCode();
        int h2 = b.Data.GetHashCode();
        return h1 < h2 ? $"{h1}-{h2}" : $"{h2}-{h1}";
    }
}