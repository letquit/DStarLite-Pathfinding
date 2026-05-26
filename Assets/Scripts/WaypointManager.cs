using System;
using System.Collections.Generic;
using UnityEngine;
// ⚠️ 关键别名：将 System.Random 替换为 UnityEngine.Random
// Unity 的 Random 是全局静态单例，支持 Range/InsideUnitSphere 等便捷方法
// 若不声明此别名，C# 默认使用 System.Random（需手动 new 实例且 API 不同）
using Random = UnityEngine.Random;

/// <summary>
/// 路点管理器：负责路点生命周期管理与图变更事件广播
/// 作为"模型层"，完全不依赖任何寻路算法或渲染逻辑
/// </summary>
public class WaypointManager : MonoBehaviour
{
    [Tooltip("路点预制体引用")]
    public GameObject waypointPrefab;
    
    /// <summary>
    /// 当前活跃的路点列表（公开字段供 Visualizer 读取）
    /// ⚠️ 注意：这是可变集合，外部不应缓存其引用做长期持有
    /// </summary>
    public List<GameObject> waypoints = new();
    
    /// <summary>
    /// 【接缝】图变更事件
    /// 当路点集合发生结构性变化（增/删/全量重建）时触发
    /// 消费端（如 PathfindingVisualizer）订阅此事件以响应变化
    /// 使用 Action 而非 UnityEvent，避免序列化开销和编辑器耦合
    /// </summary>
    public event Action OnGraphChanged;

    /// <summary>
    /// 生成随机路点并广播变更
    /// 采用"先清后建"的全量重建策略（适合演示；生产环境应增量更新）
    /// </summary>
    /// <param name="count">路点数量</param>
    /// <param name="range">生成范围半径（正方形区域 [-range, range]²）</param>
    public void GenerateRandomWaypoints(int count, float range)
    {
        // 1️⃣ 清理旧路点
        foreach (var wp in waypoints)
        {
            // null 检查防止已销毁对象导致 MissingReferenceException
            if (wp != null) Destroy(wp);
        }
        waypoints.Clear();

        // 2️⃣ 生成新路点
        for (int i = 0; i < count; i++)
        {
            // 在 XZ 平面上均匀分布，Y=0 确保所有节点共面
            var pos = new Vector3(
                Random.Range(-range, range), 
                0f, 
                Random.Range(-range, range)
            );
            waypoints.Add(Instantiate(waypointPrefab, pos, Quaternion.identity));
        }

        // 3️⃣ 广播变更通知
        // ?.Invoke() 安全调用：若无订阅者则跳过，不会抛 NullRef
        OnGraphChanged?.Invoke();
    }
}