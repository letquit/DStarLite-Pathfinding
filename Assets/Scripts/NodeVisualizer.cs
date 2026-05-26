using UnityEngine;
using Pathfinding;
using TMPro;

/// <summary>
/// 节点可视化器：将 D* Lite 节点的内部状态实时渲染为 3D 世界空间文本
/// 
/// 核心用途：
/// - 观察 g/rhs 的收敛过程（从 ∞ 逐步变为有限值）
/// - 识别不一致节点（g ≠ rhs 的节点正在被处理）
/// - 验证增量更新范围（修改边权后，只有局部节点的数值发生变化）
/// </summary>
public class NodeVisualizer : MonoBehaviour
{
    [Tooltip("显示 g/rhs 信息的 TextMeshPro 组件")]
    public TextMeshProUGUI infoText;
    
    /// <summary>
    /// 绑定的寻路节点引用
    /// ⚠️ 注意：这是弱引用模式，Node 的生命周期由 Visualizer 外部管理
    /// Setup() 仅建立关联，不持有所有权
    /// </summary>
    private Node<Vector3> node;
    
    /// <summary>
    /// UI 元素的 Transform 引用（用于 Billboard 朝向相机）
    /// 缓存 Canvas 的 transform 而非 TextMesh 自身，确保整个 UI 面板统一旋转
    /// </summary>
    private Transform uiTransform;

    /// <summary>
    /// 绑定节点数据
    /// 采用方法注入而非构造函数/SerializeField，因为 Node 是运行时动态创建的纯 C# 对象
    /// </summary>
    public void Setup(Node<Vector3> n) => node = n;

    private void Start()
    {
        // 【防御性初始化】安全获取 UI Transform
        if (infoText != null)
        {
            // 优先使用父级 Canvas 的 transform 进行旋转
            // 原因：TextMeshProUGUI 是 UGUI 组件，其本地旋转可能被 Canvas 布局系统覆盖
            // 旋转 Canvas 容器比直接旋转文本更可靠
            Canvas canvas = infoText.GetComponentInParent<Canvas>();
            uiTransform = canvas != null ? canvas.transform : infoText.transform;
        }
    }

    /// <summary>
    /// 每帧更新显示内容与朝向
    /// 
    /// 为什么用 LateUpdate 而非 Update？
    /// - 确保在 D* Lite 计算完成之后读取最新的 g/rhs 值
    /// - 确保在所有物体移动完成后执行 Billboard 旋转，避免视觉抖动
    /// - Camera.main 在 LateUpdate 中获取的是本帧最终相机位置
    /// </summary>
    private void LateUpdate()
    {
        // 空安全检查：节点可能在运行时被移除，TextMesh 可能被禁用
        if (node == null || infoText == null) return;

        // 实时更新 g/rhs 显示
        infoText.text = $"rhs: {Format(node.RHS)}\ng: {Format(node.G)}";
        
        // Billboard 效果：始终面向相机
        FaceCamera();
    }

    /// <summary>
    /// Billboard 旋转：使 UI 面板始终正对主相机
    /// 直接复制相机旋转（而非 LookAt），保证文字不会上下颠倒
    /// </summary>
    private void FaceCamera()
    {
        Camera mainCam = Camera.main;
        if (mainCam == null || uiTransform == null) return;

        // 同步相机旋转 → 文字始终正面朝向观察者
        // 比 Quaternion.LookRotation(uiPos - camPos) 更稳定，无万向锁风险
        uiTransform.rotation = mainCam.transform.rotation;
    }

    /// <summary>
    /// 格式化浮点数值
    /// - MaxValue → "∞"：直观表示未探索/不可达状态
    /// - F2：保留两位小数，平衡精度与可读性
    /// </summary>
    private string Format(float value) 
        => value >= float.MaxValue ? "∞" : value.ToString("F2");
}